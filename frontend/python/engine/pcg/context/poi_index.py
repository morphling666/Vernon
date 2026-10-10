"""Points of interest from POI nodes and tagged areas of any kind."""

from __future__ import annotations

from collections.abc import Callable, Hashable, Mapping, Sequence
from dataclasses import dataclass
from weakref import WeakKeyDictionary

import numpy as np
from scipy.spatial import cKDTree

from engine.pcg.context.projection import ProjectedFeature
from engine.pcg.domain import Chart
from engine.pcg.feature import Feature
from engine.pcg.geometry import ring_area_centroid
from engine.pcg.tags import TagQuery, is_poi

_AREA_ANCHORS: WeakKeyDictionary[Feature, dict[Hashable, tuple]] = (
    WeakKeyDictionary()
)


def _area_anchor(
    feature: Feature, home: Chart
) -> tuple[int, float, np.ndarray]:
    """(largest ring index, its area, centroid quantized in `home`)."""
    parts = [ring_area_centroid(home.to_local(r)) for r in feature.rings()]
    best = max(range(len(parts)), key=lambda k: parts[k][0])
    area, centroid = parts[best]
    return best, area, home.quantize(centroid[None, :])[0]


@dataclass(frozen=True, eq=False)
class PoiIndex:
    """Columnar POIs; row i of every array describes the same POI.

    Area POIs are anchored at their area centroid quantized to the canonical
    grid, so `q` is the identity-bearing position and `en` its chart cache.
    `rings[i]` is the outer ring in chart meters, or None for point POIs.

    The centroid is computed in a chart chosen from the feature's own first
    vertex (`home_chart`), not the context chart: contexts of two partitions
    must agree on `q` bit for bit, or a POI on the border could be owned by
    both or by neither.
    """

    q: np.ndarray
    en: np.ndarray
    source_ids: tuple[str, ...]
    tags: tuple[Mapping[str, str], ...]
    rings: tuple[np.ndarray | None, ...]
    area_m2: np.ndarray

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "_tree", cKDTree(self.en) if len(self.source_ids) else None
        )

    def __len__(self) -> int:
        return len(self.source_ids)

    @classmethod
    def build(
        cls,
        projected: Sequence[ProjectedFeature],
        chart: Chart,
        home_chart: Callable[[np.ndarray], Chart] | None = None,
        home_key: Hashable | None = None,
    ) -> PoiIndex:
        """`home_key` names the `home_chart` scheme (same key, same charts);
        with it, area anchors are computed once per feature and reused by
        every context that loads the feature."""
        rows: list[tuple] = []
        for item in projected:
            feature = item.feature
            if not is_poi(feature.tags):
                continue
            if item.is_area:
                if home_chart is None:
                    best, area, q = _area_anchor(feature, chart)
                elif home_key is None:
                    best, area, q = _area_anchor(
                        feature, home_chart(feature.q[0])
                    )
                else:
                    cached = _AREA_ANCHORS.setdefault(feature, {})
                    anchor = cached.get(home_key)
                    if anchor is None:
                        anchor = cached[home_key] = _area_anchor(
                            feature, home_chart(feature.q[0])
                        )
                    best, area, q = anchor
                rows.append((feature, q, item.parts[best], area))
            elif feature.kind == "poi" or feature.q.shape[0] == 1:
                rows.append((feature, feature.q[0], None, 0.0))
        if not rows:
            return cls(
                q=np.zeros((0, 3), np.int64),
                en=np.zeros((0, 2)),
                source_ids=(),
                tags=(),
                rings=(),
                area_m2=np.zeros(0),
            )
        q = np.array([r[1] for r in rows], dtype=np.int64)
        return cls(
            q=q,
            en=chart.to_local(q),
            source_ids=tuple(r[0].source_id for r in rows),
            tags=tuple(r[0].tags for r in rows),
            rings=tuple(r[2] for r in rows),
            area_m2=np.array([r[3] for r in rows]),
        )

    def select(self, query: TagQuery) -> np.ndarray:
        """Indices of POIs matching `query`, ascending."""
        return np.array(
            [i for i, tags in enumerate(self.tags) if query.matches(tags)],
            dtype=np.int64,
        )

    def within(self, en: np.ndarray, radius_m: float) -> list[list[int]]:
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        if self._tree is None:
            return [[] for _ in range(en.shape[0])]
        return [sorted(x) for x in self._tree.query_ball_point(en, radius_m)]

    def validate(self) -> None:
        n = len(self.source_ids)
        if self.q.shape != (n, 3) or self.en.shape != (n, 2):
            raise ValueError("PoiIndex position arrays disagree with row count")
        if not (
            len(self.tags) == len(self.rings) == self.area_m2.shape[0] == n
        ):
            raise ValueError("PoiIndex columns disagree with row count")
        if len(set(self.source_ids)) != n:
            raise ValueError("PoiIndex has duplicate source ids")
