"""Points of interest from POI nodes and tagged areas of any kind."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

from engine.pcg.context.projection import ProjectedFeature
from engine.pcg.domain import Chart
from engine.pcg.geometry import ring_area_centroid
from engine.pcg.tags import TagQuery, is_poi


@dataclass(frozen=True, eq=False)
class PoiIndex:
    """Columnar POIs; row i of every array describes the same POI.

    Area POIs are anchored at their area centroid quantized to the canonical
    grid, so `q` is the identity-bearing position and `en` its chart cache.
    `rings[i]` is the outer ring in chart meters, or None for point POIs.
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
        cls, projected: Sequence[ProjectedFeature], chart: Chart
    ) -> PoiIndex:
        rows: list[tuple] = []
        for item in projected:
            feature = item.feature
            if not is_poi(feature.tags):
                continue
            if item.is_area:
                parts = [ring_area_centroid(r) for r in item.parts]
                best = max(range(len(parts)), key=lambda k: parts[k][0])
                area, centroid = parts[best]
                rows.append((feature, centroid, item.parts[best], area))
            elif feature.kind == "poi" or feature.q.shape[0] == 1:
                rows.append((feature, item.parts[0][0], None, 0.0))
        if not rows:
            return cls(
                q=np.zeros((0, 3), np.int64),
                en=np.zeros((0, 2)),
                source_ids=(),
                tags=(),
                rings=(),
                area_m2=np.zeros(0),
            )
        anchors = np.array([r[1] for r in rows], dtype=np.float64)
        q = chart.quantize(anchors)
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
