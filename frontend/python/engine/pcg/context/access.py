"""Access policy (what must never host gameplay) and its per-partition mask."""

from __future__ import annotations

from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from typing import Any
from weakref import WeakKeyDictionary

import numpy as np
from scipy.spatial import cKDTree

from engine.pcg.context.projection import ProjectedFeature
from engine.pcg.feature import Feature
from engine.pcg.geometry import (
    BufferedSegments,
    RingSet,
    polyline_segments,
    ring_segments,
)
from engine.pcg.graph import canonical_json
from engine.pcg.keys import stable_hash_hex
from engine.pcg.tags import TagQuery

# Point features get at least this radius so a zero-buffer rule still blocks.
_MIN_POINT_RADIUS_M = 1.0


@dataclass(frozen=True)
class AccessRule:
    """Features matching `query` (optionally only of `kinds`) are off-limits.

    Areas block their interior plus `buffer_m`; lines and points block within
    `buffer_m`.
    """

    category: str
    query: TagQuery
    buffer_m: float = 0.0
    kinds: frozenset[str] | None = None

    def matches(self, kind: str, tags: Mapping[str, str]) -> bool:
        if self.kinds is not None and kind not in self.kinds:
            return False
        return self.query.matches(tags)

    def to_json(self) -> dict[str, Any]:
        return {
            "category": self.category,
            "query": self.query.to_json(),
            "buffer_m": self.buffer_m,
            "kinds": None if self.kinds is None else sorted(self.kinds),
        }

    @classmethod
    def from_json(cls, data: Mapping[str, Any]) -> AccessRule:
        unknown = set(data) - {"category", "query", "buffer_m", "kinds"}
        if unknown:
            raise ValueError(f"unknown access rule keys {sorted(unknown)}")
        kinds = data.get("kinds")
        return cls(
            category=str(data["category"]),
            query=TagQuery.of(data["query"]),
            buffer_m=float(data.get("buffer_m", 0.0)),
            kinds=None if kinds is None else frozenset(kinds),
        )


@dataclass(frozen=True)
class AccessPolicy:
    """Ordered rules; the first matching rule names a feature's category."""

    rules: tuple[AccessRule, ...]

    def __post_init__(self) -> None:
        # Overlapping partition contexts share most features, so each one is
        # classified once per policy; weak keys follow the features' lifetime.
        object.__setattr__(self, "_by_feature", WeakKeyDictionary())

    def __getstate__(self) -> dict[str, Any]:
        return {"rules": self.rules}

    def __setstate__(self, state: Mapping[str, Any]) -> None:
        object.__setattr__(self, "rules", state["rules"])
        self.__post_init__()

    def extended(self, extra: Iterable[AccessRule]) -> AccessPolicy:
        return AccessPolicy((*self.rules, *extra))

    @property
    def categories(self) -> tuple[str, ...]:
        return tuple(dict.fromkeys(r.category for r in self.rules))

    def classify(self, kind: str, tags: Mapping[str, str]) -> AccessRule | None:
        for rule in self.rules:
            if rule.matches(kind, tags):
                return rule
        return None

    def classify_feature(self, feature: Feature) -> AccessRule | None:
        cache = self._by_feature
        try:
            return cache[feature]
        except KeyError:
            rule = cache[feature] = self.classify(feature.kind, feature.tags)
            return rule

    def hash(self) -> str:
        return stable_hash_hex(
            canonical_json([r.to_json() for r in self.rules])
        )


DEFAULT_ACCESS_POLICY = AccessPolicy(
    (
        AccessRule(
            "healthcare",
            TagQuery.of(
                {
                    "amenity": [
                        "hospital",
                        "clinic",
                        "doctors",
                        "dentist",
                        "nursing_home",
                        "police",
                        "fire_station",
                    ],
                    "healthcare": "*",
                    "emergency": "*",
                }
            ),
            buffer_m=25.0,
        ),
        AccessRule(
            "education",
            TagQuery.of({"amenity": ["school", "kindergarten", "childcare"]}),
            buffer_m=25.0,
        ),
        AccessRule(
            "worship",
            TagQuery.of(
                {
                    "amenity": ["place_of_worship", "grave_yard"],
                    "landuse": ["cemetery", "religious"],
                }
            ),
            buffer_m=10.0,
        ),
        AccessRule(
            "restricted",
            TagQuery.of(
                {"landuse": "military", "military": "*", "amenity": "prison"}
            ),
            buffer_m=10.0,
        ),
        # Private roads are handled by RoadGraph walkability, not the mask.
        AccessRule(
            "restricted",
            TagQuery.of({"access": ["private", "no"]}),
            buffer_m=10.0,
            kinds=frozenset({"landuse", "building", "poi"}),
        ),
        AccessRule(
            "private_dwelling",
            TagQuery.of(
                {"building": ["house", "residential", "apartments", "detached"]}
            ),
            kinds=frozenset({"building"}),
        ),
        AccessRule(
            "highway",
            TagQuery.of({"highway": ["motorway", "trunk", "*_link"]}),
            buffer_m=15.0,
        ),
        AccessRule("railway", TagQuery.of({"railway": "*"}), buffer_m=8.0),
        AccessRule(
            "water",
            TagQuery.of({"natural": "water", "water": "*", "waterway": "*"}),
            buffer_m=3.0,
        ),
    )
)


@dataclass(frozen=True, eq=False)
class _CategoryGeometry:
    rings: list[np.ndarray] = field(default_factory=list)
    seg_a: list[np.ndarray] = field(default_factory=list)
    seg_b: list[np.ndarray] = field(default_factory=list)
    seg_buffer: list[np.ndarray] = field(default_factory=list)
    points: list[np.ndarray] = field(default_factory=list)
    point_radius: list[float] = field(default_factory=list)


@dataclass(frozen=True, eq=False)
class AccessMask:
    """Blocked space of one partition, per policy category.

    `query` reports the first category (policy order) blocking each point,
    so reason codes are deterministic when areas overlap.
    """

    policy: AccessPolicy
    source_ids: Mapping[str, tuple[str, ...]]
    _geometry: Mapping[str, _CategoryGeometry]
    _segments: Mapping[str, BufferedSegments]
    _points: Mapping[str, list[tuple[cKDTree, float]]]
    _ring_sets: Mapping[str, RingSet]

    @classmethod
    def build(
        cls, projected: Sequence[ProjectedFeature], policy: AccessPolicy
    ) -> AccessMask:
        geometry = {c: _CategoryGeometry() for c in policy.categories}
        ids: dict[str, list[str]] = {c: [] for c in policy.categories}
        for item in projected:
            feature = item.feature
            rule = policy.classify_feature(feature)
            if rule is None:
                continue
            geo = geometry[rule.category]
            ids[rule.category].append(feature.source_id)
            if item.is_area:
                for ring in item.parts:
                    if ring.shape[0] >= 3:
                        geo.rings.append(ring)
                        if rule.buffer_m > 0.0:
                            a, b = ring_segments(ring)
                            geo.seg_a.append(a)
                            geo.seg_b.append(b)
                            geo.seg_buffer.append(
                                np.full(a.shape[0], rule.buffer_m)
                            )
            elif item.parts[0].shape[0] >= 2:
                a, b = polyline_segments(item.parts[0])
                geo.seg_a.append(a)
                geo.seg_b.append(b)
                geo.seg_buffer.append(
                    np.full(a.shape[0], max(rule.buffer_m, _MIN_POINT_RADIUS_M))
                )
            else:
                geo.points.append(item.parts[0][0])
                geo.point_radius.append(max(rule.buffer_m, _MIN_POINT_RADIUS_M))
        segments = {}
        points = {}
        for category, geo in geometry.items():
            if geo.seg_a:
                segments[category] = BufferedSegments(
                    np.concatenate(geo.seg_a),
                    np.concatenate(geo.seg_b),
                    np.concatenate(geo.seg_buffer),
                )
            if geo.points:
                pts = np.array(geo.points)
                radii = np.array(geo.point_radius)
                points[category] = [
                    (cKDTree(pts[radii == r]), float(r))
                    for r in np.unique(radii)
                ]
        return cls(
            policy=policy,
            source_ids={c: tuple(sorted(v)) for c, v in ids.items()},
            _geometry=geometry,
            _segments=segments,
            _points=points,
            _ring_sets={
                c: RingSet(geo.rings)
                for c, geo in geometry.items()
                if geo.rings
            },
        )

    def query(self, en: np.ndarray) -> np.ndarray:
        """Blocking category index into `policy.categories` per point, or -1."""
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        result = np.full(en.shape[0], -1, dtype=np.int64)
        for index, category in enumerate(self.policy.categories):
            open_ = np.flatnonzero(result < 0)
            if open_.size == 0:
                break
            hit = self._blocked(category, en[open_])
            result[open_[hit]] = index
        return result

    def blocked(self, en: np.ndarray) -> np.ndarray:
        return self.query(en) >= 0

    def reasons(self, en: np.ndarray) -> list[str | None]:
        categories = self.policy.categories
        return [
            None if c < 0 else f"access_mask:{categories[c]}"
            for c in self.query(en)
        ]

    def rings(self, category: str) -> list[np.ndarray]:
        return list(self._geometry[category].rings)

    def _blocked(self, category: str, en: np.ndarray) -> np.ndarray:
        hit = np.zeros(en.shape[0], dtype=np.bool_)
        if category in self._ring_sets:
            hit |= self._ring_sets[category].first(en) >= 0
        if category in self._segments:
            rest = np.flatnonzero(~hit)
            if rest.size:
                hit[rest] = self._segments[category].covers(en[rest])
        for tree, radius in self._points.get(category, ()):
            rest = np.flatnonzero(~hit)
            if rest.size:
                dist, _ = tree.query(
                    en[rest], distance_upper_bound=radius * 1.0001
                )
                hit[rest] = dist <= radius
        return hit
