from __future__ import annotations

from collections.abc import Callable, Iterable

import numpy as np

from engine.location.local_frame import Frame
from engine.location.osm_gis import GISFeature
from engine.location.placement.config import PlacementConfig
from engine.location.placement.models import (
    LayerType,
    SemanticRegion,
)
from engine.location.placement.osm_semantics import (
    _polygon_rings,
    _waterway_half_width_meters,
)
from engine.location.placement.road_profiles import road_reach_m
from engine.placement_index import RegionIndex

# region_index.h buckets the regions' shapes in cells this wide.
_INDEX_CELL_M = 16.0


def _region_index(regions: list[SemanticRegion]) -> RegionIndex:
    rings = [
        (i, r.ring)
        for i, r in enumerate(regions)
        if r.ring is not None and r.ring.shape[0] >= 3
    ]
    lines = [
        (i, r)
        for i, r in enumerate(regions)
        if r.ring is None and r.line_segment_starts.shape[0] > 0
    ]

    def stacked(arrays: list[np.ndarray]) -> np.ndarray:
        if not arrays:
            return np.zeros((0, 2), np.float64)
        return np.ascontiguousarray(np.concatenate(arrays), np.float64)

    def indices(values) -> np.ndarray:
        return np.ascontiguousarray(np.asarray(values, np.uint32).ravel())

    return RegionIndex.build(
        stacked([ring for _, ring in rings]),
        indices(np.cumsum([0] + [ring.shape[0] for _, ring in rings])),
        indices([i for i, _ in rings]),
        stacked([r.line_segment_starts for _, r in lines]),
        stacked([r.line_segment_ends for _, r in lines]),
        np.ascontiguousarray(
            np.concatenate(
                [np.zeros(0)] + [r.line_segment_buffers for _, r in lines]
            ),
            np.float64,
        ),
        indices(
            np.concatenate(
                [np.zeros(0)]
                + [np.full(r.line_segment_starts.shape[0], i) for i, r in lines]
            )
        ),
        len(regions),
        _INDEX_CELL_M,
    )


def _shape(semantic: SemanticRegion) -> np.ndarray | None:
    return semantic.ring if semantic.ring is not None else semantic.line


def _boxes_overlap(
    a_lo: np.ndarray, a_hi: np.ndarray, b_lo: np.ndarray, b_hi: np.ndarray
) -> bool:
    return not (
        a_hi[0] < b_lo[0]
        or a_lo[0] > b_hi[0]
        or a_hi[1] < b_lo[1]
        or a_lo[1] > b_hi[1]
    )


class RegionMap:
    """View of the OSM features in local `frame` meters."""

    def __init__(
        self,
        features: list[GISFeature],
        frame: Frame,
        generic_region: SemanticRegion,
        cfg: PlacementConfig | None = None,
    ):
        self.frame = frame
        self.cfg = cfg or PlacementConfig()
        self.generic_region = generic_region
        self.semantic_regions: list[SemanticRegion] = []

        for feature in features:
            layer_type = self.cfg.osm_kinds.layer_of(feature)
            if layer_type == LayerType.ROAD:
                local = self.frame.to_local(feature.coordinates)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion(
                            LayerType.ROAD.value,
                            feature,
                            line=local,
                            buffer=(
                                road_reach_m(feature.tags)
                                + self.cfg.road_safety_margin
                            ),
                        )
                    )
                continue
            if (
                layer_type == LayerType.WATER
                and feature.geometry_type == "line"
            ):
                local = self.frame.to_local(feature.coordinates)
                if local.shape[0] >= 2:
                    self.semantic_regions.append(
                        SemanticRegion(
                            LayerType.WATER.value,
                            feature,
                            line=local,
                            buffer=_waterway_half_width_meters(
                                feature.tags, self.cfg
                            )
                            + self.cfg.road_safety_margin,
                        )
                    )
                continue
            rings = [self.frame.to_local(r) for r in _polygon_rings(feature)]
            rings = [r for r in rings if r.shape[0] >= 3]
            if not rings:
                continue
            outer = max(rings, key=lambda r: r.shape[0])
            semantic_kind = self.cfg.osm_kinds.kind_of(feature)
            if semantic_kind is not None:
                self.semantic_regions.append(
                    SemanticRegion(
                        semantic_kind,
                        feature,
                        ring=outer,
                    )
                )

        self._rebuild_spatial_index()

    def _rebuild_spatial_index(self) -> None:
        """Indexes the semantic regions for the exclusion queries; after any
        change to them."""
        self._index = _region_index(self.semantic_regions)
        self._region_of = {
            id(region): i for i, region in enumerate(self.semantic_regions)
        }
        self._selections: dict[tuple, np.ndarray] = {}
        self._clip = _region_index([self.generic_region])

    def __fingerprint__(self):
        return (self.generic_region, self.semantic_regions)

    def window(self, lo: np.ndarray, hi: np.ndarray) -> RegionMap:
        """The map of the regions whose ground (a line's with its buffer)
        reaches box [`lo`, `hi`]; regions without geometry stay. Keeps the
        generic region."""
        local = RegionMap.__new__(RegionMap)
        local.frame = self.frame
        local.cfg = self.cfg
        local.generic_region = self.generic_region
        local.semantic_regions = []
        for semantic in self.semantic_regions:
            shape = _shape(semantic)
            if shape is None or (
                shape.shape[0] > 0
                and _boxes_overlap(
                    semantic.bounds_min, semantic.bounds_max, lo, hi
                )
            ):
                local.semantic_regions.append(semantic)
        local._rebuild_spatial_index()
        return local

    def kinds_within(self, lo: np.ndarray, hi: np.ndarray) -> set[str]:
        """The kinds of the regions whose ring or centre line reaches box
        [`lo`, `hi`], and of those without geometry."""
        kinds = set()
        for semantic in self.semantic_regions:
            shape = _shape(semantic)
            if shape is None or (
                shape.shape[0] > 0
                and _boxes_overlap(shape.min(axis=0), shape.max(axis=0), lo, hi)
            ):
                kinds.add(semantic.kind)
        return kinds

    def _shape_of(self, region: SemanticRegion) -> tuple[RegionIndex, int]:
        if region is self.generic_region:
            return self._clip, 0
        i = self._region_of.get(id(region))
        if i is None:
            return _region_index([region]), 0
        return self._index, i

    def inside(self, points: np.ndarray, region: SemanticRegion) -> np.ndarray:
        """Which `points` are inside `region`'s ring; a region outside the
        map is indexed for this call alone."""
        index, i = self._shape_of(region)
        return index.inside(
            np.ascontiguousarray(points, np.float64).reshape(-1, 2), i
        )

    def edge_distance(
        self, points: np.ndarray, region: SemanticRegion
    ) -> np.ndarray:
        """Each point's distance to the nearest edge of `region`'s ring, as
        `inside` takes it; infinite without one."""
        index, i = self._shape_of(region)
        return index.edge_distance(
            np.ascontiguousarray(points, np.float64).reshape(-1, 2), i
        )

    def regions_of_kind(self, kind: str) -> list[SemanticRegion]:
        return [
            semantic
            for semantic in self.semantic_regions
            if semantic.kind == kind
        ]

    def rings_for_kind(self, kind: str) -> list[np.ndarray]:
        return [
            semantic.ring
            for semantic in self.regions_of_kind(kind)
            if semantic.ring is not None
        ]

    def line_segments(
        self,
        kind: str,
        keep: Callable[[SemanticRegion], bool] | None = None,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The segments of `kind`'s lines, of those `keep` keeps when given,
        and each one's buffer."""
        starts: list[np.ndarray] = []
        ends: list[np.ndarray] = []
        buffers: list[float] = []
        for semantic in self.regions_of_kind(kind):
            if semantic.line is None:
                continue
            if keep is not None and not keep(semantic):
                continue
            line = semantic.line
            for idx in range(line.shape[0] - 1):
                starts.append(line[idx])
                ends.append(line[idx + 1])
                buffers.append(float(semantic.buffer))
        if not starts:
            return (
                np.zeros((0, 2), np.float64),
                np.zeros((0, 2), np.float64),
                np.zeros((0,), np.float64),
            )
        return (
            np.vstack(starts),
            np.vstack(ends),
            np.asarray(buffers, np.float64),
        )

    def selection(
        self, kinds: Iterable[str], *, but: bool = False
    ) -> np.ndarray:
        """Flags over the semantic regions for `exclude_selected`: those of
        `kinds`, or with `but` every other one."""
        key = (frozenset(kinds), but)
        selected = self._selections.get(key)
        if selected is None:
            selected = np.array(
                [(r.kind in key[0]) != but for r in self.semantic_regions],
                dtype=bool,
            )
            self._selections[key] = selected
        return selected

    def exclude_selected(
        self,
        points: np.ndarray,
        selected: np.ndarray | None,
        radii: np.ndarray | None = None,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of discs (`points`, `radii`, points without) touching
        the semantic regions `selected` flags, every one when None, other
        than `ignore_region`: inside a ring, within the radius of a ring
        edge, or within a line's buffer plus the radius."""
        points = np.ascontiguousarray(points, np.float64).reshape(-1, 2)
        radii = (
            np.zeros(points.shape[0])
            if radii is None
            else np.ascontiguousarray(radii, np.float64).reshape(-1)
        )
        ignore = (
            -1
            if ignore_region is None
            else self._region_of.get(id(ignore_region), -1)
        )
        return self._index.touches(points, radii, selected, ignore)

    def exclude_regions(
        self,
        points: np.ndarray,
        regions: list[SemanticRegion],
    ) -> np.ndarray:
        """Bool mask of points inside the given semantic regions (of this
        map; others are not indexed)."""
        selected = np.zeros(len(self.semantic_regions), dtype=bool)
        selected[
            [
                self._region_of[id(r)]
                for r in regions
                if id(r) in self._region_of
            ]
        ] = True
        return self.exclude_selected(points, selected)

    def exclude_footprints(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of circular footprints overlapping any region."""
        return self.exclude_selected(points, None, radii, ignore_region)

    def exclude_kind(self, points: np.ndarray, kind: str) -> np.ndarray:
        return self.exclude_selected(points, self.selection([kind]))

    def exclude_all(
        self,
        points: np.ndarray,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of points inside any semantic region."""
        return self.exclude_selected(points, None, None, ignore_region)
