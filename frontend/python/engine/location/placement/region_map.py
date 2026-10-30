from __future__ import annotations

from collections.abc import Callable, Iterable

import numpy as np

from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature
from engine.location.placement.config import PlacementConfig
from engine.location.placement.footprint import MeshFootprintIndex
from engine.location.placement.models import (
    LayerType,
    MeshFootprint,
    SemanticRegion,
)
from engine.location.placement.osm_semantics import (
    _layer_type_of,
    _polygon_rings,
    _semantic_kind_of,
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


class RegionMap:
    """View of the OSM features in local `frame` meters."""

    def __init__(
        self,
        features: list[GISFeature],
        frame: LocalFrame,
        generic_region: SemanticRegion,
        cfg: PlacementConfig | None = None,
    ):
        self.frame = frame
        self.cfg = cfg or PlacementConfig()
        self.generic_region = generic_region
        self.semantic_regions: list[SemanticRegion] = []
        self.footprint_index = MeshFootprintIndex(
            (generic_region.bounds_min, generic_region.bounds_max)
        )

        for feature in features:
            layer_type = _layer_type_of(feature)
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
            semantic_kind = _semantic_kind_of(feature, self.cfg)
            if semantic_kind is not None:
                self.semantic_regions.append(
                    SemanticRegion(
                        semantic_kind,
                        feature,
                        ring=outer,
                    )
                )

        self._rebuild_spatial_index()

    def serialize_footprints(self, path) -> None:
        footprints = self.footprint_index.footprints
        centers = np.zeros((len(footprints), 2), dtype=np.float64)
        radii = np.zeros((len(footprints),), dtype=np.float64)
        yaws = np.zeros((len(footprints),), dtype=np.float64)
        box_sizes = np.zeros((len(footprints), 2), dtype=np.float64)
        has_box = np.zeros((len(footprints),), dtype=bool)
        for idx, footprint in enumerate(footprints):
            centers[idx] = footprint.center
            radii[idx] = footprint.radius
            yaws[idx] = footprint.yaw
            if footprint.box_size is not None:
                box_sizes[idx] = footprint.box_size
                has_box[idx] = True
        labels = np.asarray(
            [footprint.label for footprint in footprints], dtype=np.str_
        )
        np.savez_compressed(
            path,
            version=np.array([1], dtype=np.int32),
            grid_size=np.array(
                [self.footprint_index.grid_size], dtype=np.int32
            ),
            bounds_min=self.generic_region.bounds_min,
            bounds_max=self.generic_region.bounds_max,
            centers=centers,
            radii=radii,
            yaws=yaws,
            box_sizes=box_sizes,
            has_box=has_box,
            labels=labels,
        )

    def load_footprints(self, path) -> None:
        with np.load(path, allow_pickle=False) as data:
            version = int(data["version"][0])
            if version != 1:
                raise ValueError(
                    f"unsupported footprint cache version: {version}"
                )
            grid_size = int(data["grid_size"][0])
            bounds = (
                np.asarray(data["bounds_min"], dtype=np.float64),
                np.asarray(data["bounds_max"], dtype=np.float64),
            )
            index = MeshFootprintIndex(bounds, grid_size)
            centers = np.asarray(data["centers"], dtype=np.float64)
            radii = np.asarray(data["radii"], dtype=np.float64)
            yaws = np.asarray(data["yaws"], dtype=np.float64)
            box_sizes = np.asarray(data["box_sizes"], dtype=np.float64)
            has_box = np.asarray(data["has_box"], dtype=bool)
            labels = np.asarray(data["labels"], dtype=np.str_)
            for idx, label in enumerate(labels):
                index.insert(
                    MeshFootprint(
                        label=str(label),
                        center=centers[idx].copy(),
                        radius=float(radii[idx]),
                        yaw=float(yaws[idx]),
                        box_size=(
                            box_sizes[idx].copy()
                            if bool(has_box[idx])
                            else None
                        ),
                    )
                )
            index.validate()
            self.footprint_index = index

    def _rebuild_spatial_index(self) -> None:
        """Indexes the semantic regions for the exclusion queries; after any
        change to them."""
        self._index = _region_index(self.semantic_regions)
        self._region_of = {
            id(region): i for i, region in enumerate(self.semantic_regions)
        }
        self._selections: dict[tuple, np.ndarray] = {}
        self._clip = _region_index([self.generic_region])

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
