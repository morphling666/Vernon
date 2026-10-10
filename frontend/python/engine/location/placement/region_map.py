from __future__ import annotations

import numpy as np

from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature, estimate_road_width_meters
from engine.location.placement.config import PlacementConfig
from engine.location.placement.footprint import MeshFootprintIndex
from engine.location.placement.geometry import (
    _point_segment_distances,
    _points_in_polygon,
    _points_near_segments,
    _ring_parity,
)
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

_SPATIAL_GRID_SIZE = 32
# Point batches up to this size are tested against their nearby regions in one
# (points x segments) pass; larger batches use the bbox-filtered sweep.
_SMALL_QUERY = 16


class _SpatialIndex:
    def __init__(
        self,
        regions: list[SemanticRegion],
        bounds: tuple[np.ndarray, np.ndarray] | None,
    ):
        self.regions = regions
        self.cells: dict[tuple[int, int], list[int]] = {}
        self.bounds_min, self.bounds_max = self._index_bounds(regions, bounds)
        extent = self.bounds_max - self.bounds_min
        extent[extent <= 1e-9] = 1.0
        self.cell_size = extent / float(_SPATIAL_GRID_SIZE)
        for idx, region in enumerate(regions):
            self._insert(idx, region.bounds_min, region.bounds_max)

    @staticmethod
    def _index_bounds(
        regions: list[SemanticRegion],
        bounds: tuple[np.ndarray, np.ndarray] | None,
    ) -> tuple[np.ndarray, np.ndarray]:
        if bounds is not None:
            return (
                np.asarray(bounds[0], dtype=np.float64).copy(),
                np.asarray(bounds[1], dtype=np.float64).copy(),
            )
        if not regions:
            return (
                np.array([-1.0, -1.0], dtype=np.float64),
                np.array([1.0, 1.0], dtype=np.float64),
            )
        mins = np.vstack([region.bounds_min for region in regions])
        maxs = np.vstack([region.bounds_max for region in regions])
        bounds_min = mins.min(axis=0)
        bounds_max = maxs.max(axis=0)
        if np.any(bounds_max <= bounds_min):
            bounds_max = bounds_min + 1.0
        return bounds_min, bounds_max

    def _cell_range(
        self, min_xy: np.ndarray, max_xy: np.ndarray
    ) -> tuple[range, range]:
        clipped_min = np.clip(min_xy, self.bounds_min, self.bounds_max)
        clipped_max = np.clip(max_xy, self.bounds_min, self.bounds_max)
        lo = np.minimum(clipped_min, clipped_max)
        hi = np.maximum(clipped_min, clipped_max)
        min_cell = np.floor((lo - self.bounds_min) / self.cell_size).astype(
            np.int64
        )
        max_cell = np.floor((hi - self.bounds_min) / self.cell_size).astype(
            np.int64
        )
        min_cell = np.clip(min_cell, 0, _SPATIAL_GRID_SIZE - 1)
        max_cell = np.clip(max_cell, 0, _SPATIAL_GRID_SIZE - 1)
        return (
            range(int(min_cell[0]), int(max_cell[0]) + 1),
            range(int(min_cell[1]), int(max_cell[1]) + 1),
        )

    def _insert(
        self, region_idx: int, min_xy: np.ndarray, max_xy: np.ndarray
    ) -> None:
        xs, ys = self._cell_range(min_xy, max_xy)
        for ix in xs:
            for iy in ys:
                self.cells.setdefault((ix, iy), []).append(region_idx)

    def query(self, min_xy: np.ndarray, max_xy: np.ndarray) -> list[int]:
        xs, ys = self._cell_range(min_xy, max_xy)
        out: list[int] = []
        seen: set[int] = set()
        for ix in xs:
            for iy in ys:
                for idx in self.cells.get((ix, iy), ()):
                    if idx in seen:
                        continue
                    seen.add(idx)
                    out.append(idx)
        return out

    def point_cells(self, points: np.ndarray) -> np.ndarray:
        clipped = np.clip(points, self.bounds_min, self.bounds_max)
        cells = np.floor((clipped - self.bounds_min) / self.cell_size).astype(
            np.int64
        )
        return np.clip(cells, 0, _SPATIAL_GRID_SIZE - 1)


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
                                estimate_road_width_meters(feature.tags) * 0.5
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
        self._spatial_index = _SpatialIndex(
            self.semantic_regions,
            (self.generic_region.bounds_min, self.generic_region.bounds_max),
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
        self, kind: str
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        starts: list[np.ndarray] = []
        ends: list[np.ndarray] = []
        buffers: list[float] = []
        for semantic in self.regions_of_kind(kind):
            if semantic.line is None:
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

    def _exclude_regions_vectorized(
        self,
        points: np.ndarray,
        regions: list[SemanticRegion],
        ignore_region: SemanticRegion | None,
    ) -> np.ndarray:
        blocked = np.zeros(points.shape[0], dtype=bool)
        ring_regions = [
            region
            for region in regions
            if region.ring is not None
            and (ignore_region is None or region is not ignore_region)
        ]
        if ring_regions:
            ring_mins = np.vstack(
                [region.bounds_min for region in ring_regions]
            )
            ring_maxs = np.vstack(
                [region.bounds_max for region in ring_regions]
            )
            in_bbox = np.all(
                (points[:, None, :] >= ring_mins[None, :, :])
                & (points[:, None, :] <= ring_maxs[None, :, :]),
                axis=2,
            )
            for idx in np.flatnonzero(in_bbox.any(axis=0)):
                maybe = in_bbox[:, idx]
                blocked[maybe] |= _points_in_polygon(
                    points[maybe], ring_regions[idx].ring
                )

        line_regions = [
            region
            for region in regions
            if region.line_segment_starts.shape[0] > 0
            and (ignore_region is None or region is not ignore_region)
        ]
        if line_regions:
            line_starts = np.vstack(
                [region.line_segment_starts for region in line_regions]
            )
            line_ends = np.vstack(
                [region.line_segment_ends for region in line_regions]
            )
            line_buffers = np.concatenate(
                [region.line_segment_buffers for region in line_regions]
            )
            max_buf = float(line_buffers.max())
            min_xy = points.min(axis=0) - max_buf
            max_xy = points.max(axis=0) + max_buf
            seg_min = np.minimum(line_starts, line_ends)
            seg_max = np.maximum(line_starts, line_ends)
            segment_mask = np.all(
                (seg_max >= min_xy) & (seg_min <= max_xy), axis=1
            )
            if segment_mask.any():
                blocked |= _points_near_segments(
                    points,
                    line_starts[segment_mask],
                    line_ends[segment_mask],
                    line_buffers[segment_mask],
                )
        return blocked

    def _regions_near(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        regions: list[SemanticRegion],
        ignore_region: SemanticRegion | None,
    ) -> list[SemanticRegion]:
        """Selected regions whose index cells overlap any point's disc."""
        selected = (
            None
            if regions is self.semantic_regions
            else {id(region) for region in regions}
        )
        seen: set[int] = set()
        out: list[SemanticRegion] = []
        for point, radius in zip(points, radii, strict=True):
            for idx in self._spatial_index.query(
                point - radius, point + radius
            ):
                if idx in seen:
                    continue
                seen.add(idx)
                region = self.semantic_regions[idx]
                if region is ignore_region:
                    continue
                if selected is not None and id(region) not in selected:
                    continue
                out.append(region)
        return out

    @staticmethod
    def _blocked_by(
        points: np.ndarray,
        radii: np.ndarray,
        regions: list[SemanticRegion],
    ) -> np.ndarray:
        """Discs (points, radii) touching any region: inside a ring, within
        `radius` of a ring edge, or within `buffer + radius` of a line.

        All regions are tested in one batched pass; region bounds are only a
        prefilter for the exact tests, so skipping them changes nothing.
        """
        rings = [
            r for r in regions if r.ring is not None and r.ring.shape[0] >= 3
        ]
        lines = [
            r
            for r in regions
            if r.ring is None and r.line_segment_starts.shape[0] > 0
        ]
        blocked = np.zeros(points.shape[0], dtype=bool)
        if rings:
            a = np.concatenate([r.ring_segment_starts for r in rings])
            b = np.concatenate([r.ring_segment_ends for r in rings])
            counts = [r.ring_segment_starts.shape[0] for r in rings]
            offsets = np.cumsum([0, *counts[:-1]])
            blocked |= _ring_parity(points, a, b, offsets).any(axis=1)
            if np.any(radii > 0.0):
                dist = _point_segment_distances(points, a, b)
                blocked |= (dist <= radii[:, None]).any(axis=1)
        if lines:
            a = np.concatenate([r.line_segment_starts for r in lines])
            b = np.concatenate([r.line_segment_ends for r in lines])
            buffers = np.concatenate([r.line_segment_buffers for r in lines])
            dist = _point_segment_distances(points, a, b)
            blocked |= (dist <= buffers + radii[:, None]).any(axis=1)
        return blocked

    def _exclude_small(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        regions: list[SemanticRegion],
        ignore_region: SemanticRegion | None,
    ) -> np.ndarray:
        blocked = np.zeros(points.shape[0], dtype=bool)
        for start in range(0, points.shape[0], _SMALL_QUERY):
            p = points[start : start + _SMALL_QUERY]
            r = radii[start : start + _SMALL_QUERY]
            near = self._regions_near(p, r, regions, ignore_region)
            if near:
                blocked[start : start + _SMALL_QUERY] = self._blocked_by(
                    p, r, near
                )
        return blocked

    def exclude_regions(
        self,
        points: np.ndarray,
        regions: list[SemanticRegion],
    ) -> np.ndarray:
        """Bool mask of points inside the selected semantic regions."""
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        if points.shape[0] > _SMALL_QUERY:
            return self._exclude_regions_vectorized(points, regions, None)
        radii = np.zeros(points.shape[0], dtype=np.float64)
        return self._exclude_small(points, radii, regions, None)

    def exclude_footprints(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of circular footprints overlapping any region."""
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        return self._exclude_small(
            points,
            np.asarray(radii, dtype=np.float64),
            self.semantic_regions,
            ignore_region,
        )

    def exclude_kind(self, points: np.ndarray, kind: str) -> np.ndarray:
        return self.exclude_regions(points, self.regions_of_kind(kind))

    def exclude_all(
        self,
        points: np.ndarray,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of points inside any semantic region."""
        if ignore_region is None:
            return self.exclude_regions(points, self.semantic_regions)
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        if points.shape[0] > _SMALL_QUERY:
            return self._exclude_regions_vectorized(
                points, self.semantic_regions, ignore_region
            )
        radii = np.zeros(points.shape[0], dtype=np.float64)
        return self._exclude_small(
            points, radii, self.semantic_regions, ignore_region
        )
