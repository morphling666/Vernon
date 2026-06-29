from __future__ import annotations

import numpy as np

from engine.location.osm_gis import (
    GISFeature,
    GlobalPosition,
    estimate_road_width_meters,
)
from engine.location.placement.config import PlacementConfig
from engine.location.placement.footprint import MeshFootprintIndex
from engine.location.placement.geometry import (
    _points_in_polygon,
    _segment_distances,
)
from engine.location.placement.models import (
    LayerType,
    MeshFootprint,
    SemanticRegion,
)
from engine.location.placement.osm_semantics import (
    _layer_type_of,
    _lonlat_ring_to_local,
    _polygon_rings,
    _semantic_kind_of,
    _waterway_half_width_meters,
)

_SPATIAL_GRID_SIZE = 32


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
    """Local-frame view of the OSM features around an anchor."""

    def __init__(
        self,
        features: list[GISFeature],
        anchor: GlobalPosition,
        generic_region: SemanticRegion,
        cfg: PlacementConfig | None = None,
    ):
        self._anchor = anchor
        self.cfg = cfg or PlacementConfig()
        self.generic_region = generic_region
        self.semantic_regions: list[SemanticRegion] = []
        self.footprint_index = MeshFootprintIndex(
            (generic_region.bounds_min, generic_region.bounds_max)
        )

        for feature in features:
            layer_type = _layer_type_of(feature)
            if layer_type == LayerType.ROAD:
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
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
                local = _lonlat_ring_to_local(feature.coordinates, self._anchor)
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
            rings = [
                _lonlat_ring_to_local(r, anchor)
                for r in _polygon_rings(feature)
            ]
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

    def _candidate_region_points(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        regions: list[SemanticRegion],
        ignore_region: SemanticRegion | None = None,
    ) -> dict[int, list[int]]:
        if points.shape[0] == 0 or not regions:
            return {}
        selected_ids = (
            None
            if regions is self.semantic_regions
            else {id(region) for region in regions}
        )
        candidates: dict[int, list[int]] = {}
        if points.shape[0] > 16 and not np.any(radii > 0.0):
            point_cells = self._spatial_index.point_cells(points)
            unique_cells, inverse = np.unique(
                point_cells, axis=0, return_inverse=True
            )
            for cell_idx, cell in enumerate(unique_cells):
                point_indices = np.flatnonzero(inverse == cell_idx)
                region_indices = self._spatial_index.cells.get(
                    (int(cell[0]), int(cell[1])), ()
                )
                for region_idx in region_indices:
                    region = self.semantic_regions[region_idx]
                    if ignore_region is not None and region is ignore_region:
                        continue
                    if (
                        selected_ids is not None
                        and id(region) not in selected_ids
                    ):
                        continue
                    candidates.setdefault(region_idx, []).extend(
                        int(idx) for idx in point_indices
                    )
            return candidates
        for point_idx, point in enumerate(points):
            radius = float(radii[point_idx])
            for region_idx in self._spatial_index.query(
                point - radius, point + radius
            ):
                region = self.semantic_regions[region_idx]
                if ignore_region is not None and region is ignore_region:
                    continue
                if selected_ids is not None and id(region) not in selected_ids:
                    continue
                candidates.setdefault(region_idx, []).append(point_idx)
        return candidates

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
                starts = line_starts[segment_mask]
                ends = line_ends[segment_mask]
                buffers = line_buffers[segment_mask]
                dist = _segment_distances(points, starts, ends)
                near = dist <= max_buf
                if near.any():
                    blocked[near] |= self._linear_blocked(
                        points[near],
                        starts,
                        ends,
                        buffers,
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
        if points.shape[0] > 16:
            return self._exclude_regions_vectorized(points, regions, None)
        blocked = np.zeros(points.shape[0], dtype=bool)
        radii = np.zeros(points.shape[0], dtype=np.float64)
        for region_idx, point_indices in self._candidate_region_points(
            points, radii, regions
        ).items():
            region = self.semantic_regions[region_idx]
            idx = np.asarray(point_indices, dtype=np.int64)
            candidate_points = points[idx]
            in_bounds = np.all(
                (candidate_points >= region.bounds_min)
                & (candidate_points <= region.bounds_max),
                axis=1,
            )
            if not np.any(in_bounds):
                continue
            idx = idx[in_bounds]
            candidate_points = candidate_points[in_bounds]
            if region.ring is not None:
                blocked[idx] |= _points_in_polygon(
                    candidate_points, region.ring
                )
                continue
            if region.line_segment_starts.shape[0] == 0:
                continue
            blocked[idx] |= self._linear_blocked(
                candidate_points,
                region.line_segment_starts,
                region.line_segment_ends,
                region.line_segment_buffers,
            )
        return blocked

    def exclude_footprints(
        self,
        points: np.ndarray,
        radii: np.ndarray,
        ignore_region: SemanticRegion | None = None,
    ) -> np.ndarray:
        """Bool mask of circular footprints overlapping selected regions."""
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        blocked = np.zeros(points.shape[0], dtype=bool)
        footprint_radii = np.asarray(radii, dtype=np.float64)
        for region_idx, point_indices in self._candidate_region_points(
            points, footprint_radii, self.semantic_regions, ignore_region
        ).items():
            region = self.semantic_regions[region_idx]
            idx = np.asarray(point_indices, dtype=np.int64)
            candidate_points = points[idx]
            candidate_radii = footprint_radii[idx]
            min_xy = region.bounds_min - candidate_radii[:, None]
            max_xy = region.bounds_max + candidate_radii[:, None]
            in_bounds = np.all(
                (candidate_points >= min_xy) & (candidate_points <= max_xy),
                axis=1,
            )
            if not np.any(in_bounds):
                continue
            idx = idx[in_bounds]
            candidate_points = candidate_points[in_bounds]
            candidate_radii = candidate_radii[in_bounds]
            if region.ring is not None:
                inside = _points_in_polygon(candidate_points, region.ring)
                edge_dist = _segment_distances(
                    candidate_points,
                    region.ring_segment_starts,
                    region.ring_segment_ends,
                )
                blocked[idx] |= inside | (edge_dist <= candidate_radii)
                continue
            if region.line_segment_starts.shape[0] == 0:
                continue
            line_buffer = float(region.line_segment_buffers.max())
            distances = _segment_distances(
                candidate_points,
                region.line_segment_starts,
                region.line_segment_ends,
            )
            blocked[idx] |= distances <= line_buffer + candidate_radii
        return blocked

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
        if points.shape[0] > 16:
            return self._exclude_regions_vectorized(
                points, self.semantic_regions, ignore_region
            )
        blocked = np.zeros(points.shape[0], dtype=bool)
        radii = np.zeros(points.shape[0], dtype=np.float64)
        for region_idx, point_indices in self._candidate_region_points(
            points, radii, self.semantic_regions, ignore_region
        ).items():
            region = self.semantic_regions[region_idx]
            idx = np.asarray(point_indices, dtype=np.int64)
            candidate_points = points[idx]
            in_bounds = np.all(
                (candidate_points >= region.bounds_min)
                & (candidate_points <= region.bounds_max),
                axis=1,
            )
            if not np.any(in_bounds):
                continue
            idx = idx[in_bounds]
            candidate_points = candidate_points[in_bounds]
            if region.ring is not None:
                blocked[idx] |= _points_in_polygon(
                    candidate_points, region.ring
                )
                continue
            if region.line_segment_starts.shape[0] == 0:
                continue
            blocked[idx] |= self._linear_blocked(
                candidate_points,
                region.line_segment_starts,
                region.line_segment_ends,
                region.line_segment_buffers,
            )
        return blocked

    def _linear_blocked(
        self,
        points: np.ndarray,
        seg_a: np.ndarray,
        seg_b: np.ndarray,
        seg_buffer: np.ndarray,
    ) -> np.ndarray:
        if points.shape[0] == 0 or seg_a.shape[0] == 0:
            return np.zeros(points.shape[0], dtype=bool)
        ab = seg_b - seg_a
        ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18
        blocked = np.zeros(points.shape[0], dtype=bool)
        chunk = max(1, 2_000_000 // max(1, seg_a.shape[0]))
        buf = seg_buffer
        for start in range(0, points.shape[0], chunk):
            p = points[start : start + chunk]
            ap = p[:, None, :] - seg_a[None, :, :]
            raw_t = np.einsum("nsj,sj->ns", ap, ab) / ab_len2[None, :]
            t = np.clip(raw_t, 0, 1)
            proj = seg_a[None, :, :] + t[:, :, None] * ab[None, :, :]
            d = np.linalg.norm(p[:, None, :] - proj, axis=2)
            blocked[start : start + chunk] = (d <= buf[None, :]).any(axis=1)
        return blocked
