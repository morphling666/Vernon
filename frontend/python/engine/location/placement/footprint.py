from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache
from typing import TYPE_CHECKING

import numpy as np

from engine.location.placement.config import PlacementConfig
from engine.location.placement.geometry import (
    _points_in_polygon,
    _segment_distances,
)
from engine.location.placement.models import (
    MeshFootprint,
    MeshFootprintSpec,
    PlacedMesh,
)

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap

_DEFAULT_FOOTPRINT_SPEC = MeshFootprintSpec(0.75)
_FOOTPRINT_CATEGORY_SPECS: dict[str, MeshFootprintSpec] = {
    "building": MeshFootprintSpec(6.0, (12.0, 12.0)),
    "tree": MeshFootprintSpec(2.4),
    "plant": MeshFootprintSpec(0.9),
    "rock": MeshFootprintSpec(1.1),
    "fence": MeshFootprintSpec(1.7, (3.0, 0.45)),
    "hedge": MeshFootprintSpec(1.8, (3.2, 0.8)),
    "prop": MeshFootprintSpec(1.0),
    "ruin": MeshFootprintSpec(2.2, (3.6, 1.2)),
    "none": _DEFAULT_FOOTPRINT_SPEC,
}


@lru_cache(maxsize=1)
def _default_theme_library():
    return PlacementConfig().theme_library


def mesh_footprint(
    mesh: PlacedMesh,
    *,
    radius: float | None = None,
    box_size: tuple[float, float] | None = None,
    cfg: PlacementConfig | None = None,
) -> MeshFootprint:
    library = cfg.theme_library if cfg is not None else _default_theme_library()
    footprint = library.assets.get(mesh.label)
    category = "building" if mesh.label == "building" else None
    if footprint is not None:
        category = footprint.footprint
    spec = _FOOTPRINT_CATEGORY_SPECS.get(
        category or "none", _DEFAULT_FOOTPRINT_SPEC
    )
    scale = max(float(mesh.size_scale), 0.01)
    footprint_radius = float(
        radius if radius is not None else spec.radius * scale
    )
    raw_box = box_size if box_size is not None else spec.box_size
    footprint_box = (
        np.asarray(raw_box, dtype=np.float64) * (1.0 if box_size else scale)
        if raw_box is not None
        else None
    )
    return MeshFootprint(
        label=mesh.label,
        center=np.array([mesh.center[0], mesh.center[1]], dtype=np.float64),
        radius=footprint_radius,
        yaw=float(mesh.yaw),
        box_size=footprint_box,
    )


def _box_axes(yaw: float) -> tuple[np.ndarray, np.ndarray]:
    forward = np.array([math.cos(yaw), math.sin(yaw)], dtype=np.float64)
    side = np.array([-forward[1], forward[0]], dtype=np.float64)
    return forward, side


def _box_corners(footprint: MeshFootprint) -> np.ndarray:
    axes = _box_axes(footprint.yaw)
    half = footprint.box_size * 0.5
    return np.array(
        [
            footprint.center + axes[0] * sx * half[0] + axes[1] * sy * half[1]
            for sx, sy in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0))
        ],
        dtype=np.float64,
    )


def _footprint_aabb(footprint: MeshFootprint) -> tuple[np.ndarray, np.ndarray]:
    if footprint.box_size is not None:
        corners = _box_corners(footprint)
        return corners.min(axis=0), corners.max(axis=0)
    return (
        footprint.center - footprint.radius,
        footprint.center + footprint.radius,
    )


class MeshFootprintIndex:
    def __init__(
        self,
        clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
        grid_size: int = 32,
    ):
        self.clip_bounds = clip_bounds
        self.grid_size = grid_size
        self.cells: dict[tuple[int, int], list[MeshFootprint]] = {}
        self.footprints: list[MeshFootprint] = []
        self.count = 0
        if clip_bounds is None:
            self.bounds_min = None
            self.bounds_max = None
            self.cell_size = np.array([24.0, 24.0], dtype=np.float64)
        else:
            self.bounds_min = np.asarray(clip_bounds[0], dtype=np.float64)
            self.bounds_max = np.asarray(clip_bounds[1], dtype=np.float64)
            extent = self.bounds_max - self.bounds_min
            extent[extent <= 1e-9] = 1.0
            self.cell_size = extent / float(grid_size)

    def _cell_range(
        self, min_xy: np.ndarray, max_xy: np.ndarray
    ) -> tuple[range, range]:
        if self.bounds_min is None or self.bounds_max is None:
            min_cell = np.floor(min_xy / self.cell_size).astype(np.int64)
            max_cell = np.floor(max_xy / self.cell_size).astype(np.int64)
        else:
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
            min_cell = np.clip(min_cell, 0, self.grid_size - 1)
            max_cell = np.clip(max_cell, 0, self.grid_size - 1)
        return (
            range(int(min_cell[0]), int(max_cell[0]) + 1),
            range(int(min_cell[1]), int(max_cell[1]) + 1),
        )

    def insert(self, footprint: MeshFootprint) -> None:
        min_xy, max_xy = _footprint_aabb(footprint)
        xs, ys = self._cell_range(min_xy, max_xy)
        self.footprints.append(footprint)
        self.count += 1
        for ix in xs:
            for iy in ys:
                self.cells.setdefault((ix, iy), []).append(footprint)

    def query(self, footprint: MeshFootprint) -> list[MeshFootprint]:
        min_xy, max_xy = _footprint_aabb(footprint)
        xs, ys = self._cell_range(min_xy, max_xy)
        out: list[MeshFootprint] = []
        seen: set[int] = set()
        for ix in xs:
            for iy in ys:
                for placed in self.cells.get((ix, iy), ()):
                    placed_id = id(placed)
                    if placed_id in seen:
                        continue
                    seen.add(placed_id)
                    out.append(placed)
        return out

    def validate(self) -> None:
        if self.count != len(self.footprints):
            raise AssertionError("footprint index count does not match records")
        indexed: set[int] = set()
        for cell_footprints in self.cells.values():
            for footprint in cell_footprints:
                indexed.add(id(footprint))
        missing = [
            footprint.label
            for footprint in self.footprints
            if id(footprint) not in indexed
        ]
        if missing:
            raise AssertionError(f"footprints missing from cells: {missing}")


def _project_points(
    points: np.ndarray, axis: np.ndarray
) -> tuple[float, float]:
    values = points @ axis
    return float(values.min()), float(values.max())


def _oriented_boxes_overlap(a: MeshFootprint, b: MeshFootprint) -> bool:
    corners_a = _box_corners(a)
    corners_b = _box_corners(b)
    axes = (*_box_axes(a.yaw), *_box_axes(b.yaw))
    for axis in axes:
        min_a, max_a = _project_points(corners_a, axis)
        min_b, max_b = _project_points(corners_b, axis)
        if max_a <= min_b or max_b <= min_a:
            return False
    return True


def _box_circle_overlap(box: MeshFootprint, circle: MeshFootprint) -> bool:
    forward, side = _box_axes(box.yaw)
    rel = circle.center - box.center
    local = np.array([rel @ forward, rel @ side], dtype=np.float64)
    half = box.box_size * 0.5
    closest = np.clip(local, -half, half)
    delta = local - closest
    return float(delta @ delta) < circle.radius * circle.radius


def _broadphase_radius(footprint: MeshFootprint) -> float:
    if footprint.box_size is None:
        return footprint.radius
    box_radius = float(np.linalg.norm(footprint.box_size * 0.5))
    return max(footprint.radius, box_radius)


def footprints_overlap(a: MeshFootprint, b: MeshFootprint) -> bool:
    delta = a.center - b.center
    radius_sum = _broadphase_radius(a) + _broadphase_radius(b)
    if float(delta @ delta) >= radius_sum * radius_sum:
        return False
    if a.box_size is not None and b.box_size is not None:
        return _oriented_boxes_overlap(a, b)
    if a.box_size is not None:
        return _box_circle_overlap(a, b)
    if b.box_size is not None:
        return _box_circle_overlap(b, a)
    return True


@dataclass
class PlacementContext:
    region: "RegionMap"
    cfg: PlacementConfig
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None
    footprint_index: MeshFootprintIndex = field(init=False)

    def __post_init__(self) -> None:
        self.footprint_index = self.region.footprint_index

    def exclude_all(self, points: np.ndarray) -> np.ndarray:
        return self.region.exclude_all(points)


def _nearby_footprints(
    ctx: PlacementContext, footprint: MeshFootprint
) -> list[MeshFootprint]:
    if ctx.footprint_index.count == 0:
        return []
    return ctx.footprint_index.query(footprint)


def _inside_clip_polygon(
    polygon: np.ndarray,
    footprint: MeshFootprint,
) -> bool:
    if polygon.shape[0] < 3:
        return True
    if footprint.box_size is not None:
        corners = _box_corners(footprint)
        return bool(_points_in_polygon(corners, polygon).all())
    center = footprint.center.reshape(1, 2)
    if not bool(_points_in_polygon(center, polygon)[0]):
        return False
    starts = polygon[:-1] if np.allclose(polygon[0], polygon[-1]) else polygon
    ends = np.roll(starts, -1, axis=0)
    distance = float(_segment_distances(center, starts, ends)[0])
    return distance >= footprint.radius


def _generic_clip_polygon(ctx: PlacementContext) -> np.ndarray | None:
    return ctx.region.generic_region.ring


def can_place_mesh(
    ctx: PlacementContext,
    mesh: PlacedMesh,
    footprint: MeshFootprint | None = None,
) -> bool:
    candidate = footprint or mesh_footprint(mesh, cfg=ctx.cfg)
    if ctx.clip_bounds is not None:
        min_xy, max_xy = ctx.clip_bounds
        if candidate.box_size is None:
            if np.any(candidate.center - candidate.radius < min_xy) or np.any(
                candidate.center + candidate.radius > max_xy
            ):
                return False
        else:
            corners = _box_corners(candidate)
            if np.any(corners < min_xy) or np.any(corners > max_xy):
                return False
    clip_polygon = _generic_clip_polygon(ctx)
    if clip_polygon is not None and not _inside_clip_polygon(
        clip_polygon, candidate
    ):
        return False
    return not any(
        footprints_overlap(candidate, placed)
        for placed in _nearby_footprints(ctx, candidate)
    )


def register_mesh(
    ctx: PlacementContext,
    mesh: PlacedMesh,
    footprint: MeshFootprint | None = None,
) -> None:
    candidate = footprint or mesh_footprint(mesh, cfg=ctx.cfg)
    ctx.footprint_index.insert(candidate)


def try_place_mesh(
    ctx: PlacementContext,
    meshes: list[PlacedMesh],
    mesh: PlacedMesh,
    footprint: MeshFootprint | None = None,
) -> bool:
    candidate = footprint or mesh_footprint(mesh, cfg=ctx.cfg)
    if not can_place_mesh(ctx, mesh, candidate):
        return False
    register_mesh(ctx, mesh, candidate)
    meshes.append(mesh)
    return True
