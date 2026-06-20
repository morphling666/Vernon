from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import numpy as np

from engine.location.placement.config import PlacementConfig
from engine.location.placement.models import (
    AssetLabel,
    MeshFootprint,
    MeshFootprintSpec,
    PlacedMesh,
)

if TYPE_CHECKING:
    from engine.location.placement.region_map import RegionMap

_DEFAULT_FOOTPRINT_SPEC = MeshFootprintSpec(0.75)
_MESH_FOOTPRINT_SPECS: dict[str, MeshFootprintSpec] = {
    AssetLabel.BUILDING.value: MeshFootprintSpec(6.0, (12.0, 12.0)),
    AssetLabel.TREE.value: MeshFootprintSpec(2.4),
    AssetLabel.PLANT.value: MeshFootprintSpec(0.9),
    AssetLabel.TREE_LARGE_ROUND_A.value: MeshFootprintSpec(3.2),
    AssetLabel.TREE_LARGE_PINE_B.value: MeshFootprintSpec(2.8),
    AssetLabel.TREE_SMALL_SAPLING_C.value: MeshFootprintSpec(1.2),
    AssetLabel.ROCK_SMALL_A.value: MeshFootprintSpec(0.7),
    AssetLabel.ROCK_MEDIUM_B.value: MeshFootprintSpec(1.1),
    AssetLabel.ROCK_STACK_C.value: MeshFootprintSpec(1.5),
    AssetLabel.FLOWER_RED_SINGLE.value: MeshFootprintSpec(0.3),
    AssetLabel.FLOWER_YELLOW_SINGLE.value: MeshFootprintSpec(0.3),
    AssetLabel.FLOWER_BLUE_SINGLE.value: MeshFootprintSpec(0.3),
    AssetLabel.GRASS_PATCH_A.value: MeshFootprintSpec(0.8),
    AssetLabel.GRASS_PATCH_B.value: MeshFootprintSpec(0.8),
    AssetLabel.WOODEN_BENCH.value: MeshFootprintSpec(1.4, (2.4, 0.9)),
    AssetLabel.LAMP_ROUND_TOP.value: MeshFootprintSpec(0.8),
    AssetLabel.WOODEN_DIRECTION_SIGN.value: MeshFootprintSpec(0.8),
    AssetLabel.LOW_FENCE_SEGMENT.value: MeshFootprintSpec(1.7, (3.0, 0.45)),
    AssetLabel.HEDGE_SEGMENT.value: MeshFootprintSpec(1.8, (3.2, 0.8)),
    AssetLabel.REEDS_CLUSTER.value: MeshFootprintSpec(0.9),
    AssetLabel.CREATURE_NEST.value: MeshFootprintSpec(0.8),
    AssetLabel.SIMPLE_COTTAGE.value: MeshFootprintSpec(3.8, (6.5, 5.0)),
    AssetLabel.FRIENDLY_RUIN_ARCH.value: MeshFootprintSpec(2.2, (3.6, 1.2)),
    AssetLabel.GLOW_CRYSTAL_CLUSTER.value: MeshFootprintSpec(1.2),
    AssetLabel.SMALL_PORTAL_STONE.value: MeshFootprintSpec(1.8),
}


def mesh_footprint(
    mesh: PlacedMesh,
    *,
    radius: float | None = None,
    box_size: tuple[float, float] | None = None,
) -> MeshFootprint:
    spec = _MESH_FOOTPRINT_SPECS.get(mesh.label, _DEFAULT_FOOTPRINT_SPEC)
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


def footprints_overlap(a: MeshFootprint, b: MeshFootprint) -> bool:
    delta = a.center - b.center
    radius_sum = a.radius + b.radius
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
    placed_per_species: dict[str, int]
    footprints: list[MeshFootprint] = field(default_factory=list)
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None
    footprint_grid: dict[tuple[int, int], list[MeshFootprint]] = field(
        default_factory=dict
    )


_FOOTPRINT_GRID_CELL = 24.0


def _footprint_grid_keys(footprint: MeshFootprint) -> list[tuple[int, int]]:
    min_xy = footprint.center - footprint.radius
    max_xy = footprint.center + footprint.radius
    min_cell = np.floor(min_xy / _FOOTPRINT_GRID_CELL).astype(np.int64)
    max_cell = np.floor(max_xy / _FOOTPRINT_GRID_CELL).astype(np.int64)
    return [
        (int(ix), int(iy))
        for ix in range(int(min_cell[0]), int(max_cell[0]) + 1)
        for iy in range(int(min_cell[1]), int(max_cell[1]) + 1)
    ]


def _nearby_footprints(
    ctx: PlacementContext, footprint: MeshFootprint
) -> list[MeshFootprint]:
    if not ctx.footprint_grid:
        return ctx.footprints
    nearby: list[MeshFootprint] = []
    seen: set[int] = set()
    for key in _footprint_grid_keys(footprint):
        for placed in ctx.footprint_grid.get(key, ()):
            placed_id = id(placed)
            if placed_id in seen:
                continue
            seen.add(placed_id)
            nearby.append(placed)
    return nearby


def can_place_mesh(
    ctx: PlacementContext,
    mesh: PlacedMesh,
    footprint: MeshFootprint | None = None,
) -> bool:
    candidate = footprint or mesh_footprint(mesh)
    if ctx.clip_bounds is not None:
        min_xy, max_xy = ctx.clip_bounds
        if np.any(mesh.center < min_xy) or np.any(mesh.center > max_xy):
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
    candidate = footprint or mesh_footprint(mesh)
    ctx.footprints.append(candidate)
    for key in _footprint_grid_keys(candidate):
        ctx.footprint_grid.setdefault(key, []).append(candidate)


def try_place_mesh(
    ctx: PlacementContext,
    meshes: list[PlacedMesh],
    mesh: PlacedMesh,
    footprint: MeshFootprint | None = None,
) -> bool:
    candidate = footprint or mesh_footprint(mesh)
    if not can_place_mesh(ctx, mesh, candidate):
        return False
    register_mesh(ctx, mesh, candidate)
    meshes.append(mesh)
    return True


def filter_place_meshes(
    ctx: PlacementContext, candidates: list[PlacedMesh]
) -> list[PlacedMesh]:
    meshes: list[PlacedMesh] = []
    for mesh in candidates:
        try_place_mesh(ctx, meshes, mesh)
    return meshes
