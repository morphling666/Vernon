from __future__ import annotations

import math
from dataclasses import dataclass, field
from functools import lru_cache
from typing import TYPE_CHECKING

import numpy as np

from engine.location.placement.config import PlacementConfig
from engine.location.placement.models import (
    MeshFootprint,
    MeshFootprintSpec,
    PlacedMesh,
)
from engine.placement_index import FootprintIndex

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


def _native(footprint: MeshFootprint) -> tuple:
    box = footprint.box_size
    return (
        float(footprint.center[0]),
        float(footprint.center[1]),
        float(footprint.radius),
        float(footprint.yaw),
        None if box is None else (float(box[0]), float(box[1])),
    )


class MeshFootprintIndex:
    """The footprints placed so far; footprint_index.h finds which ones a
    candidate overlaps (`footprints_overlap`)."""

    def __init__(
        self,
        clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
        grid_size: int = 32,
    ):
        self.clip_bounds = clip_bounds
        self.grid_size = grid_size
        self.footprints: list[MeshFootprint] = []
        lo, hi = (None, None) if clip_bounds is None else clip_bounds
        self._index = FootprintIndex.build(
            None if lo is None else (float(lo[0]), float(lo[1])),
            None if hi is None else (float(hi[0]), float(hi[1])),
            grid_size,
        )

    @property
    def count(self) -> int:
        return len(self.footprints)

    def insert(self, footprint: MeshFootprint) -> None:
        self._index.insert(*_native(footprint))
        self.footprints.append(footprint)

    def overlapping(self, footprint: MeshFootprint) -> list[MeshFootprint]:
        """The placed footprints `footprint` overlaps, in placement order."""
        return [
            self.footprints[i]
            for i in self._index.overlapping(*_native(footprint))
        ]

    def overlaps(self, footprint: MeshFootprint) -> bool:
        return self._index.overlaps(*_native(footprint))

    def validate(self) -> None:
        if len(self._index) != len(self.footprints):
            raise AssertionError("footprint index count does not match records")
        self._index.validate()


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


def _inside_clip_polygon(
    ctx: PlacementContext, footprint: MeshFootprint
) -> bool:
    """Whether the footprint lies inside the partition's ring, the generic
    region's, a disc clear of its edges."""
    generic = ctx.region.generic_region
    if generic.ring is None or generic.ring.shape[0] < 3:
        return True
    if footprint.box_size is not None:
        return bool(ctx.region.inside(_box_corners(footprint), generic).all())
    center = footprint.center
    return bool(ctx.region.inside(center, generic)[0]) and (
        float(ctx.region.edge_distance(center, generic)[0]) >= footprint.radius
    )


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
    if not _inside_clip_polygon(ctx, candidate):
        return False
    return not ctx.footprint_index.overlaps(candidate)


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
