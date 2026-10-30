from __future__ import annotations

import numpy as np

from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature
from engine.location.placement.config import PlacementConfig
from engine.location.placement.geometry import _points_in_polygon
from engine.location.placement.models import (
    LAYER_KIND_GRASS,
    LAYER_KIND_PAVEMENT,
    LAYER_KIND_WATER,
    LayerWeightGrid,
    PlacedMesh,
    SemanticKind,
    SemanticRegion,
    TileData,
)
from engine.location.placement.raster import (
    _rasterize_direct_region_layers,
)
from engine.location.placement.region_map import RegionMap
from engine.location.placement.surface_fields import SurfaceFields
from engine.location.placement.tiles import PlanetTile, Tile


def _context_base_weights(kinds: set[str]) -> np.ndarray:
    """The ground under cells around which the region kinds are `kinds`."""
    if SemanticKind.RESIDENTIAL in kinds:
        return np.array([45.0, 25.0, 185.0, 0.0, 0.0], dtype=np.float32)
    if kinds & {SemanticKind.PARK, SemanticKind.GARDEN, SemanticKind.FOREST}:
        return np.array([35.0, 0.0, 220.0, 0.0, 0.0], dtype=np.float32)
    if kinds & {
        SemanticKind.COMMERCIAL,
        SemanticKind.RETAIL,
        SemanticKind.INDUSTRIAL,
    }:
        return np.array([60.0, 70.0, 125.0, 0.0, 0.0], dtype=np.float32)
    return np.array([75.0, 0.0, 180.0, 0.0, 0.0], dtype=np.float32)


def _semantic_region_weights(kind: str) -> np.ndarray | None:
    if kind == SemanticKind.WATER:
        return np.array([0.0, 0.0, 0.0, 0.0, 255.0], dtype=np.float32)
    if kind == SemanticKind.BUILDING:
        return np.array([95.0, 120.0, 40.0, 0.0, 0.0], dtype=np.float32)
    if kind == SemanticKind.RESIDENTIAL:
        return np.array([45.0, 35.0, 175.0, 0.0, 0.0], dtype=np.float32)
    if kind in {
        SemanticKind.PARK,
        SemanticKind.GARDEN,
        SemanticKind.FOREST,
        SemanticKind.ORCHARD,
        SemanticKind.MEADOW,
        SemanticKind.GRASS,
        SemanticKind.SCRUB,
        SemanticKind.WETLAND,
        "wood",
        "park",
        "garden",
        "grass",
        "scrub",
        "orchard",
    }:
        return np.array([35.0, 0.0, 220.0, 0.0, 0.0], dtype=np.float32)
    if kind in {
        SemanticKind.COMMERCIAL,
        SemanticKind.RETAIL,
        SemanticKind.INDUSTRIAL,
    }:
        return np.array([70.0, 85.0, 100.0, 0.0, 0.0], dtype=np.float32)
    return None


def _blend_weights(
    weights: np.ndarray, mask: np.ndarray, target: np.ndarray, strength: float
) -> None:
    if not np.any(mask):
        return
    weights[:, mask] = (
        weights[:, mask] * (1.0 - strength) + target[:, None] * strength
    )


def _normalize_layer_weights(weights: np.ndarray) -> np.ndarray:
    weights = np.maximum(weights, 0.0)
    sums = weights.sum(axis=0, keepdims=True)
    sums[sums <= 1e-6] = 1.0
    normalized = weights * (255.0 / sums)
    rounded = np.rint(normalized).astype(np.int16)
    delta = 255 - rounded.sum(axis=0)
    max_rows = np.argmax(rounded, axis=0)
    rounded[max_rows, np.arange(rounded.shape[1])] += delta
    return np.asfortranarray(np.clip(rounded, 0, 255).astype(np.uint8))


def _apply_hard_layer_masks(weights: np.ndarray, direct: np.ndarray) -> None:
    for kind in (LAYER_KIND_WATER, LAYER_KIND_PAVEMENT):
        mask = direct == kind
        if np.any(mask):
            weights[:, mask] = 0.0
            weights[kind, mask] = 255.0


def _dual_grid_resolution(cell_count: int) -> int | None:
    resolution = int(round(float(np.sqrt(cell_count))))
    if resolution * resolution != cell_count:
        return None
    return resolution


def _neighbor_mask(mask_2d: np.ndarray) -> np.ndarray:
    out = np.zeros_like(mask_2d, dtype=bool)
    out[:-1, :] |= mask_2d[1:, :]
    out[1:, :] |= mask_2d[:-1, :]
    out[:, :-1] |= mask_2d[:, 1:]
    out[:, 1:] |= mask_2d[:, :-1]
    return out


def _apply_dual_grid_layer_blends(
    weights: np.ndarray,
    direct: np.ndarray,
    cfg: PlacementConfig,
) -> None:
    resolution = _dual_grid_resolution(direct.shape[0])
    if resolution is None:
        return
    strength = float(np.clip(cfg.dual_grid_layer_blend_strength, 0.0, 1.0))
    if strength <= 0.0:
        return
    direct_2d = direct.reshape(resolution, resolution)
    for kind in (LAYER_KIND_WATER, LAYER_KIND_PAVEMENT, LAYER_KIND_GRASS):
        source = direct_2d == kind
        if not np.any(source):
            continue
        edge = _neighbor_mask(source) & ~source
        if not np.any(edge):
            continue
        target = np.zeros(weights.shape[0], dtype=np.float32)
        target[kind] = 255.0
        _blend_weights(weights, edge.ravel(), target, strength)


_LAWN = np.array([20.0, 0.0, 235.0, 0.0, 0.0], dtype=np.float32)


def _lot_of(mesh: PlacedMesh) -> np.ndarray | None:
    """A house's lot corners (min, max) in its ring frame, if it has one."""
    lot = getattr(mesh.payload, "lot", None)
    if not lot:
        return None
    return np.asarray(lot, dtype=np.float64).reshape(2, 2)


def _apply_mesh_layer_influence(
    weights: np.ndarray,
    cell_en: np.ndarray,
    meshes: list[PlacedMesh],
    cfg: PlacementConfig,
) -> None:
    if cell_en.shape[0] == 0:
        return
    min_xy = cell_en.min(axis=0)
    max_xy = cell_en.max(axis=0)
    for mesh in meshes:
        asset = cfg.theme_library.assets.get(mesh.label)
        footprint = "building" if mesh.label == "building" else None
        if asset is not None:
            footprint = asset.footprint
        lot = _lot_of(mesh)
        if lot is not None:
            # A garden is lawn up to its fence rather than trodden ground.
            radius = float(np.linalg.norm(np.abs(lot).max(axis=0)))
            if (
                mesh.center[0] + radius < min_xy[0]
                or mesh.center[0] - radius > max_xy[0]
                or mesh.center[1] + radius < min_xy[1]
                or mesh.center[1] - radius > max_xy[1]
            ):
                continue
            c, s = np.cos(mesh.yaw), np.sin(mesh.yaw)
            delta = cell_en - mesh.center.reshape(1, 2)
            x = delta[:, 0] * c + delta[:, 1] * s
            y = -delta[:, 0] * s + delta[:, 1] * c
            mask = (
                (x >= lot[0, 0])
                & (x <= lot[1, 0])
                & (y >= lot[0, 1])
                & (y <= lot[1, 1])
            )
            _blend_weights(weights, mask, _LAWN, 0.6)
            continue
        if footprint in {"building", "prop"}:
            target = np.array([120.0, 95.0, 40.0, 0.0, 0.0], dtype=np.float32)
            radius = 9.0 * max(mesh.size_scale, 0.5)
            strength = 0.55
        elif footprint == "tree":
            target = np.array([70.0, 0.0, 185.0, 0.0, 0.0], dtype=np.float32)
            radius = 7.0 * max(mesh.size_scale, 0.5)
            strength = 0.35
        elif footprint in {"rock", "ruin"}:
            target = np.array([125.0, 30.0, 100.0, 0.0, 0.0], dtype=np.float32)
            radius = 6.0 * max(mesh.size_scale, 0.5)
            strength = 0.35
        else:
            continue
        if (
            mesh.center[0] + radius < min_xy[0]
            or mesh.center[0] - radius > max_xy[0]
            or mesh.center[1] + radius < min_xy[1]
            or mesh.center[1] - radius > max_xy[1]
        ):
            continue
        delta = cell_en - mesh.center.reshape(1, 2)
        dist2 = np.einsum("ij,ij->i", delta, delta)
        mask = dist2 <= radius * radius
        _blend_weights(weights, mask, target, strength)


def _mesh_layer_influence_radius(
    mesh: PlacedMesh,
    cfg: PlacementConfig,
) -> float | None:
    asset = cfg.theme_library.assets.get(mesh.label)
    footprint = "building" if mesh.label == "building" else None
    if asset is not None:
        footprint = asset.footprint
    lot = _lot_of(mesh)
    if lot is not None:
        return float(np.linalg.norm(np.abs(lot).max(axis=0)))
    if footprint in {"building", "prop"}:
        return 9.0 * max(mesh.size_scale, 0.5)
    if footprint == "tree":
        return 7.0 * max(mesh.size_scale, 0.5)
    if footprint in {"rock", "ruin"}:
        return 6.0 * max(mesh.size_scale, 0.5)
    return None


class MeshInfluences:
    """The meshes that blend the ground under them, windowed (pcg.window) by
    the box their influence reaches."""

    def __init__(self, meshes: list[PlacedMesh], cfg: PlacementConfig):
        self._bounds: list[tuple[PlacedMesh, np.ndarray, np.ndarray]] = []
        for mesh in meshes:
            radius = _mesh_layer_influence_radius(mesh, cfg)
            if radius is not None:
                center = mesh.center
                self._bounds.append((mesh, center - radius, center + radius))

    def window(self, lo: np.ndarray, hi: np.ndarray) -> list[PlacedMesh]:
        return [
            mesh
            for mesh, mesh_lo, mesh_hi in self._bounds
            if not (
                mesh_hi[0] < lo[0]
                or mesh_lo[0] > hi[0]
                or mesh_hi[1] < lo[1]
                or mesh_lo[1] > hi[1]
            )
        ]


def _upsample_layer_weights(
    weights: np.ndarray, sample_resolution: int, resolution: int
) -> np.ndarray:
    if sample_resolution == resolution:
        return weights
    factor = resolution // sample_resolution
    if factor <= 1 or sample_resolution * factor != resolution:
        raise ValueError("sample resolution must evenly divide resolution")
    upsampled = np.repeat(
        np.repeat(
            weights.reshape(
                weights.shape[0], sample_resolution, sample_resolution
            ),
            factor,
            axis=1,
        ),
        factor,
        axis=2,
    )
    return np.asfortranarray(
        upsampled.reshape(weights.shape[0], resolution * resolution)
    )


def _build_layer_weight_tile(
    region: RegionMap,
    meshes: list[PlacedMesh],
    cell_en: np.ndarray,
    hard_masks: bool = True,
    context: set[str] | None = None,
) -> np.ndarray:
    """`context` are the kinds the base ground is chosen from; all of the
    region's when None."""
    if context is None:
        context = {semantic.kind for semantic in region.semantic_regions}
    weights = np.repeat(
        _context_base_weights(context)[:, None], cell_en.shape[0], axis=1
    )
    grid = LayerWeightGrid(region, cell_en, weights)
    for semantic in region.semantic_regions:
        rule = region.cfg.rules.region.get(semantic.kind)
        if rule is not None:
            rule.apply_layer_weights(grid, semantic)
        elif semantic.ring is not None:
            target = _semantic_region_weights(semantic.kind)
            if target is not None:
                mask = _points_in_polygon(cell_en, semantic.ring)
                _blend_weights(weights, mask, target, 0.85)

    direct = _rasterize_direct_region_layers(region, cell_en)
    if hard_masks:
        _apply_hard_layer_masks(weights, direct)

    boundary_rules = region.cfg.rules.boundary
    by_kind: dict[str, list[SemanticRegion]] = {}
    for semantic in region.semantic_regions:
        if semantic.kind in boundary_rules:
            by_kind.setdefault(semantic.kind, []).append(semantic)
    for kind, regions in by_kind.items():
        boundary_rules[kind].apply_layer_weights(grid, regions)

    for rule in region.cfg.rules.transition.values():
        rule.apply_layer_weights(grid)

    _apply_mesh_layer_influence(weights, cell_en, meshes, region.cfg)
    if region.cfg.experimental_dual_grid_layer_weights:
        _apply_dual_grid_layer_blends(weights, direct, region.cfg)
    if hard_masks:
        _apply_hard_layer_masks(weights, direct)
    return _normalize_layer_weights(weights)


def build_tile_data(
    features: list[GISFeature],
    frame: LocalFrame,
    cfg: PlacementConfig,
    meshes: list[PlacedMesh],
    *,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    lod_num: int,
    resolution_power: int,
    cube_face_basis: np.ndarray,
    fields: SurfaceFields | None = None,
    roads=None,
) -> list[TileData]:
    """The leaves of a partition's tile. `fields` are the ones the scatter
    built, whose roads the road meshes grew from; without them the roads are
    painted from their centre lines' buffers. With `roads` (roads.py's
    LeafRoads), each leaf builds its own road areas, paints from them and
    carries its road sites.
    """
    tile = PlanetTile(
        fid, lod, u_idx, v_idx, lod_num, resolution_power, cube_face_basis
    )
    region = RegionMap(features, frame, tile.generic_region(frame), cfg)
    return bake_leaves(region, meshes, tile, fields, roads)


def bake_leaves(
    region: RegionMap,
    meshes: list[PlacedMesh],
    tile: Tile,
    fields: SurfaceFields | None = None,
    roads=None,
) -> list[TileData]:
    """`build_tile_data` from the partition's `region`, whose generic region
    is the tile's: leaves.py's `LeafTiles`."""
    from engine.location.placement.leaves import LeafTiles

    return LeafTiles()(region, meshes, tile, fields, roads)


semantic_region_weights = _semantic_region_weights
