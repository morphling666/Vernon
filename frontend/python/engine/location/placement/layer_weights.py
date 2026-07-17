from __future__ import annotations

import numpy as np

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement.config import PlacementConfig
from engine.location.placement.geometry import _points_in_polygon
from engine.location.placement.models import (
    GENERIC_REGION,
    LAYER_KIND_DIRT,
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
from engine.location.placement.registries import (
    get_boundary_rules,
    get_region_rules,
    get_transition_rules,
)

_SOFT_SAMPLE_POWER = 5
_HARD_MASK_SAMPLE_POWER = 6
_LOCAL_REGION_MARGIN_M = 24.0
_BOUNDARY_LAYER_INFLUENCE_M = 9.0


def _context_base_weights(region: RegionMap) -> np.ndarray:
    kinds = {semantic.kind for semantic in region.semantic_regions}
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


def _apply_noise_variation(weights: np.ndarray, cell_en: np.ndarray) -> None:
    noise = (
        np.sin(cell_en[:, 0] * 0.073 + cell_en[:, 1] * 0.037) * 0.5
        + np.sin(cell_en[:, 0] * 0.019 - cell_en[:, 1] * 0.061) * 0.5
    )
    soil = np.clip(noise * 18.0, -12.0, 18.0)
    weights[LAYER_KIND_DIRT] += soil
    weights[LAYER_KIND_GRASS] -= soil * 0.7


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
    if footprint in {"building", "prop"}:
        return 9.0 * max(mesh.size_scale, 0.5)
    if footprint == "tree":
        return 7.0 * max(mesh.size_scale, 0.5)
    if footprint in {"rock", "ruin"}:
        return 6.0 * max(mesh.size_scale, 0.5)
    return None


def _mesh_layer_influence_bounds(
    meshes: list[PlacedMesh],
    cfg: PlacementConfig,
) -> list[tuple[PlacedMesh, np.ndarray, np.ndarray]]:
    bounds: list[tuple[PlacedMesh, np.ndarray, np.ndarray]] = []
    for mesh in meshes:
        radius = _mesh_layer_influence_radius(mesh, cfg)
        if radius is None:
            continue
        center = mesh.center
        bounds.append((mesh, center - radius, center + radius))
    return bounds


def _meshes_overlapping_cells(
    mesh_bounds: list[tuple[PlacedMesh, np.ndarray, np.ndarray]],
    cell_en: np.ndarray,
) -> list[PlacedMesh]:
    if not mesh_bounds or cell_en.shape[0] == 0:
        return []
    min_xy = cell_en.min(axis=0)
    max_xy = cell_en.max(axis=0)
    return [
        mesh
        for mesh, mesh_min, mesh_max in mesh_bounds
        if not (
            mesh_max[0] < min_xy[0]
            or mesh_min[0] > max_xy[0]
            or mesh_max[1] < min_xy[1]
            or mesh_min[1] > max_xy[1]
        )
    ]


def _leaf_tile_cell_centers(
    anchor: GlobalPosition,
    radius: float,
    fid: int,
    leaf_u: int,
    leaf_v: int,
    lod_num: int,
    resolution_power: int,
    cube_face_basis: np.ndarray,
    sample_resolution_power: int | None = None,
) -> np.ndarray:
    resolution = 1 << resolution_power
    sample_resolution = 1 << (
        resolution_power
        if sample_resolution_power is None
        else sample_resolution_power
    )
    sample_step = resolution / sample_resolution
    cells = (np.arange(sample_resolution, dtype=np.float64) + 0.5) * sample_step
    global_u = leaf_u * resolution + cells
    global_v = leaf_v * resolution + cells
    uu, vv = np.meshgrid(global_u, global_v, indexing="xy")
    max_lod = lod_num - 1 + resolution_power
    # C++ layer columns are `iv * resolution + iu`, so keep u as the fastest
    # varying coordinate when flattening.
    return _cube_face_grid_to_local(
        anchor,
        radius,
        fid,
        max_lod,
        uu.ravel(),
        vv.ravel(),
        cube_face_basis,
    )


def _cube_face_grid_to_local(
    anchor: GlobalPosition,
    radius: float,
    fid: int,
    lod: int,
    grid_u: np.ndarray,
    grid_v: np.ndarray,
    cube_face_basis: np.ndarray,
) -> np.ndarray:
    denom = float(1 << lod)
    a = (grid_u / denom) * 2.0 - 1.0
    b = (grid_v / denom) * 2.0 - 1.0
    basis = cube_face_basis[fid]
    dirs = (
        a[:, None] * basis[0][None, :]
        + b[:, None] * basis[1][None, :]
        + basis[2][None, :]
    )
    dirs = dirs / np.linalg.norm(dirs, axis=1)[:, None]
    anchor_ecef = anchor.gps_to_unit() * (radius + anchor.altitude)
    local = (dirs * radius - anchor_ecef) @ anchor.get_enu_basis()
    return local[:, :2].astype(np.float64)


def tile_local_bounds(
    anchor: GlobalPosition,
    radius: float,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    cube_face_basis: np.ndarray,
) -> tuple[np.ndarray, np.ndarray]:
    local_xy = tile_local_polygon(
        anchor,
        radius,
        fid,
        lod,
        u_idx,
        v_idx,
        cube_face_basis,
    )
    return local_xy[:-1].min(axis=0), local_xy[:-1].max(axis=0)


def tile_local_polygon(
    anchor: GlobalPosition,
    radius: float,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    cube_face_basis: np.ndarray,
) -> np.ndarray:
    corners = np.array(
        [
            [u_idx, v_idx],
            [u_idx + 1, v_idx],
            [u_idx + 1, v_idx + 1],
            [u_idx, v_idx + 1],
            [u_idx, v_idx],
        ],
        dtype=np.float64,
    )
    return _cube_face_grid_to_local(
        anchor,
        radius,
        fid,
        lod,
        corners[:, 0],
        corners[:, 1],
        cube_face_basis,
    )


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


def _bbox_overlaps(
    geom_min: np.ndarray,
    geom_max: np.ndarray,
    cell_min: np.ndarray,
    cell_max: np.ndarray,
    margin: float,
) -> bool:
    return not (
        geom_max[0] < cell_min[0] - margin
        or geom_min[0] > cell_max[0] + margin
        or geom_max[1] < cell_min[1] - margin
        or geom_min[1] > cell_max[1] + margin
    )


def _ring_overlaps_cells(
    ring: np.ndarray,
    cell_min: np.ndarray,
    cell_max: np.ndarray,
    margin: float,
) -> bool:
    if ring.shape[0] == 0:
        return False
    return _bbox_overlaps(
        ring.min(axis=0), ring.max(axis=0), cell_min, cell_max, margin
    )


def _local_region_for_cells(
    region: RegionMap, cell_en: np.ndarray, margin: float
) -> RegionMap:
    if cell_en.shape[0] == 0:
        return region
    cell_min = cell_en.min(axis=0)
    cell_max = cell_en.max(axis=0)
    local = RegionMap.__new__(RegionMap)
    local._anchor = region._anchor
    local.cfg = region.cfg
    local.generic_region = region.generic_region
    local.semantic_regions = []
    for semantic in region.semantic_regions:
        if semantic.ring is not None:
            if _ring_overlaps_cells(semantic.ring, cell_min, cell_max, margin):
                local.semantic_regions.append(semantic)
            continue
        if semantic.line is not None:
            if _ring_overlaps_cells(semantic.line, cell_min, cell_max, margin):
                local.semantic_regions.append(semantic)
            continue
        local.semantic_regions.append(semantic)
    local._rebuild_spatial_index()
    return local


def _build_layer_weight_tile(
    region: RegionMap,
    meshes: list[PlacedMesh],
    cell_en: np.ndarray,
) -> np.ndarray:
    weights = np.repeat(
        _context_base_weights(region)[:, None], cell_en.shape[0], axis=1
    )
    _apply_noise_variation(weights, cell_en)
    grid = LayerWeightGrid(region, cell_en, weights)
    for semantic in region.semantic_regions:
        rule = get_region_rules().get(semantic.kind)
        if rule is not None and hasattr(rule, "apply_layer_weights"):
            rule.apply_layer_weights(grid, semantic)
        elif semantic.ring is not None:
            target = _semantic_region_weights(semantic.kind)
            if target is not None:
                mask = _points_in_polygon(cell_en, semantic.ring)
                _blend_weights(weights, mask, target, 0.85)

    direct = _rasterize_direct_region_layers(region, cell_en)
    _apply_hard_layer_masks(weights, direct)

    for semantic in region.semantic_regions:
        rule = get_boundary_rules().get(semantic.kind)
        if rule is not None and hasattr(rule, "apply_layer_weights"):
            rule.apply_layer_weights(grid, semantic)

    for rule in get_transition_rules().values():
        if hasattr(rule, "apply_layer_weights"):
            rule.apply_layer_weights(grid)

    _apply_mesh_layer_influence(weights, cell_en, meshes, region.cfg)
    if region.cfg.experimental_dual_grid_layer_weights:
        _apply_dual_grid_layer_blends(weights, direct, region.cfg)
    _apply_hard_layer_masks(weights, direct)
    return _normalize_layer_weights(weights)


def _restore_hard_layer_masks(
    weights: np.ndarray,
    region: RegionMap,
    hard_cell_en: np.ndarray,
    hard_resolution: int,
    resolution: int,
) -> np.ndarray:
    direct = _rasterize_direct_region_layers(region, hard_cell_en)
    if hard_resolution != resolution:
        factor = resolution // hard_resolution
        if factor <= 1 or hard_resolution * factor != resolution:
            raise ValueError(
                "hard-mask resolution must evenly divide resolution"
            )
        direct = np.repeat(
            np.repeat(
                direct.reshape(hard_resolution, hard_resolution),
                factor,
                axis=0,
            ),
            factor,
            axis=1,
        ).reshape(resolution * resolution)
    _apply_hard_layer_masks(weights, direct)
    return weights


def build_tile_data(
    features: list[GISFeature],
    anchor: GlobalPosition,
    cfg: PlacementConfig,
    meshes: list[PlacedMesh],
    *,
    fid: int,
    lod: int,
    u_idx: int,
    v_idx: int,
    lod_num: int,
    resolution_power: int,
    radius: float,
    cube_face_basis: np.ndarray,
) -> list[TileData]:
    generic_region = SemanticRegion(
        GENERIC_REGION,
        GISFeature(
            GENERIC_REGION,
            "synthetic",
            0,
            {},
            "polygon",
            [],
        ),
        ring=tile_local_polygon(
            anchor,
            radius,
            fid,
            lod,
            u_idx,
            v_idx,
            cube_face_basis,
        ),
    )
    region = RegionMap(features, anchor, generic_region, cfg)
    leaf_lod = lod_num - 1
    if lod > leaf_lod:
        return []
    resolution = 1 << resolution_power
    sample_resolution_power = min(resolution_power, _SOFT_SAMPLE_POWER)
    sample_resolution = 1 << sample_resolution_power
    hard_resolution_power = min(resolution_power, _HARD_MASK_SAMPLE_POWER)
    hard_resolution = 1 << hard_resolution_power
    local_region_margin = max(
        _LOCAL_REGION_MARGIN_M,
        region.cfg.transition_radius + _BOUNDARY_LAYER_INFLUENCE_M,
    )
    mesh_bounds = _mesh_layer_influence_bounds(meshes, cfg)
    span = 1 << (leaf_lod - lod)
    tiles: list[TileData] = []
    for leaf_u in range(u_idx * span, (u_idx + 1) * span):
        for leaf_v in range(v_idx * span, (v_idx + 1) * span):
            cell_en = _leaf_tile_cell_centers(
                anchor,
                radius,
                fid,
                leaf_u,
                leaf_v,
                lod_num,
                resolution_power,
                cube_face_basis,
                sample_resolution_power,
            )
            local_region = _local_region_for_cells(
                region,
                cell_en,
                local_region_margin,
            )
            local_meshes = _meshes_overlapping_cells(mesh_bounds, cell_en)
            weights = _build_layer_weight_tile(
                local_region, local_meshes, cell_en
            )
            weights = _upsample_layer_weights(
                weights, sample_resolution, resolution
            )
            if sample_resolution != resolution:
                hard_cell_en = _leaf_tile_cell_centers(
                    anchor,
                    radius,
                    fid,
                    leaf_u,
                    leaf_v,
                    lod_num,
                    resolution_power,
                    cube_face_basis,
                    hard_resolution_power,
                )
                full_region = _local_region_for_cells(
                    region,
                    hard_cell_en,
                    local_region_margin,
                )
                weights = _restore_hard_layer_masks(
                    weights,
                    full_region,
                    hard_cell_en,
                    hard_resolution,
                    resolution,
                )
            tiles.append(
                TileData(
                    fid=fid,
                    lod=leaf_lod,
                    u_idx=leaf_u,
                    v_idx=leaf_v,
                    weights=weights,
                )
            )
    return tiles


semantic_region_weights = _semantic_region_weights
