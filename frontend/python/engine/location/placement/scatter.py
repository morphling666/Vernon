from __future__ import annotations

import numpy as np

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement.config import PlacementConfig
from engine.location.placement.footprint import PlacementContext
from engine.location.placement.geometry import _ring_area_centroid
from engine.location.placement.models import (
    GENERIC_REGION,
    PlacedMesh,
    PlacementResult,
    SemanticKind,
    SemanticRegion,
)
from engine.location.placement.region_map import RegionMap
from engine.location.placement.registries import (
    get_boundary_rules,
    get_region_rules,
)


def _seed_from_id(osm_id: int, salt: int) -> int:
    return (int(osm_id) * 0x9E3779B1 + salt) & 0xFFFFFFFF


def _area_mesh_budgets(
    budgeted_regions: list[SemanticRegion],
    max_meshes: int,
) -> list[int]:
    """Distribute the global mesh cap across semantic regions by area."""
    budget_limit = max_meshes
    eligible: list[tuple[int, float]] = []
    for idx, semantic in enumerate(budgeted_regions):
        if semantic.ring is None:
            continue
        area, _ = _ring_area_centroid(semantic.ring)
        if area > 0.0:
            eligible.append((idx, area))

    budgets = [0] * len(budgeted_regions)
    if budget_limit <= 0 or not eligible:
        return budgets

    total_area = sum(area for _, area in eligible)
    if total_area <= 0.0:
        return budgets

    # Give every eligible polygon a chance when the global budget can cover it,
    # then distribute the remaining slots by largest fractional area share.
    base = 1 if budget_limit >= len(eligible) else 0
    remaining = budget_limit - (base * len(eligible))
    shares: list[tuple[float, int, int]] = []
    for idx, area in eligible:
        exact = (area / total_area) * remaining
        whole = int(np.floor(exact))
        budgets[idx] = base + whole
        shares.append((exact - whole, idx, whole))

    used = sum(budgets)
    for _, idx, _ in sorted(shares, reverse=True):
        if used >= budget_limit:
            break
        budgets[idx] += 1
        used += 1

    return budgets


def _budgeted_semantic_regions(
    region: RegionMap, region_rules: dict[str, object]
) -> list[SemanticRegion]:
    return [
        semantic
        for semantic in region.semantic_regions
        if semantic.ring is not None
        and semantic.kind != SemanticKind.BUILDING
        and semantic.kind in region_rules
    ]


def _generic_region_from_clip_bounds(
    clip_bounds: tuple[np.ndarray, np.ndarray],
) -> SemanticRegion:
    min_xy, max_xy = clip_bounds
    ring = np.array(
        [
            [min_xy[0], min_xy[1]],
            [min_xy[0], max_xy[1]],
            [max_xy[0], max_xy[1]],
            [max_xy[0], min_xy[1]],
            [min_xy[0], min_xy[1]],
        ],
        dtype=np.float64,
    )
    generic_feature = GISFeature(
        GENERIC_REGION,
        "synthetic",
        0,
        {},
        "polygon",
        [],
    )
    return SemanticRegion(GENERIC_REGION, generic_feature, ring=ring)


def scatter_region(
    features: list[GISFeature],
    anchor: GlobalPosition,
    cfg: PlacementConfig | None = None,
    *,
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> PlacementResult:
    """Scatter meshes and build synthetic terrain layers for a region.

    Mesh placement runs in visual priority order: semantic feature regions,
    then boundaries, then generic open gaps as a final fill pass. Placement is
    driven by rule-owned themed assets and baked scatter fields.
    """
    if clip_bounds is None:
        raise ValueError("scatter_region requires clip_bounds")
    cfg = cfg or PlacementConfig()
    region_mesh_cap = max(int(cfg.max_region_meshes), 0)
    fill_mesh_cap = max(int(cfg.max_fill_meshes), 0)
    region_rules = get_region_rules()
    boundary_rules = get_boundary_rules()
    region = RegionMap(features, anchor, cfg, clip_bounds=clip_bounds)
    meshes: list[PlacedMesh] = []
    spawn_fields = []
    placed_per_species: dict[str, int] = {}
    ctx = PlacementContext(
        region, cfg, placed_per_species, clip_bounds=clip_bounds
    )

    building_count = 0
    building_rule = region_rules.get(SemanticKind.BUILDING)
    if building_rule is not None and region_mesh_cap > 0:
        for semantic in region.semantic_regions:
            if semantic.kind != SemanticKind.BUILDING:
                continue
            if building_count >= cfg.max_buildings:
                break
            new_buildings, _ = building_rule.place(ctx, semantic)
            building_count += sum(
                1 for mesh in new_buildings if mesh.label == "building"
            )
            meshes.extend(new_buildings)
            if len(meshes) >= region_mesh_cap:
                meshes = meshes[:region_mesh_cap]
                break

    remaining_region_budget = max(region_mesh_cap - len(meshes), 0)
    budgeted_regions = _budgeted_semantic_regions(region, region_rules)
    region_budgets = _area_mesh_budgets(
        budgeted_regions, remaining_region_budget
    )
    region_budget_by_osm_id = {
        semantic.feature.osm_id: budget
        for budget, semantic in zip(
            region_budgets, budgeted_regions, strict=True
        )
    }

    for semantic in region.semantic_regions:
        if semantic.kind == SemanticKind.BUILDING:
            continue
        rule = region_rules.get(semantic.kind)
        if rule is None:
            continue
        region_budget = region_budget_by_osm_id.get(semantic.feature.osm_id)
        new_region_meshes, new_spawn_fields = rule.place(
            ctx, semantic, region_budget
        )
        spawn_fields.extend(new_spawn_fields)
        if region_budget is not None:
            new_region_meshes = new_region_meshes[:region_budget]
        meshes.extend(new_region_meshes)
        if len(meshes) >= region_mesh_cap:
            meshes = meshes[:region_mesh_cap]
            break

    if len(meshes) < region_mesh_cap:
        for semantic in region.semantic_regions:
            rule = boundary_rules.get(semantic.kind)
            if rule is None:
                continue
            new_meshes, new_spawn_fields = rule.place(ctx, semantic)
            spawn_fields.extend(new_spawn_fields)
            meshes.extend(new_meshes)
            if len(meshes) >= region_mesh_cap:
                meshes = meshes[:region_mesh_cap]
                break

    generic_rule = region_rules.get(GENERIC_REGION)
    if generic_rule is not None and fill_mesh_cap > 0:
        generic_region = _generic_region_from_clip_bounds(clip_bounds)
        new_meshes, new_spawn_fields = generic_rule.place(
            ctx, generic_region, fill_mesh_cap
        )
        spawn_fields.extend(new_spawn_fields)
        meshes.extend(new_meshes)
        total_cap = region_mesh_cap + fill_mesh_cap
        if len(meshes) > total_cap:
            meshes = meshes[:total_cap]

    return PlacementResult(meshes=meshes, spawn_fields=spawn_fields)
