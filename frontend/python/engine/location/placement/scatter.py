from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from engine.location.placement.buildings import grow_scattered_houses
from engine.location.placement.config import PlacementConfig
from engine.location.placement.footprint import PlacementContext
from engine.location.placement.geometry import _ring_area_centroid
from engine.location.placement.lots import LotPlanner, infill_residential_houses
from engine.location.placement.models import (
    GENERIC_REGION,
    MeshFootprint,
    PlacedMesh,
    RuntimeSpawnField,
    SemanticKind,
    SemanticRegion,
)
from engine.location.placement.region_map import RegionMap
from engine.location.placement.registries import (
    get_boundary_rules,
    get_region_rules,
)
from engine.pcg.module import Module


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


class Placement(Module):
    """A region's meshes and spawn fields from its rules, in visual priority
    order: traced buildings, gardens and infill houses, region rules within
    their area budgets, boundaries, then the generic fill.

    `reserved` footprints (pcg structures) are registered before any rule
    runs, so every mesh keeps clear of them. Placed footprints are recorded
    in the region's `footprint_index`, which the runtime spawns read back.
    """

    def __init__(
        self,
        cfg: PlacementConfig,
        region_rules: dict | None = None,
        boundary_rules: dict | None = None,
    ):
        self.cfg = cfg
        self.region_rules = (
            get_region_rules() if region_rules is None else region_rules
        )
        self.boundary_rules = (
            get_boundary_rules() if boundary_rules is None else boundary_rules
        )

    def forward(
        self, region: RegionMap, reserved: Sequence[MeshFootprint] = ()
    ) -> tuple[list[PlacedMesh], list[RuntimeSpawnField]]:
        return _place(
            region, self.cfg, self.region_rules, self.boundary_rules, reserved
        )


def _place(
    region: RegionMap,
    cfg: PlacementConfig,
    region_rules: dict,
    boundary_rules: dict,
    reserved: Sequence[MeshFootprint],
) -> tuple[list[PlacedMesh], list[RuntimeSpawnField]]:
    generic_region = region.generic_region
    clip_bounds = (generic_region.bounds_min, generic_region.bounds_max)
    region_mesh_cap = max(int(cfg.max_region_meshes), 0)
    fill_mesh_cap = max(int(cfg.max_fill_meshes), 0)
    meshes: list[PlacedMesh] = []
    spawn_fields = []
    ctx = PlacementContext(
        region,
        cfg,
        clip_bounds=clip_bounds,
    )
    for footprint in reserved:
        ctx.footprint_index.insert(footprint)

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

    # Gardens, then houses along empty residential streets, before any scatter
    # so it keeps out of both; lots wait for every traced building so they
    # never keep one out.
    lots = LotPlanner(ctx)
    meshes = [lots.plan(mesh) for mesh in meshes]
    infill = (
        infill_residential_houses(ctx, lots, cfg.max_infill_houses)
        if building_rule is not None
        else []
    )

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
        new_meshes, new_spawn_fields = generic_rule.place(
            ctx, region.generic_region, fill_mesh_cap
        )
        spawn_fields.extend(new_spawn_fields)
        meshes.extend(new_meshes)
        total_cap = region_mesh_cap + fill_mesh_cap
        if len(meshes) > total_cap:
            meshes = meshes[:total_cap]
    meshes.extend(infill)

    road_starts, road_ends, _ = region.line_segments(SemanticKind.ROAD)
    meshes = grow_scattered_houses(meshes, road_starts, road_ends)
    return meshes, spawn_fields
