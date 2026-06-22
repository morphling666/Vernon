from __future__ import annotations

import math

import numpy as np

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement.config import (
    _DEFAULT_VEGETATION,
    PlacementConfig,
)
from engine.location.placement.footprint import (
    PlacementContext,
    try_place_mesh,
)
from engine.location.placement.geometry import (
    _clustered_candidates,
    _ring_area_centroid,
)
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


def _scatter_pass(
    region: RegionMap,
    feature: GISFeature,
    outer_ring: np.ndarray,
    spacing: float,
    keep_prob: float,
    cfg: PlacementConfig,
    salt: int,
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> np.ndarray:
    """Return accepted (N,2) candidate points for one pass of one polygon."""
    rng = np.random.default_rng(_seed_from_id(feature.osm_id, salt))
    candidates = _clustered_candidates(outer_ring, spacing, keep_prob, rng)
    if candidates.shape[0] == 0:
        return candidates
    if clip_bounds is not None:
        min_xy, max_xy = clip_bounds
        inside_clip = np.all(
            (candidates >= min_xy) & (candidates <= max_xy), axis=1
        )
        candidates = candidates[inside_clip]
        if candidates.shape[0] == 0:
            return candidates
    blocked = region.excluded(candidates, cfg.road_safety_margin)
    return candidates[~blocked]


def _make_meshes(
    points: np.ndarray,
    label: str,
    size_range: tuple[float, float],
    rng: np.random.Generator,
) -> list[PlacedMesh]:
    """Build scatter meshes with a uniform per-instance scale.

    A single size `s` ~ U(size_range) is drawn per point and applied to all
    three box dimensions; the mesh asset carries its own proportions (a tree
    model stays tree-shaped). This matches VegetationConfig.size_range, which
    is a single range rather than separate radius/height ranges.
    """
    meshes = []
    n = points.shape[0]
    if n == 0:
        return meshes
    sizes = rng.uniform(size_range[0], size_range[1], size=n)
    yaws = rng.uniform(0.0, 2.0 * math.pi, size=n)
    for i in range(n):
        center = np.array([points[i, 0], points[i, 1]], dtype=np.float64)
        size = float(sizes[i])
        meshes.append(
            PlacedMesh(
                label=label,
                center=center,
                size_scale=size,
                yaw=float(yaws[i]),
            )
        )
    return meshes


def _area_mesh_budgets(
    plantable: list[tuple[GISFeature, str, np.ndarray]],
    cfg: PlacementConfig,
    max_meshes: int | None = None,
) -> list[int]:
    """Distribute the global mesh cap across plantable regions by area."""
    budget_limit = cfg.max_meshes if max_meshes is None else max_meshes
    eligible: list[tuple[int, float]] = []
    for idx, (_, biome, outer) in enumerate(plantable):
        if not any(veg.rarity.get(biome, 0.0) > 0.0 for veg in cfg.vegetation):
            continue
        area, _ = _ring_area_centroid(outer)
        if area > 0.0:
            eligible.append((idx, area))

    budgets = [0] * len(plantable)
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


def _place_clustered_vegetation(
    ctx: PlacementContext,
    feature: GISFeature,
    biome: str,
    outer: np.ndarray,
    budget: int,
) -> list[PlacedMesh]:
    meshes: list[PlacedMesh] = []
    region_count = 0
    for idx, veg in enumerate(ctx.cfg.vegetation):
        if region_count >= budget:
            break
        keep_prob = veg.rarity.get(biome, 0.0)
        if keep_prob <= 0.0:
            continue
        remaining = veg.num_limit - ctx.placed_per_species.get(veg.label, 0)
        if remaining <= 0:
            continue
        # Per-species salt keeps each species' scatter independent yet
        # deterministic; the size RNG is seeded the same way.
        pts = _scatter_pass(
            ctx.region,
            feature,
            outer,
            veg.spacing,
            keep_prob,
            ctx.cfg,
            salt=0x100 + idx,
            clip_bounds=ctx.clip_bounds,
        )
        if pts.shape[0] == 0:
            continue
        size_rng = np.random.default_rng(
            _seed_from_id(feature.osm_id, 0xA1 + idx)
        )
        new = _make_meshes(pts, veg.label, veg.size_range, size_rng)
        cap = min(remaining, budget - region_count)
        if len(new) > cap:
            new = new[:cap]
        accepted: list[PlacedMesh] = []
        for mesh in new:
            try_place_mesh(ctx, accepted, mesh)
        ctx.placed_per_species[veg.label] = ctx.placed_per_species.get(
            veg.label, 0
        ) + len(accepted)
        region_count += len(accepted)
        meshes.extend(accepted)
    return meshes


def _uses_default_vegetation(cfg: PlacementConfig) -> bool:
    if len(cfg.vegetation) != len(_DEFAULT_VEGETATION):
        return False
    for current, default in zip(
        cfg.vegetation, _DEFAULT_VEGETATION, strict=True
    ):
        if current.label != default.label:
            return False
        if current.category != default.category:
            return False
        if current.rarity != default.rarity:
            return False
        if current.num_limit != default.num_limit:
            return False
        if current.size_range != default.size_range:
            return False
        if current.spacing != default.spacing:
            return False
    return True


def _should_place_generic_region(
    region: RegionMap, cfg: PlacementConfig
) -> bool:
    if not _uses_default_vegetation(cfg):
        return False
    kinds = {semantic.kind for semantic in region.semantic_regions}
    has_residential = SemanticKind.RESIDENTIAL in kinds
    return has_residential and (
        SemanticKind.WATER in kinds or SemanticKind.ROAD in kinds
    )


def scatter_region(
    features: list[GISFeature],
    anchor: GlobalPosition,
    cfg: PlacementConfig | None = None,
    *,
    clip_bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> PlacementResult:
    """Scatter meshes and build synthetic terrain layers for a region.

    Mesh placement runs in visual priority order: generic open gaps first,
    then semantic feature regions, then boundaries. Custom CSV vegetation still
    uses the vegetation table; default placement uses rule-driven themed assets.
    """
    cfg = cfg or PlacementConfig()
    region_rules = get_region_rules()
    boundary_rules = get_boundary_rules()
    region = RegionMap(features, anchor, cfg)
    meshes: list[PlacedMesh] = []
    spawn_fields = []
    placed_per_species: dict[str, int] = {}
    ctx = PlacementContext(
        region, cfg, placed_per_species, clip_bounds=clip_bounds
    )

    building_count = 0
    building_rule = region_rules.get(SemanticKind.BUILDING)
    if building_rule is not None and cfg.max_meshes > 0:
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
            if len(meshes) >= cfg.max_meshes:
                meshes = meshes[: cfg.max_meshes]
                break

    generic_rule = region_rules.get(GENERIC_REGION)
    if (
        generic_rule is not None
        and cfg.max_meshes > 0
        and _should_place_generic_region(region, cfg)
    ):
        generic_budget = min(
            cfg.max_meshes, max(8, min(600, cfg.max_meshes // 5))
        )
        generic_feature = GISFeature(
            GENERIC_REGION,
            "synthetic",
            0,
            {},
            "polygon",
            [],
        )
        generic_region = SemanticRegion(GENERIC_REGION, generic_feature)
        new_meshes, new_spawn_fields = generic_rule.place(
            ctx, generic_region, generic_budget
        )
        spawn_fields.extend(new_spawn_fields)
        meshes.extend(new_meshes)
        if len(meshes) > cfg.max_meshes:
            meshes = meshes[: cfg.max_meshes]

    remaining_region_budget = max(cfg.max_meshes - len(meshes), 0)
    region_budgets = _area_mesh_budgets(
        region.plantable, cfg, remaining_region_budget
    )
    region_budget_by_osm_id = {
        feature.osm_id: budget
        for budget, (feature, _, _) in zip(
            region_budgets, region.plantable, strict=True
        )
    }

    if not _uses_default_vegetation(cfg):
        for region_budget, (feature, biome, outer) in zip(
            region_budgets, region.plantable, strict=True
        ):
            rule = region_rules.get(biome)
            if rule is None:
                continue
            region_view = SemanticRegion(
                biome, feature, ring=outer, biome=biome
            )
            new_meshes, new_spawn_fields = rule.place(
                ctx, region_view, region_budget
            )
            spawn_fields.extend(new_spawn_fields)
            meshes.extend(new_meshes)
            if len(meshes) >= cfg.max_meshes:
                meshes = meshes[: cfg.max_meshes]
                break

    for semantic in region.semantic_regions:
        if semantic.kind == SemanticKind.BUILDING:
            continue
        rule = region_rules.get(semantic.kind)
        if rule is None:
            continue
        new_region_meshes, new_spawn_fields = rule.place(ctx, semantic)
        spawn_fields.extend(new_spawn_fields)
        region_budget = region_budget_by_osm_id.get(semantic.feature.osm_id)
        if region_budget is not None:
            new_region_meshes = new_region_meshes[:region_budget]
        meshes.extend(new_region_meshes)
        if len(meshes) >= cfg.max_meshes:
            meshes = meshes[: cfg.max_meshes]
            break

    if len(meshes) < cfg.max_meshes:
        for semantic in region.semantic_regions:
            rule = boundary_rules.get(semantic.kind)
            if rule is None:
                continue
            new_meshes, new_spawn_fields = rule.place(ctx, semantic)
            spawn_fields.extend(new_spawn_fields)
            meshes.extend(new_meshes)
            if len(meshes) >= cfg.max_meshes:
                meshes = meshes[: cfg.max_meshes]
                break

    return PlacementResult(meshes=meshes, spawn_fields=spawn_fields)
