from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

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
from engine.location.placement.occupancy import (
    Claims,
    Occupancy,
    empty_occupancy,
)
from engine.location.placement.region_map import RegionMap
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


@dataclass
class Placed:
    meshes: list[PlacedMesh]
    spawn_fields: list[RuntimeSpawnField]
    # `reserved` and then every placed mesh's footprint, in placement order;
    # runtime spawns keep clear of them.
    occupancy: Occupancy


@dataclass
class Stage:
    """What a placement stage placed, and the occupancy after it."""

    meshes: list[PlacedMesh]
    spawn_fields: list[RuntimeSpawnField]
    occupancy: Occupancy


@dataclass
class Gardens:
    """The houses among `buildings` with their lots, the infill `houses`,
    and the occupancy after both."""

    buildings: list[PlacedMesh]
    houses: list[PlacedMesh]
    occupancy: Occupancy


def _context(
    region: RegionMap, cfg: PlacementConfig, claims: Claims
) -> PlacementContext:
    generic = region.generic_region
    return PlacementContext(
        region,
        cfg,
        clip_bounds=(generic.bounds_min, generic.bounds_max),
        claims=claims,
    )


class AreaBudgets(Module):
    """`budget` meshes shared among `regions` by area."""

    def forward(self, regions: list[SemanticRegion], budget: int) -> list[int]:
        return _area_mesh_budgets(regions, budget)


class Buildings(Module):
    """Traced OSM buildings, up to `budget` and `cfg.max_buildings`."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg

    def forward(
        self, region: RegionMap, occupancy: Occupancy, budget: int
    ) -> Stage:
        rule = self.cfg.rules.region.get(SemanticKind.BUILDING)
        claims = occupancy.open(min(budget, self.cfg.max_buildings))
        ctx = _context(region, self.cfg, claims)
        meshes: list[PlacedMesh] = []
        if rule is not None:
            for semantic in region.semantic_regions:
                if claims.full:
                    break
                if semantic.kind == SemanticKind.BUILDING:
                    meshes.extend(rule.place(ctx, semantic)[0])
        return Stage(meshes, [], claims.close())


class Lots(Module):
    """Gardens for the houses among `buildings`, then houses with gardens
    along empty residential streets, up to `cfg.max_infill_houses`. Lots
    wait for every traced building, so they never keep one out."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg

    def forward(
        self,
        region: RegionMap,
        buildings: list[PlacedMesh],
        occupancy: Occupancy,
    ) -> Gardens:
        claims = occupancy.open(self.cfg.max_infill_houses)
        planner = LotPlanner(_context(region, self.cfg, claims))
        buildings = [planner.plan(mesh) for mesh in buildings]
        houses = (
            infill_residential_houses(planner.ctx, planner)
            if SemanticKind.BUILDING in self.cfg.rules.region
            else []
        )
        return Gardens(buildings, houses, claims.close())


class Regions(Module):
    """Each region's rule, within the region's area share of `budget`."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg
        self.budgets = AreaBudgets()

    def forward(
        self, region: RegionMap, occupancy: Occupancy, budget: int
    ) -> Stage:
        rules = self.cfg.rules.region
        budgeted = _budgeted_semantic_regions(region, rules)
        shares = {
            semantic.feature.osm_id: share
            for share, semantic in zip(
                self.budgets(budgeted, max(budget, 0)), budgeted, strict=True
            )
        }
        meshes: list[PlacedMesh] = []
        spawn_fields: list[RuntimeSpawnField] = []
        for semantic in region.semantic_regions:
            if semantic.kind == SemanticKind.BUILDING:
                continue
            rule = rules.get(semantic.kind)
            if rule is None:
                continue
            share = shares.get(semantic.feature.osm_id)
            left = budget - len(meshes)
            claims = occupancy.open(left if share is None else min(share, left))
            placed, fields = rule.place(
                _context(region, self.cfg, claims), semantic, share
            )
            occupancy = claims.close()
            meshes.extend(placed)
            spawn_fields.extend(fields)
            if len(meshes) >= budget:
                break
        return Stage(meshes, spawn_fields, occupancy)


class Boundaries(Module):
    """Bands along region edges by their kinds' boundary rules, up to
    `budget`."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg

    def forward(
        self, region: RegionMap, occupancy: Occupancy, budget: int
    ) -> Stage:
        rules = self.cfg.rules.boundary
        meshes: list[PlacedMesh] = []
        spawn_fields: list[RuntimeSpawnField] = []
        for semantic in region.semantic_regions:
            if len(meshes) >= budget:
                break
            rule = rules.get(semantic.kind)
            if rule is None:
                continue
            claims = occupancy.open(budget - len(meshes))
            placed, fields = rule.place(
                _context(region, self.cfg, claims), semantic
            )
            occupancy = claims.close()
            meshes.extend(placed)
            spawn_fields.extend(fields)
        return Stage(meshes, spawn_fields, occupancy)


class Fill(Module):
    """The generic rule over the whole region, up to `budget`."""

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg

    def forward(
        self, region: RegionMap, occupancy: Occupancy, budget: int
    ) -> Stage:
        rule = self.cfg.rules.region.get(GENERIC_REGION)
        if rule is None or budget <= 0:
            return Stage([], [], occupancy)
        claims = occupancy.open(budget)
        meshes, spawn_fields = rule.place(
            _context(region, self.cfg, claims), region.generic_region, budget
        )
        return Stage(meshes, spawn_fields, claims.close())


class Placement(Module):
    """A region's meshes and spawn fields from its rules, in visual priority
    order: traced buildings, gardens and infill houses, region rules within
    their area budgets, boundaries, then the generic fill. Each stage keeps
    clear of the occupancy the one before returns, starting from the
    `reserved` footprints (pcg structures).

    Buildings, region rules and boundaries share `cfg.max_region_meshes`;
    the fill has `cfg.max_fill_meshes` and infill houses their own cap.
    """

    def __init__(self, cfg: PlacementConfig):
        self.cfg = cfg
        self.buildings = Buildings(cfg)
        self.lots = Lots(cfg)
        self.regions = Regions(cfg)
        self.boundaries = Boundaries(cfg)
        self.fill = Fill(cfg)

    def forward(
        self, region: RegionMap, reserved: Sequence[MeshFootprint] = ()
    ) -> Placed:
        cap = max(int(self.cfg.max_region_meshes), 0)
        occupancy = empty_occupancy(region).claimed(reserved)
        buildings = self.buildings(region, occupancy, cap)
        gardens = self.lots(region, buildings.meshes, buildings.occupancy)
        cap -= len(gardens.buildings)
        regions = self.regions(region, gardens.occupancy, cap)
        cap -= len(regions.meshes)
        boundaries = self.boundaries(region, regions.occupancy, cap)
        fill = self.fill(
            region,
            boundaries.occupancy,
            max(int(self.cfg.max_fill_meshes), 0),
        )
        meshes = [
            *gardens.buildings,
            *regions.meshes,
            *boundaries.meshes,
            *fill.meshes,
            *gardens.houses,
        ]
        road_starts, road_ends, _ = region.line_segments(SemanticKind.ROAD)
        return Placed(
            grow_scattered_houses(meshes, road_starts, road_ends),
            [
                *regions.spawn_fields,
                *boundaries.spawn_fields,
                *fill.spawn_fields,
            ],
            fill.occupancy,
        )
