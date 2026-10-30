from __future__ import annotations

import numpy as np

from engine.location import placement as p
from engine.location.placement.buildings import (
    BUILDING_ARCHETYPE,
    plan_building,
)
from engine.location.placement.footprint import (
    register_mesh,
)


class RegionRule:
    def __init__(self, blocker: bool = False):
        self._blocker = blocker

    def blocks_meshes(self) -> bool:
        return self._blocker

    def place(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> tuple[list[p.PlacedMesh], list[p.RuntimeSpawnField]]:
        policy_ctx = p.PlacementPolicyContext(ctx, region, budget)
        policies = [
            *self.policies(ctx, region, budget),
            *ctx.cfg.build_region_policies(region.kind),
        ]
        if policies:
            for policy in policies:
                if budget is not None and len(policy_ctx.meshes) >= budget:
                    break
                contribution = policy.apply(policy_ctx)
                if budget is None:
                    policy_ctx.meshes.extend(contribution.meshes)
                else:
                    remaining = max(budget - len(policy_ctx.meshes), 0)
                    policy_ctx.meshes.extend(contribution.meshes[:remaining])
                if budget is not None and len(policy_ctx.meshes) >= budget:
                    policy_ctx.spawn_fields.extend(contribution.spawn_fields)
                    policy_ctx.baked_scatter_fields.extend(
                        contribution.baked_scatter_fields
                    )
                    break
                policy_ctx.spawn_fields.extend(contribution.spawn_fields)
                policy_ctx.baked_scatter_fields.extend(
                    contribution.baked_scatter_fields
                )
                remaining = (
                    None
                    if budget is None
                    else max(budget - len(policy_ctx.meshes), 0)
                )
                policy_ctx.meshes.extend(
                    p.bake_scatter_fields(
                        ctx,
                        region,
                        contribution.baked_scatter_fields,
                        remaining,
                    )
                )
            return policy_ctx.meshes, policy_ctx.spawn_fields
        return (
            self._place_meshes(ctx, region, budget),
            self._place_spawn_fields(ctx, region, budget),
        )

    def policies(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacementPolicy]:
        return []

    def _place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
        return []

    def _place_spawn_fields(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.RuntimeSpawnField]:
        return []

    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if region.ring is None:
            return
        target = p._semantic_region_weights(region.kind)
        if target is None:
            return
        mask = p._points_in_polygon(grid.cell_en, region.ring)
        grid.blend(mask, target, 0.85)


class RegionRuleFactory:
    _registry: dict[str, type[RegionRule]] = {}

    @classmethod
    def register(cls, *kinds: str):
        def decorator(rule_cls: type[RegionRule]) -> type[RegionRule]:
            for kind in kinds:
                cls._registry[str(kind)] = rule_cls
            return rule_cls

        return decorator

    @classmethod
    def registered_keys(cls) -> set[str]:
        return set(cls._registry)

    @classmethod
    def build(cls) -> dict[str, RegionRule]:
        return {kind: rule_cls() for kind, rule_cls in cls._registry.items()}


@RegionRuleFactory.register(p.SemanticKind.ROAD, p.SemanticKind.WATER)
class BlockerRegionRule(RegionRule):
    def __init__(self):
        super().__init__(blocker=True)


@RegionRuleFactory.register(p.SemanticKind.BUILDING)
class BuildingRegionRule(BlockerRegionRule):
    # The building stands on paving that reaches this far past its walls, a
    # path around it rather than lawn up to the plinth.
    APRON_M = 1.5

    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if region.ring is None:
            return
        target = np.array([0.0, 255.0, 0.0, 0.0, 0.0], dtype=np.float32)
        lo = region.ring.min(axis=0) - self.APRON_M
        hi = region.ring.max(axis=0) + self.APRON_M
        near = np.all((grid.cell_en >= lo) & (grid.cell_en <= hi), axis=1)
        if not near.any():
            return
        points = grid.cell_en[near]
        ring = region.ring
        starts = ring[:-1] if np.allclose(ring[0], ring[-1]) else ring
        ends = np.roll(starts, -1, axis=0)
        mask = np.zeros(len(grid.cell_en), dtype=bool)
        mask[near] = p._points_in_polygon(points, ring) | (
            p._segment_distances(points, starts, ends) <= self.APRON_M
        )
        grid.blend(mask, target, 0.9)

    def _place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
        if region.ring is None:
            return []
        area, _ = p._ring_area_centroid(region.ring)
        if area < ctx.cfg.building_min_footprint_m2:
            return []
        road_starts, road_ends, _ = ctx.region.line_segments(
            p.SemanticKind.ROAD
        )
        plan = plan_building(
            region.ring,
            region.feature.tags,
            region.feature.osm_id,
            road_starts,
            road_ends,
        )
        if plan is None:
            return []
        # The client grows the building from its payload (building_mesh.h),
        # in meters, so it takes no scale.
        mesh = p.PlacedMesh(
            label="building",
            center=plan.center,
            size_scale=1.0,
            yaw=plan.yaw,
            archetype=BUILDING_ARCHETYPE,
            payload=plan.payload,
        )
        length, width = plan.length, plan.width
        footprint = p.mesh_footprint(
            mesh,
            radius=float(np.hypot(length, width) * 0.425),
            box_size=(length * 0.85, width * 0.85),
        )
        # A footprint across a partition's edge is in both partitions' features;
        # the one holding its center places it, whole, so it is placed once
        # rather than clipped away by both.
        if not self._owns(ctx, plan.center):
            return []
        if ctx.footprint_index.overlaps(footprint):
            return []
        register_mesh(ctx, mesh, footprint)
        return [mesh]

    @staticmethod
    def _owns(ctx: p.PlacementContext, center: np.ndarray) -> bool:
        if ctx.clip_bounds is not None:
            lo, hi = ctx.clip_bounds
            if np.any(center < lo) or np.any(center >= hi):
                return False
        generic = ctx.region.generic_region
        if generic.ring is not None and generic.ring.shape[0] >= 3:
            return bool(ctx.region.inside(center, generic)[0])
        return True


@RegionRuleFactory.register(p.GENERIC_REGION)
class GenericRegionRule(RegionRule):
    def policies(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacementPolicy]:
        theme_ids = ctx.cfg.theme_library.region_theme_pools.get(
            "generic_landuse", ()
        )
        themes = tuple(
            ctx.cfg.theme_library.anchor_themes[theme_id]
            for theme_id in theme_ids
        )
        return [p.OpenGapPolicy(), p.AnchorClusterPolicy(themes=themes)]


class ThemeRegionRule(RegionRule):
    theme_pool_key: str = ""

    def policies(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacementPolicy]:
        theme_ids = ctx.cfg.theme_library.region_theme_pools.get(
            self.theme_pool_key, ()
        )
        themes = tuple(
            ctx.cfg.theme_library.anchor_themes[theme_id]
            for theme_id in theme_ids
        )
        return [p.AnchorClusterPolicy(themes=themes)]


@RegionRuleFactory.register(p.SemanticKind.PARK)
class ParkRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.PARK.value


@RegionRuleFactory.register(p.SemanticKind.GARDEN, "garden")
class GardenRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.GARDEN.value


@RegionRuleFactory.register(p.SemanticKind.FOREST, "wood")
class ForestRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.FOREST.value


@RegionRuleFactory.register(p.SemanticKind.ORCHARD, "orchard")
class OrchardRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.ORCHARD.value


@RegionRuleFactory.register(p.SemanticKind.MEADOW)
class MeadowRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.MEADOW.value


@RegionRuleFactory.register(p.SemanticKind.GRASS, "grass")
class GrassRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.GRASS.value


@RegionRuleFactory.register(p.SemanticKind.SCRUB, "scrub")
class ScrubRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.SCRUB.value


@RegionRuleFactory.register(p.SemanticKind.WETLAND)
class WetlandRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.WETLAND.value


@RegionRuleFactory.register(p.SemanticKind.RESIDENTIAL)
class ResidentialRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.RESIDENTIAL.value


@RegionRuleFactory.register(p.SemanticKind.COMMERCIAL)
class CommercialRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.COMMERCIAL.value


@RegionRuleFactory.register(p.SemanticKind.INDUSTRIAL)
class IndustrialRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.INDUSTRIAL.value


@RegionRuleFactory.register(p.SemanticKind.RETAIL)
class RetailRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.RETAIL.value


@RegionRuleFactory.register(p.SemanticKind.CEMETERY)
class CemeteryRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.CEMETERY.value


@RegionRuleFactory.register(p.SemanticKind.FARMYARD)
class FarmyardRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.FARMYARD.value


@RegionRuleFactory.register(p.SemanticKind.FARMLAND)
class FarmlandRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.FARMLAND.value


@RegionRuleFactory.register(p.SemanticKind.GENERIC_LANDUSE)
class GenericLanduseRegionRule(ThemeRegionRule):
    theme_pool_key = p.SemanticKind.GENERIC_LANDUSE.value


def build_region_rules() -> dict[str, RegionRule]:
    return RegionRuleFactory.build()
