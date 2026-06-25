from __future__ import annotations

import numpy as np

from engine.location import placement as p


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
        from engine.location.placement.registries import (
            build_registered_region_policies,
        )

        policy_ctx = p.PlacementPolicyContext(ctx, region, budget)
        policies = [
            *self.policies(ctx, region, budget),
            *build_registered_region_policies(region.kind),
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
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if region.ring is None:
            return
        target = np.array([100.0, 120.0, 35.0, 0.0, 0.0], dtype=np.float32)
        mask = p._points_in_polygon(grid.cell_en, region.ring)
        grid.blend(mask, target, 0.95)

    def _place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
        if not ctx.cfg.render_buildings or region.ring is None:
            return []
        area, _ = p._ring_area_centroid(region.ring)
        if area < ctx.cfg.building_min_footprint_m2:
            return []
        center, length, width, yaw = p._min_area_rect(region.ring)
        # Native rendering normalizes building.glb to a 12m standard extent
        # before applying this multiplier. Fit it inside the smaller footprint
        # dimension so adjacent OSM buildings do not visually bleed together.
        render_extent = max(min(length, width) * 0.85, 1.0)
        scale = render_extent / 12.0
        mesh = p.PlacedMesh(
            label="building",
            center=np.array([center[0], center[1]], dtype=np.float64),
            size_scale=float(scale),
            yaw=float(yaw),
        )
        footprint = p.mesh_footprint(
            mesh,
            radius=float(np.hypot(length, width) * 0.425),
            box_size=(length * 0.85, width * 0.85),
        )
        meshes: list[p.PlacedMesh] = []
        p.try_place_mesh(ctx, meshes, mesh, footprint)
        return meshes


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
