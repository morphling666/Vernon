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
        """`budget` is what the policies plan for; the stage enforces it
        through `ctx.claims`, which stop placing once it is spent."""
        policy_ctx = p.PlacementPolicyContext(ctx, region, budget)
        policies = [
            *self.policies(ctx, region, budget),
            *ctx.cfg.build_region_policies(region.kind),
        ]
        if policies:
            for policy in policies:
                if ctx.claims.full:
                    break
                contribution = policy.apply(policy_ctx)
                policy_ctx.meshes.extend(contribution.meshes)
                policy_ctx.spawn_fields.extend(contribution.spawn_fields)
                policy_ctx.baked_scatter_fields.extend(
                    contribution.baked_scatter_fields
                )
                policy_ctx.meshes.extend(
                    p.bake_scatter_fields(
                        ctx, region, contribution.baked_scatter_fields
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

    def reach_m(self, cfg: p.PlacementConfig) -> float:
        """How far past its region's ground `apply_layer_weights` paints:
        the leaves' halo (leaves.py) is the largest reach of the rules."""
        return 0.0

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


class BlockerRegionRule(RegionRule):
    def __init__(self):
        super().__init__(blocker=True)


class BuildingRegionRule(BlockerRegionRule):
    # The building stands on paving that reaches this far past its walls, a
    # path around it rather than lawn up to the plinth.
    APRON_M = 1.5

    def reach_m(self, cfg: p.PlacementConfig) -> float:
        return self.APRON_M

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
            cfg=ctx.cfg,
            radius=float(np.hypot(length, width) * 0.425),
            box_size=(length * 0.85, width * 0.85),
        )
        # A footprint across a partition's edge is in both partitions' features;
        # the one holding its center places it, whole, so it is placed once
        # rather than clipped away by both.
        if not self._owns(ctx, plan.center):
            return []
        if ctx.claims.overlaps(footprint):
            return []
        return [mesh] if register_mesh(ctx, mesh, footprint) else []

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
    """Anchor clusters of the themes the theme library pools under
    `theme_pool`."""

    def __init__(self, theme_pool: str):
        super().__init__()
        self.theme_pool = theme_pool

    def policies(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacementPolicy]:
        library = ctx.cfg.theme_library
        themes = tuple(
            library.anchor_themes[theme_id]
            for theme_id in library.region_theme_pools.get(self.theme_pool, ())
        )
        return [p.AnchorClusterPolicy(themes=themes)]


# Kinds placed from the theme pool of the same name.
THEMED_KINDS = (
    p.SemanticKind.PARK,
    p.SemanticKind.GARDEN,
    p.SemanticKind.FOREST,
    p.SemanticKind.ORCHARD,
    p.SemanticKind.MEADOW,
    p.SemanticKind.GRASS,
    p.SemanticKind.SCRUB,
    p.SemanticKind.WETLAND,
    p.SemanticKind.RESIDENTIAL,
    p.SemanticKind.COMMERCIAL,
    p.SemanticKind.INDUSTRIAL,
    p.SemanticKind.RETAIL,
    p.SemanticKind.CEMETERY,
    p.SemanticKind.FARMYARD,
    p.SemanticKind.FARMLAND,
    p.SemanticKind.GENERIC_LANDUSE,
)


def build_region_rules() -> dict[str, RegionRule]:
    """The engine's region rules by kind."""
    blocker = BlockerRegionRule()
    return {
        p.SemanticKind.ROAD.value: blocker,
        p.SemanticKind.WATER.value: blocker,
        p.SemanticKind.BUILDING.value: BuildingRegionRule(),
        p.GENERIC_REGION: GenericRegionRule(),
        **{kind.value: ThemeRegionRule(kind.value) for kind in THEMED_KINDS},
    }
