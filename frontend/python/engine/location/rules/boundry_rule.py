from __future__ import annotations

from collections.abc import Iterator

import numpy as np

from engine.location import placement as p


class BoundaryRule:
    def place(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> tuple[list[p.PlacedMesh], list[p.RuntimeSpawnField]]:
        from engine.location.placement.registries import (
            build_registered_boundary_policies,
        )

        policy_ctx = p.PlacementPolicyContext(ctx, region)
        policies = [
            *self.policies(ctx, region),
            *build_registered_boundary_policies(region.kind),
        ]
        if policies:
            for policy in policies:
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
            self._place_meshes(ctx, region),
            self._place_spawn_fields(ctx, region),
        )

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return []

    def _place_meshes(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacedMesh]:
        return []

    def _place_spawn_fields(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.RuntimeSpawnField]:
        return []

    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, regions: list[p.SemanticRegion]
    ) -> None:
        """Paint this kind's boundary band, once per grid. `regions` are all
        regions of the kind near the grid, so a rule can paint per region or
        from their union."""
        return


class BoundaryRuleFactory:
    _registry: dict[str, type[BoundaryRule]] = {}

    @classmethod
    def register(cls, *kinds: str):
        def decorator(rule_cls: type[BoundaryRule]) -> type[BoundaryRule]:
            for kind in kinds:
                cls._registry[str(kind)] = rule_cls
            return rule_cls

        return decorator

    @classmethod
    def registered_keys(cls) -> set[str]:
        return set(cls._registry)

    @classmethod
    def build(cls) -> dict[str, BoundaryRule]:
        return {kind: rule_cls() for kind, rule_cls in cls._registry.items()}


def _ring_edges(
    regions: list[p.SemanticRegion],
) -> Iterator[tuple[np.ndarray, np.ndarray]]:
    for region in regions:
        if region.ring is not None and region.ring_segment_starts.shape[0]:
            yield region.ring_segment_starts, region.ring_segment_ends


@BoundaryRuleFactory.register(p.SemanticKind.RESIDENTIAL)
class ResidentialBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, regions: list[p.SemanticRegion]
    ) -> None:
        target = np.array([85.0, 45.0, 125.0, 0.0, 0.0], dtype=np.float32)
        for starts, ends in _ring_edges(regions):
            grid.blend(grid.near_segments(starts, ends, 7.0), target, 0.35)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("residential_edge")]


@BoundaryRuleFactory.register(p.SemanticKind.WATER)
class WaterBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, regions: list[p.SemanticRegion]
    ) -> None:
        target = np.array([95.0, 0.0, 95.0, 65.0, 0.0], dtype=np.float32)
        for starts, ends in _ring_edges(regions):
            # Re-read per ring: an earlier bank blend lowers the water weight.
            water_mask = grid.weights[p.LAYER_KIND_WATER] > 220.0
            bank = grid.near_segments(starts, ends, 9.0) & ~water_mask
            grid.blend(bank, target, 0.45)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("water_bank")]


@BoundaryRuleFactory.register(p.SemanticKind.ROAD)
class RoadBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, regions: list[p.SemanticRegion]
    ) -> None:
        # One band around the whole network: a blend per road would darken
        # shoulders wherever roads are dense.
        lines = [r for r in regions if r.line_segment_starts.shape[0] > 0]
        if not lines:
            return
        road_a = np.concatenate([r.line_segment_starts for r in lines])
        road_b = np.concatenate([r.line_segment_ends for r in lines])
        road_mask = grid.weights[p.LAYER_KIND_PAVEMENT] > 220.0
        shoulder = grid.near_segments(road_a, road_b, 7.0) & ~road_mask
        target = np.array([80.0, 55.0, 120.0, 0.0, 0.0], dtype=np.float32)
        grid.blend(shoulder, target, 0.40)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("road_shoulder")]


def build_boundary_rules() -> dict[str, BoundaryRule]:
    return BoundaryRuleFactory.build()
