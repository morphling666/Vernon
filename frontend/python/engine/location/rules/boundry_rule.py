from __future__ import annotations

import math

import numpy as np

from engine.location import placement as p


class BoundaryRule:
    def _sample_boundary_with_yaw(
        self, region_map: p.RegionMap, region: p.SemanticRegion
    ) -> list[tuple[np.ndarray, float]]:
        if region.ring is None:
            return []
        starts, ends = p._ring_boundary_segments([region.ring])
        if starts.shape[0] == 0:
            return []
        samples: list[tuple[np.ndarray, float]] = []
        for idx in range(starts.shape[0]):
            a = starts[idx]
            b = ends[idx]
            d = b - a
            length = float(np.linalg.norm(d))
            if length < 1e-6:
                continue
            yaw = float(math.atan2(d[1], d[0]))
            count = max(1, int(length // 18.0))
            for step in range(count):
                t = (step + 0.5) / count
                samples.append((a * (1.0 - t) + b * t, yaw))
        return samples

    def place(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> tuple[list[p.PlacedMesh], list[p.SpawnField]]:
        policy_ctx = p.PlacementPolicyContext(ctx, region)
        policies = self.policies(ctx, region)
        if policies:
            for policy in policies:
                contribution = policy.apply(policy_ctx)
                policy_ctx.meshes.extend(contribution.meshes)
                policy_ctx.spawn_fields.extend(contribution.spawn_fields)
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
    ) -> list[p.SpawnField]:
        return []

    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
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


@BoundaryRuleFactory.register(p.SemanticKind.RESIDENTIAL)
class ResidentialBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if region.ring is None:
            return
        starts, ends = p._ring_boundary_segments([region.ring])
        if starts.shape[0] == 0:
            return
        dist = p._segment_distances(grid.cell_en, starts, ends)
        mask = dist < 7.0
        target = np.array([85.0, 45.0, 125.0, 0.0, 0.0], dtype=np.float32)
        grid.blend(mask, target, 0.35)

    def place(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> tuple[list[p.PlacedMesh], list[p.SpawnField]]:
        return super().place(ctx, region)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("residential_edge")]


@BoundaryRuleFactory.register(p.SemanticKind.WATER)
class WaterBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if region.ring is None:
            return
        starts, ends = p._ring_boundary_segments([region.ring])
        if starts.shape[0] == 0:
            return
        dist = p._segment_distances(grid.cell_en, starts, ends)
        water_mask = grid.weights[p.LAYER_KIND_WATER] > 220.0
        bank = (dist < 9.0) & ~water_mask
        target = np.array([95.0, 0.0, 95.0, 65.0, 0.0], dtype=np.float32)
        grid.blend(bank, target, 0.45)

    def place(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> tuple[list[p.PlacedMesh], list[p.SpawnField]]:
        return super().place(ctx, region)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("water_bank")]


@BoundaryRuleFactory.register(p.SemanticKind.ROAD)
class RoadBoundaryRule(BoundaryRule):
    def apply_layer_weights(
        self, grid: p.LayerWeightGrid, region: p.SemanticRegion
    ) -> None:
        if grid.region.road_a.shape[0] == 0:
            return
        dist = p._segment_distances(
            grid.cell_en, grid.region.road_a, grid.region.road_b
        )
        road_mask = grid.weights[p.LAYER_KIND_PAVEMENT] > 220.0
        shoulder = (dist < 7.0) & ~road_mask
        target = np.array([80.0, 55.0, 120.0, 0.0, 0.0], dtype=np.float32)
        grid.blend(shoulder, target, 0.40)

    def place(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> tuple[list[p.PlacedMesh], list[p.SpawnField]]:
        return super().place(ctx, region)

    def policies(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[p.PlacementPolicy]:
        return [p.BoundaryBandPolicy("road_shoulder")]

    def _shoulder_centers(
        self, ctx: p.PlacementContext, region: p.SemanticRegion
    ) -> list[tuple[int, int, np.ndarray, float]]:
        if region.line is None or region.line.shape[0] < 2:
            return []
        centers: list[tuple[int, int, np.ndarray, float]] = []
        for idx in range(region.line.shape[0] - 1):
            a = region.line[idx]
            b = region.line[idx + 1]
            d = b - a
            length = float(np.linalg.norm(d))
            if length < 1e-6:
                continue
            tangent = d / length
            normal = np.array([-tangent[1], tangent[0]], dtype=np.float64)
            count = max(1, int(length // 36.0))
            for step in range(count):
                t = (step + 0.5) / count
                center = a * (1.0 - t) + b * t
                center = center + normal * (
                    ctx.region.cfg.road_safety_margin + 5.0
                )
                if ctx.region.excluded(center.reshape(1, 2), 0.0)[0]:
                    continue
                centers.append(
                    (idx, step, center, math.atan2(tangent[1], tangent[0]))
                )
                if len(centers) >= 24:
                    return centers
        return centers


def build_boundary_rules() -> dict[str, BoundaryRule]:
    return BoundaryRuleFactory.build()
