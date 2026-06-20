from __future__ import annotations

import math

import numpy as np

from engine.location import placement as p


class RegionRule:
    def __init__(self, blocker: bool = False):
        self._blocker = blocker

    def blocks_meshes(self) -> bool:
        return self._blocker

    def place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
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

    def place_meshes(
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
            label=p.AssetLabel.BUILDING.value,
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


_FOCAL_LABELS = {
    "park_tree_cluster": (
        p.AssetLabel.TREE_LARGE_ROUND_A,
        p.AssetLabel.TREE_LARGE_PINE_B,
    ),
    "urban_rest_spot": (
        p.AssetLabel.WOODEN_BENCH,
        p.AssetLabel.LAMP_ROUND_TOP,
    ),
    "cottage_corner": (p.AssetLabel.SIMPLE_COTTAGE,),
    "stone_marker": (p.AssetLabel.ROCK_STACK_C, p.AssetLabel.ROCK_MEDIUM_B),
    "magic_glade": (
        p.AssetLabel.GLOW_CRYSTAL_CLUSTER,
        p.AssetLabel.SMALL_PORTAL_STONE,
    ),
    "ruin_corner": (p.AssetLabel.FRIENDLY_RUIN_ARCH,),
}

_SUPPORT_LABELS = {
    "park_tree_cluster": (
        p.AssetLabel.TREE_SMALL_SAPLING_C,
        p.AssetLabel.ROCK_SMALL_A,
        p.AssetLabel.ROCK_MEDIUM_B,
        p.AssetLabel.GRASS_PATCH_A,
        p.AssetLabel.FLOWER_RED_SINGLE,
        p.AssetLabel.FLOWER_YELLOW_SINGLE,
        p.AssetLabel.CREATURE_NEST,
    ),
    "urban_rest_spot": (
        p.AssetLabel.LAMP_ROUND_TOP,
        p.AssetLabel.WOODEN_DIRECTION_SIGN,
        p.AssetLabel.LOW_FENCE_SEGMENT,
        p.AssetLabel.FLOWER_YELLOW_SINGLE,
        p.AssetLabel.GRASS_PATCH_B,
    ),
    "cottage_corner": (
        p.AssetLabel.SIMPLE_COTTAGE,
        p.AssetLabel.HEDGE_SEGMENT,
        p.AssetLabel.LOW_FENCE_SEGMENT,
        p.AssetLabel.TREE_SMALL_SAPLING_C,
        p.AssetLabel.FLOWER_RED_SINGLE,
        p.AssetLabel.FLOWER_YELLOW_SINGLE,
    ),
    "stone_marker": (
        p.AssetLabel.ROCK_SMALL_A,
        p.AssetLabel.ROCK_MEDIUM_B,
        p.AssetLabel.GRASS_PATCH_B,
    ),
    "magic_glade": (
        p.AssetLabel.FLOWER_BLUE_SINGLE,
        p.AssetLabel.ROCK_SMALL_A,
        p.AssetLabel.GRASS_PATCH_A,
    ),
    "ruin_corner": (
        p.AssetLabel.ROCK_STACK_C,
        p.AssetLabel.ROCK_SMALL_A,
        p.AssetLabel.GRASS_PATCH_B,
        p.AssetLabel.FLOWER_BLUE_SINGLE,
    ),
}

_SIGNATURE_LABELS = {
    "park_tree_cluster": (
        p.AssetLabel.TREE_LARGE_ROUND_A,
        p.AssetLabel.TREE_LARGE_PINE_B,
        p.AssetLabel.ROCK_STACK_C,
    ),
    "urban_rest_spot": (
        p.AssetLabel.WOODEN_BENCH,
        p.AssetLabel.ROCK_STACK_C,
    ),
    "cottage_corner": (
        p.AssetLabel.SIMPLE_COTTAGE,
        p.AssetLabel.WOODEN_BENCH,
        p.AssetLabel.ROCK_STACK_C,
    ),
    "stone_marker": (
        p.AssetLabel.ROCK_STACK_C,
        p.AssetLabel.SMALL_PORTAL_STONE,
    ),
    "magic_glade": (
        p.AssetLabel.GLOW_CRYSTAL_CLUSTER,
        p.AssetLabel.SMALL_PORTAL_STONE,
        p.AssetLabel.ROCK_STACK_C,
    ),
    "ruin_corner": (
        p.AssetLabel.FRIENDLY_RUIN_ARCH,
        p.AssetLabel.ROCK_STACK_C,
    ),
}

_EXTRA_SCENIC_LABELS = (
    p.AssetLabel.TREE_LARGE_ROUND_A,
    p.AssetLabel.TREE_LARGE_PINE_B,
    p.AssetLabel.SIMPLE_COTTAGE,
    p.AssetLabel.WOODEN_BENCH,
    p.AssetLabel.ROCK_STACK_C,
    p.AssetLabel.SMALL_PORTAL_STONE,
    p.AssetLabel.GLOW_CRYSTAL_CLUSTER,
    p.AssetLabel.FRIENDLY_RUIN_ARCH,
)

_COMPANION_LABELS = {
    "cottage_corner": (
        p.AssetLabel.SIMPLE_COTTAGE,
        p.AssetLabel.SIMPLE_COTTAGE,
        p.AssetLabel.SIMPLE_COTTAGE,
    ),
}

_COMPANION_RADIUS_RANGES = {
    "cottage_corner": (10.0, 18.0),
}

_THEME_POOLS = {
    p.SemanticKind.PARK: (
        "park_tree_cluster",
        "park_tree_cluster",
        "urban_rest_spot",
        "park_tree_cluster",
        "stone_marker",
        "park_tree_cluster",
        "magic_glade",
    ),
    p.SemanticKind.GARDEN: (
        "park_tree_cluster",
        "cottage_corner",
        "urban_rest_spot",
        "magic_glade",
    ),
    p.SemanticKind.FOREST: (
        "park_tree_cluster",
        "stone_marker",
        "ruin_corner",
    ),
    p.SemanticKind.ORCHARD: (
        "park_tree_cluster",
        "cottage_corner",
        "stone_marker",
    ),
    p.SemanticKind.MEADOW: (
        "park_tree_cluster",
        "stone_marker",
        "magic_glade",
    ),
    p.SemanticKind.GRASS: (
        "park_tree_cluster",
        "urban_rest_spot",
        "stone_marker",
        "magic_glade",
    ),
    p.SemanticKind.SCRUB: ("stone_marker", "ruin_corner", "magic_glade"),
    p.SemanticKind.WETLAND: ("stone_marker", "park_tree_cluster"),
    p.SemanticKind.RESIDENTIAL: (
        "cottage_corner",
        "park_tree_cluster",
        "cottage_corner",
        "urban_rest_spot",
        "cottage_corner",
        "park_tree_cluster",
        "cottage_corner",
        "stone_marker",
        "magic_glade",
    ),
    p.SemanticKind.COMMERCIAL: (
        "urban_rest_spot",
        "stone_marker",
        "park_tree_cluster",
    ),
    p.SemanticKind.INDUSTRIAL: (
        "stone_marker",
        "ruin_corner",
        "urban_rest_spot",
    ),
    p.SemanticKind.RETAIL: (
        "urban_rest_spot",
        "cottage_corner",
        "stone_marker",
    ),
    p.SemanticKind.CEMETERY: ("ruin_corner", "stone_marker", "magic_glade"),
    p.SemanticKind.FARMYARD: (
        "cottage_corner",
        "stone_marker",
        "park_tree_cluster",
    ),
    p.SemanticKind.FARMLAND: ("stone_marker", "park_tree_cluster"),
    p.SemanticKind.GENERIC_LANDUSE: (
        "park_tree_cluster",
        "urban_rest_spot",
        "stone_marker",
        "magic_glade",
    ),
}


def _scale_for(label: p.AssetLabel) -> tuple[float, float]:
    if label in (
        p.AssetLabel.TREE_LARGE_ROUND_A,
        p.AssetLabel.TREE_LARGE_PINE_B,
        p.AssetLabel.SIMPLE_COTTAGE,
        p.AssetLabel.FRIENDLY_RUIN_ARCH,
        p.AssetLabel.GLOW_CRYSTAL_CLUSTER,
    ):
        return (1.0, 1.35)
    if label in (
        p.AssetLabel.WOODEN_BENCH,
        p.AssetLabel.LAMP_ROUND_TOP,
        p.AssetLabel.SMALL_PORTAL_STONE,
        p.AssetLabel.ROCK_MEDIUM_B,
    ):
        return (0.8, 1.15)
    return (0.55, 0.95)


def _mesh(
    label: p.AssetLabel,
    center: np.ndarray,
    rng: np.random.Generator,
    yaw: float | None = None,
) -> p.PlacedMesh:
    lo, hi = _scale_for(label)
    return p.PlacedMesh(
        label=label.value,
        center=np.array([center[0], center[1]], dtype=np.float64),
        size_scale=float(rng.uniform(lo, hi)),
        yaw=float(rng.uniform(0.0, 2.0 * math.pi) if yaw is None else yaw),
    )


def _valid_center(ctx: p.PlacementContext, center: np.ndarray) -> bool:
    point = center.reshape(1, 2)
    return not bool(ctx.region.excluded(point, ctx.cfg.road_safety_margin)[0])


def _try_region_mesh(
    ctx: p.PlacementContext,
    region: p.SemanticRegion,
    meshes: list[p.PlacedMesh],
    mesh: p.PlacedMesh,
) -> bool:
    if (
        region.ring is not None
        and not p._points_in_polygon(mesh.center.reshape(1, 2), region.ring)[0]
    ):
        return False
    if not _valid_center(ctx, mesh.center):
        return False
    return p.try_place_mesh(ctx, meshes, mesh)


@RegionRuleFactory.register(p.GENERIC_REGION)
class GenericRegionRule(RegionRule):
    def place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
        mesh_budget = int(budget or 0)
        from engine.location.rules.transition_rule import place_open_gap_meshes

        return place_open_gap_meshes(ctx, mesh_budget)


@RegionRuleFactory.register(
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
    "wood",
    "park",
    "garden",
    "grass",
    "scrub",
    "orchard",
)
class ThemedRegionRule(RegionRule):
    def place_meshes(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        budget: int | None = None,
    ) -> list[p.PlacedMesh]:
        if region.ring is None:
            return []
        # CSV-authored vegetation still works as a compatibility path.
        if region.biome is not None and budget is not None:
            return p._place_clustered_vegetation(
                ctx,
                region.feature,
                region.biome,
                region.ring,
                budget,
            )
        kind = p.SemanticKind(region.kind)
        pool = _THEME_POOLS.get(
            kind, _THEME_POOLS[p.SemanticKind.GENERIC_LANDUSE]
        )
        area, centroid = p._ring_area_centroid(region.ring)
        if area <= 0.0:
            return []
        radius = float(np.clip(math.sqrt(area / math.pi) * 0.45, 8.0, 32.0))
        anchors = p._cluster_anchors(
            region.ring,
            area,
            centroid,
            radius,
            np.random.default_rng(p._seed_from_id(region.feature.osm_id, 0xCC)),
        )
        meshes: list[p.PlacedMesh] = []
        used_focals: set[p.AssetLabel] = set()
        for idx, anchor in enumerate(anchors):
            theme = pool[(region.feature.osm_id + idx) % len(pool)]
            meshes.extend(
                self._place_theme(ctx, region, anchor, theme, idx, used_focals)
            )
        return meshes

    def _place_theme(
        self,
        ctx: p.PlacementContext,
        region: p.SemanticRegion,
        anchor: np.ndarray,
        theme: str,
        anchor_idx: int,
        used_focals: set[p.AssetLabel],
    ) -> list[p.PlacedMesh]:
        rng = np.random.default_rng(
            p._seed_from_id(region.feature.osm_id, 0xD00 + anchor_idx)
        )
        meshes: list[p.PlacedMesh] = []
        focals = [
            label for label in _FOCAL_LABELS[theme] if label not in used_focals
        ] or list(_FOCAL_LABELS[theme])
        focal = focals[(region.feature.osm_id + anchor_idx) % len(focals)]
        focal_mesh = _mesh(focal, anchor, rng)
        if _try_region_mesh(ctx, region, meshes, focal_mesh):
            used_focals.add(focal)

        companion_radius = _COMPANION_RADIUS_RANGES.get(theme, (8.0, 16.0))
        for i, label in enumerate(_COMPANION_LABELS.get(theme, ())):
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi) + math.pi * (i + 0.25)
            )
            radius = float(rng.uniform(*companion_radius))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi),
            )

        signatures = [
            label for label in _SIGNATURE_LABELS[theme] if label != focal
        ]
        for i, label in enumerate(signatures):
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi)
                + (2.0 * math.pi * i / max(1, len(signatures)))
            )
            radius = float(rng.uniform(6.0, 14.0))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi),
            )

        for i in range(3):
            label_idx = (region.feature.osm_id + anchor_idx + i) % len(
                _EXTRA_SCENIC_LABELS
            )
            label = _EXTRA_SCENIC_LABELS[label_idx]
            angle = float(
                rng.uniform(0.0, 2.0 * math.pi) + (math.pi * (i + 0.5))
            )
            radius = float(rng.uniform(12.0, 22.0))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi),
            )

        supports = _SUPPORT_LABELS[theme]
        count = min(len(supports), 7)
        angle_offset = float(rng.uniform(0.0, 2.0 * math.pi))
        for i in range(count):
            label = supports[(i + anchor_idx) % len(supports)]
            radius = float(rng.uniform(4.0, 11.0))
            angle = angle_offset + (2.0 * math.pi * i / max(1, count))
            center = anchor + np.array(
                [math.cos(angle) * radius, math.sin(angle) * radius],
                dtype=np.float64,
            )
            _try_region_mesh(
                ctx,
                region,
                meshes,
                _mesh(label, center, rng, yaw=angle + math.pi),
            )
        return meshes


def build_region_rules() -> dict[str, RegionRule]:
    return RegionRuleFactory.build()
