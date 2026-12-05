import unittest
from collections import OrderedDict

import numpy as np
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    GENERIC_REGION,
    MeshFootprint,
    PlacedMesh,
    PlacementContext,
    RegionMap,
    SemanticRegion,
    empty_occupancy,
    footprints_overlap,
    mesh_footprint,
    register_mesh,
    scatter_region,
)
from engine.location.placement.buildings import BUILDING_ARCHETYPE
from engine.location.placement.policies import PlacementPolicyContext
from engine.scene.world import TileRegion

import game_runtime
from placement_content import load_placement_content

_ANCHOR = GlobalPosition(30.0, 120.0, 0.0)
_FRAME = LocalFrame(_ANCHOR, EARTH_RADIUS_M)
_CLIP_BOUNDS = (
    np.array([-20.0, -20.0], dtype=np.float64),
    np.array([180.0, 180.0], dtype=np.float64),
)


def _square_feature() -> GISFeature:
    coords = [
        (30.0, 120.0),
        (30.0005, 120.0),
        (30.0005, 120.0005),
        (30.0, 120.0005),
        (30.0, 120.0),
    ]
    return GISFeature(
        "leisure", "way", 1001, {"leisure": "park"}, "polygon", coords
    )


def _water_feature() -> GISFeature:
    coords = [
        (30.0, 120.001),
        (30.0005, 120.001),
        (30.0005, 120.0015),
        (30.0, 120.0015),
        (30.0, 120.001),
    ]
    return GISFeature(
        "natural", "way", 1002, {"natural": "water"}, "polygon", coords
    )


class _FakePlanet:
    def __init__(self, region: RegionMap, occupancy=None):
        self.tile_region = TileRegion(
            region,
            empty_occupancy(region) if occupancy is None else occupancy,
        )
        self.region_cache = OrderedDict()

    def get_tile_index(self, anchor: GlobalPosition, lod: int):
        return game_runtime.Planet.get_tile_index(anchor, lod)

    def load_tile_region(self, features, tile):
        return self.tile_region


class _FakeOsmService:
    _connection = None

    def __init__(self, features):
        self.features = features

    def features_for_tile(self, cache_key):
        return type(
            "FetchResult",
            (),
            {
                "features": self.features,
                "cache_key": cache_key,
                "was_cached": True,
            },
        )()

    def road_context_for_tile(self, cache_key):
        return []


class RobotGameplayDemoTest(unittest.TestCase):
    def _generic_region(self) -> SemanticRegion:
        min_xy, max_xy = _CLIP_BOUNDS
        return SemanticRegion(
            GENERIC_REGION,
            GISFeature(
                GENERIC_REGION,
                "synthetic",
                0,
                {},
                "polygon",
                [],
            ),
            ring=np.array(
                [
                    [min_xy[0], min_xy[1]],
                    [min_xy[0], max_xy[1]],
                    [max_xy[0], max_xy[1]],
                    [max_xy[0], min_xy[1]],
                    [min_xy[0], min_xy[1]],
                ],
                dtype=np.float64,
            ),
        )

    def _policy_context(self) -> PlacementPolicyContext:
        region = RegionMap([_square_feature()], _FRAME, self._generic_region())
        semantic = next(iter(region.semantic_regions))
        return PlacementPolicyContext(
            placement=PlacementContext(
                region, load_placement_content(), _CLIP_BOUNDS
            ),
            semantic=semantic,
        )

    def test_monster_asset_policy_produces_spawn_field(self):
        definition = game_runtime.load_monster_definition("slime_green")
        ctx = self._policy_context()

        contribution = game_runtime.MonsterSpawnPolicy(definition).apply(ctx)

        self.assertEqual(len(contribution.spawn_fields), 1)
        field = contribution.spawn_fields[0]
        self.assertEqual(field.category, "monster")
        self.assertEqual(field.region_kind, "demo_monster")
        self.assertEqual(
            [entry.label for entry in field.config.spawn_types],
            ["leaf_sprout", "ember_cub", "bubble_otter"],
        )
        self.assertGreater(field.config.radius, 0.0)

    def test_meadow_policy_scatters_disjoint_flower_patches_in_park(self):
        region = RegionMap([_square_feature()], _FRAME, self._generic_region())
        park = next(
            s for s in region.semantic_regions if s.feature.osm_id == 1001
        )
        ctx = PlacementPolicyContext(
            placement=PlacementContext(
                region, load_placement_content(), _CLIP_BOUNDS
            ),
            semantic=park,
        )

        policy = game_runtime.MeadowPolicy()
        fields = policy.apply(ctx).spawn_fields

        self.assertGreaterEqual(len(fields), 1)
        for i, field in enumerate(fields):
            self.assertEqual(field.category, "vegetation")
            self.assertEqual(field.region_kind, "flower_meadow")
            shape = field.config.shape
            self.assertEqual(shape.points.shape, (1, 2))
            self.assertTrue(3.5 <= shape.radius <= 7.0)
            weights = {e.label: e.weight for e in field.config.spawn_types}
            self.assertEqual(set(weights), set(game_runtime.FLOWER_LABELS))
            self.assertAlmostEqual(sum(weights.values()), 1.0)
            self.assertAlmostEqual(max(weights.values()), 0.75)
            for other in fields[i + 1 :]:
                gap = np.linalg.norm(
                    shape.points[0] - other.config.shape.points[0]
                )
                self.assertGreaterEqual(
                    gap, shape.radius + other.config.shape.radius
                )

        again = policy.apply(ctx).spawn_fields
        self.assertEqual(
            [f.config.shape.points.tolist() for f in fields],
            [f.config.shape.points.tolist() for f in again],
        )

    def test_residential_polygons_yield_no_shopkeepers(self):
        residential = GISFeature(
            "landuse",
            "way",
            1003,
            {"landuse": "residential"},
            "polygon",
            _square_feature().coordinates,
        )
        result = scatter_region(
            [residential],
            _FRAME,
            game_runtime.placement_config(),
            generic_region=self._generic_region(),
        )
        labels = {mesh.label for mesh in result.meshes}
        self.assertNotIn("shopkeeper_mika", labels)
        self.assertFalse(
            any(
                m.archetype and m.archetype != BUILDING_ARCHETYPE
                for m in result.meshes
            )
        )
        self.assertEqual({f.category for f in result.spawn_fields}, {"monster"})

    def test_spawn_runtime_npc_near_user_avoids_road_and_footprints(self):
        road = GISFeature(
            "road",
            "way",
            2001,
            {"highway": "residential", "width": "10"},
            "line",
            [(30.0, 120.0), (30.0, 120.001)],
        )
        region = self._policy_context().placement.region
        road_region = RegionMap([road], _FRAME, region.generic_region)
        region.semantic_regions.extend(road_region.semantic_regions)
        region._rebuild_spatial_index()
        ctx = PlacementContext(region, load_placement_content())
        blocked_mesh = PlacedMesh(
            label="blocked",
            center=np.array([30.0, 0.0], dtype=np.float64),
            size_scale=1.0,
            yaw=0.0,
        )
        blocked_footprint = MeshFootprint(
            label=blocked_mesh.label,
            center=blocked_mesh.center,
            radius=8.0,
            yaw=0.0,
            box_size=None,
        )
        register_mesh(
            ctx,
            blocked_mesh,
            blocked_footprint,
        )
        orchestrator = game_runtime.GameplayOrchestrator(
            _FakePlanet(region, ctx.claims.close()), _FakeOsmService([])
        )
        definition = game_runtime.load_npc_definition("shopkeeper_mika")

        contribution = orchestrator.spawn_runtime_npc_near_user(
            _ANCHOR,
            definition,
            radius_m=30.0,
        )

        self.assertEqual(len(contribution.meshes), 1)
        mesh = contribution.meshes[0]
        self.assertEqual(mesh.label, "shopkeeper_mika")
        self.assertLessEqual(float(np.linalg.norm(mesh.center)), 30.0 + 1e-6)
        self.assertFalse(
            region.exclude_kind(mesh.center.reshape(1, 2), "road")[0]
        )
        self.assertFalse(
            region.exclude_kind(mesh.center.reshape(1, 2), "water")[0]
        )
        self.assertFalse(
            footprints_overlap(
                blocked_footprint,
                mesh_footprint(mesh, cfg=region.cfg),
            )
        )

    def test_spawn_runtime_npc_is_near_user_not_frame_origin(self):
        region = RegionMap([], _FRAME, self._generic_region())
        orchestrator = game_runtime.GameplayOrchestrator(
            _FakePlanet(region), _FakeOsmService([])
        )
        user = GlobalPosition(30.0009, 120.0008, 0.0)
        user_local = region.frame.to_local([[30.0009, 120.0008]])[0]
        self.assertGreater(float(np.linalg.norm(user_local)), 100.0)

        contribution = orchestrator.spawn_runtime_npc_near_user(
            user,
            game_runtime.load_npc_definition("shopkeeper_mika"),
            radius_m=30.0,
        )

        self.assertEqual(len(contribution.meshes), 1)
        center = contribution.meshes[0].center
        self.assertLessEqual(
            float(np.linalg.norm(center - user_local)), 30.0 + 1e-6
        )


if __name__ == "__main__":
    unittest.main()
