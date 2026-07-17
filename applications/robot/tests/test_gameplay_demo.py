import importlib
import unittest
from collections import OrderedDict

import numpy as np
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    GENERIC_REGION,
    MeshFootprint,
    PlacedMesh,
    PlacementConfig,
    PlacementContext,
    RegionMap,
    SemanticRegion,
    footprints_overlap,
    mesh_footprint,
    register_mesh,
)
from engine.location.placement.policies import PlacementPolicyContext

game_runtime = importlib.import_module("applications.robot.game_runtime")

_ANCHOR = GlobalPosition(30.0, 120.0, 0.0)
_CLIP_BOUNDS = (
    np.array([-20.0, -20.0], dtype=np.float64),
    np.array([180.0, 180.0], dtype=np.float64),
)


def _square_feature() -> GISFeature:
    coords = [
        (120.0, 30.0),
        (120.0, 30.0005),
        (120.0005, 30.0005),
        (120.0005, 30.0),
        (120.0, 30.0),
    ]
    return GISFeature(
        "leisure", "way", 1001, {"leisure": "park"}, "polygon", coords
    )


def _water_feature() -> GISFeature:
    coords = [
        (120.001, 30.0),
        (120.001, 30.0005),
        (120.0015, 30.0005),
        (120.0015, 30.0),
        (120.001, 30.0),
    ]
    return GISFeature(
        "natural", "way", 1002, {"natural": "water"}, "polygon", coords
    )


class _FakePlanet:
    def __init__(self, region: RegionMap):
        self.region = region
        self.region_cache = OrderedDict()

    def get_tile_index(self, anchor: GlobalPosition, lod: int):
        return game_runtime.Planet.get_tile_index(anchor, lod)

    def load_region_map(self, features, anchor, tile):
        return self.region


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


class RobotGameplayDemoTest(unittest.TestCase):
    def _policy_context(self) -> PlacementPolicyContext:
        min_xy, max_xy = _CLIP_BOUNDS
        generic_region = SemanticRegion(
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
        region = RegionMap([_square_feature()], _ANCHOR, generic_region)
        semantic = next(iter(region.semantic_regions))
        return PlacementPolicyContext(
            placement=PlacementContext(region, PlacementConfig(), _CLIP_BOUNDS),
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

    def test_npc_asset_policy_produces_payload_mesh(self):
        definition = game_runtime.load_npc_definition("shopkeeper_mika")
        ctx = self._policy_context()

        contribution = game_runtime.NpcPlacementPolicy(definition).apply(ctx)

        self.assertEqual(len(contribution.meshes), 1)
        mesh = contribution.meshes[0]
        self.assertEqual(mesh.label, "shopkeeper_mika")
        self.assertEqual(mesh.archetype, "npc_shopkeeper_mika")
        payload = mesh.payload
        self.assertEqual(payload.name, "Mika")
        self.assertEqual(payload.dialogue_id, "mika_shop_intro")
        self.assertEqual(payload.shop_item_count, 2)
        self.assertEqual(mesh.center.shape, (2,))

    def test_spawn_runtime_npc_near_user_avoids_road_and_footprints(self):
        road = GISFeature(
            "road",
            "way",
            2001,
            {"highway": "residential", "width": "10"},
            "line",
            [(120.0, 30.0), (120.001, 30.0)],
        )
        region = self._policy_context().placement.region
        road_region = RegionMap([road], _ANCHOR, region.generic_region)
        region.semantic_regions.extend(road_region.semantic_regions)
        region._rebuild_spatial_index()
        ctx = PlacementContext(region, PlacementConfig())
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
            _FakePlanet(region), _FakeOsmService([])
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


if __name__ == "__main__":
    unittest.main()
