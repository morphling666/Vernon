import importlib
import unittest

import numpy as np
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    PlacementConfig,
    PlacementContext,
    RegionMap,
)
from engine.location.placement.policies import PlacementPolicyContext
from engine.utils.serialization import Serialization

gameplay_demo = importlib.import_module("applications.robot.gameplay_demo")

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


class RobotGameplayDemoTest(unittest.TestCase):
    def _policy_context(self) -> PlacementPolicyContext:
        region = RegionMap([_square_feature()], _ANCHOR)
        semantic = next(iter(region.semantic_regions))
        return PlacementPolicyContext(
            placement=PlacementContext(region, PlacementConfig(), {}),
            semantic=semantic,
        )

    def test_monster_asset_policy_produces_spawn_field(self):
        definition = gameplay_demo.load_monster_definition("slime_green")
        ctx = self._policy_context()

        contribution = gameplay_demo.RobotDemoMonsterPolicy(definition).apply(
            ctx
        )

        self.assertEqual(len(contribution.spawn_fields), 1)
        field = contribution.spawn_fields[0]
        self.assertEqual(field.category, "monster")
        self.assertEqual(field.region_kind, "demo_monster")
        self.assertEqual(
            field.config.spawn_types[0].label, "monster_slime_green"
        )
        self.assertGreater(field.config.radius, 0.0)

    def test_npc_asset_policy_produces_payload_mesh(self):
        definition = gameplay_demo.load_npc_definition("shopkeeper_mika")
        ctx = self._policy_context()

        contribution = gameplay_demo.RobotDemoNpcPolicy(definition).apply(ctx)

        self.assertEqual(len(contribution.meshes), 1)
        mesh = contribution.meshes[0]
        self.assertEqual(mesh.label, "npc_shopkeeper_mika")
        self.assertEqual(mesh.payload_archetype, "npc_shopkeeper_mika")
        self.assertIsInstance(mesh.payload_data, bytes)
        self.assertGreater(len(mesh.payload_data), 0)

        payload = Serialization.deserialize(
            mesh.payload_archetype, mesh.payload_data
        )
        self.assertEqual(payload.name, "Mika")
        self.assertEqual(payload.dialogue_id, "mika_shop_intro")
        self.assertEqual(payload.shop_item_count, 2)
        self.assertEqual(mesh.center.shape, (2,))

    def test_place_demo_region_uses_registered_region_and_boundary_policies(
        self,
    ):
        registries = importlib.import_module(
            "engine.location.placement.registries"
        )
        original_region = {
            kind: list(factories)
            for kind, factories in registries._region_policy_factories.items()
        }
        original_boundary = {
            kind: list(factories)
            for kind, factories in registries._boundary_policy_factories.items()
        }
        original_registered = gameplay_demo._POLICIES_REGISTERED
        registries._region_policy_factories.clear()
        registries._boundary_policy_factories.clear()
        gameplay_demo._POLICIES_REGISTERED = False

        try:
            result = gameplay_demo.place_demo_region(
                [_square_feature(), _water_feature()],
                _ANCHOR,
                clip_bounds=_CLIP_BOUNDS,
            )

            monster_fields = [
                field
                for field in result.spawn_fields
                if field.category == "monster"
            ]
            npc_meshes = [
                mesh
                for mesh in result.meshes
                if mesh.label == "npc_shopkeeper_mika"
            ]
            self.assertEqual(len(monster_fields), 1)
            self.assertEqual(len(npc_meshes), 1)
            self.assertEqual(
                npc_meshes[0].payload_archetype, "npc_shopkeeper_mika"
            )
        finally:
            registries._region_policy_factories.clear()
            registries._region_policy_factories.update(original_region)
            registries._boundary_policy_factories.clear()
            registries._boundary_policy_factories.update(original_boundary)
            gameplay_demo._POLICIES_REGISTERED = original_registered


if __name__ == "__main__":
    unittest.main()
