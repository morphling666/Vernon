import unittest
from unittest.mock import patch

import numpy as np
from engine.location.osm_gis import GlobalPosition
from engine.location.placement import (
    FieldConfig,
    FieldEntry,
    FieldShape,
    PlacedMesh,
    PlacementResult,
    RuntimeSpawnField,
)
from engine.scene.planet import Planet, TileIndex
from engine.utils.serialization import F32, I32, Serialization


@Serialization.register("shop_village_general")
class ShopPayload:
    item_id: str
    stock: I32
    price: F32


class _FakeImpl:
    def __init__(self):
        self.meshes = []
        self.spawn_fields = []

    def addMesh(self, *args):
        self.meshes.append(args)

    def addMeshWithPayload(self, *args):
        self.meshes.append(args)

    def addSpawnField(self, *args):
        self.spawn_fields.append(args)

    def assignTileData(self, *args):
        pass

    def commitTile(self, *args):
        return []


class PlanetSpawnFieldBridgeTest(unittest.TestCase):
    def test_add_mesh_with_payload_forwards_serialized_payload_bytes(self):
        planet = Planet.__new__(Planet)
        planet._impl = _FakeImpl()
        payload = Serialization.serialize(
            ShopPayload(item_id="potion_health_small", stock=9, price=12.5)
        )
        center = np.array([4.0, 5.0], dtype=np.float64)

        planet.add_mesh_with_payload(
            "shop_mesh",
            "shop_village_general",
            center,
            1.5,
            0.25,
            payload,
        )

        self.assertEqual(len(planet._impl.meshes), 1)
        args = planet._impl.meshes[0]
        self.assertEqual(args[0], "shop_mesh")
        self.assertEqual(args[1], "shop_village_general")
        np.testing.assert_array_equal(args[2], center)
        self.assertEqual(args[3], 1.5)
        self.assertEqual(args[4], 0.25)
        self.assertEqual(args[5], payload)

    def test_place_osm_region_forwards_spawn_fields_to_native_impl(self):
        planet = Planet.__new__(Planet)
        planet._radius = 6371000.0
        planet._lod_num = 3
        planet._resolution_power = 2
        planet._diameter = 2 * planet._radius
        planet._impl = _FakeImpl()

        result = PlacementResult(
            meshes=[
                PlacedMesh(
                    label="custom_tree",
                    center=np.array([1.0, 2.0], dtype=np.float64),
                    size_scale=1.2,
                    yaw=0.3,
                ),
                PlacedMesh(
                    label="npc_shopkeeper_mika",
                    center=np.array([3.0, 4.0], dtype=np.float64),
                    size_scale=1.0,
                    yaw=0.5,
                    payload_archetype="npc_shopkeeper_mika",
                    payload_data=b"\x01demo",
                ),
            ],
            spawn_fields=[
                RuntimeSpawnField(
                    category="vegetation",
                    region_kind="grass",
                    config=FieldConfig(
                        shape=FieldShape(
                            points=np.array(
                                [[1.0, 2.0], [3.0, 4.0]], dtype=np.float64
                            ),
                            radius=2.5,
                        ),
                        seed=99,
                        spawn_types=[
                            FieldEntry(
                                label="grass_patch_b",
                                weight=0.7,
                                scale_range=(0.4, 0.9),
                            ),
                            FieldEntry(
                                label="flower_yellow_single", weight=0.3
                            ),
                        ],
                        density=1.25,
                        max_count=None,
                        min_spacing=0.6,
                    ),
                )
            ],
        )

        with (
            patch("engine.scene.planet.scatter_region", return_value=result),
            patch("engine.scene.planet.build_tile_data", return_value=[]),
        ):
            planet.place_osm_region(
                [],
                GlobalPosition(30.0, 120.0, 0.0),
                TileIndex(fid=0, lod=2, u_idx=0, v_idx=0, k_idx=0),
            )

        self.assertEqual(len(planet._impl.meshes), 2)
        payload_args = planet._impl.meshes[1]
        self.assertEqual(payload_args[0], "npc_shopkeeper_mika")
        self.assertEqual(payload_args[1], "npc_shopkeeper_mika")
        self.assertEqual(payload_args[5], b"\x01demo")
        self.assertEqual(len(planet._impl.spawn_fields), 1)
        args = planet._impl.spawn_fields[0]
        self.assertEqual(args[0], "vegetation")
        self.assertEqual(args[1], "grass")
        np.testing.assert_array_equal(
            args[2], result.spawn_fields[0].config.shape.points
        )
        self.assertEqual(args[3], 2.5)
        self.assertEqual(args[4], 99)
        self.assertEqual(args[5], 1.25)
        self.assertEqual(args[6], -1)
        self.assertEqual(args[7], 0.6)
        self.assertEqual(
            args[8],
            [
                ("grass_patch_b", 0.7, 0.4, 0.9),
                ("flower_yellow_single", 0.3, 1.0, 1.0),
            ],
        )


if __name__ == "__main__":
    unittest.main()
