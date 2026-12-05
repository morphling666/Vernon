import tempfile
import unittest
from collections import OrderedDict
from pathlib import Path

import numpy as np
from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    GENERIC_REGION,
    FieldConfig,
    FieldEntry,
    FieldShape,
    MeshFootprint,
    PlacedMesh,
    PlacementConfig,
    PlacementContext,
    PlacementResult,
    RegionMap,
    RuntimeSpawnField,
    SemanticRegion,
    empty_occupancy,
    register_mesh,
)
from engine.pcg.module import Module
from engine.scene.planet import Planet, TileIndex
from engine.scene.world import TileRegion
from engine.utils.serialization import F32, I32, Serialization


class _Fixed(Module):
    """A dressing that returns `result` whatever it is given."""

    def __init__(self, result: PlacementResult):
        self.result = result

    def forward(self, *args, **kwargs) -> PlacementResult:
        return self.result


@Serialization.register("shop_village_general")
class ShopPayload:
    item_id: str
    stock: I32
    price: F32


@Serialization.register("spawn_reward")
class SpawnRewardPayload:
    reward_id: str
    amount: I32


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

    def test_payload_archetype_can_be_empty_string(self):
        planet = Planet.__new__(Planet)
        payload = ShopPayload(
            item_id="potion_health_small",
            stock=9,
            price=12.5,
        )

        serialized = planet._serialize_payload("", payload)

        self.assertEqual(serialized, Serialization.serialize(payload))

    def test_place_osm_region_serializes_payloads_at_native_boundary(self):
        planet = Planet.__new__(Planet)
        planet._radius = 6371000.0
        planet._lod_num = 3
        planet._resolution_power = 2
        planet._diameter = 2 * planet._radius
        planet._impl = _FakeImpl()
        planet._storage_path = Path(".")
        planet.region_cache = OrderedDict()
        planet._max_region_cache_entries = 64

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
                    archetype="shop_village_general",
                    payload=ShopPayload(
                        item_id="potion_health_small",
                        stock=9,
                        price=12.5,
                    ),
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
                                archetype="spawn_reward",
                                payload=SpawnRewardPayload(
                                    reward_id="grass_seed", amount=3
                                ),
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

        planet.place_osm_region(
            [],
            TileIndex(fid=0, lod=2, u_idx=0, v_idx=0, k_idx=0),
            dressing=_Fixed(result),
        )

        self.assertEqual(len(planet._impl.meshes), 2)
        payload_args = planet._impl.meshes[1]
        self.assertEqual(payload_args[0], "npc_shopkeeper_mika")
        self.assertEqual(payload_args[1], "shop_village_general")
        self.assertEqual(
            payload_args[5],
            Serialization.serialize(
                ShopPayload(
                    item_id="potion_health_small",
                    stock=9,
                    price=12.5,
                )
            ),
        )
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
                (
                    "grass_patch_b",
                    0.7,
                    0.4,
                    0.9,
                    "spawn_reward",
                    Serialization.serialize(
                        SpawnRewardPayload(reward_id="grass_seed", amount=3)
                    ),
                ),
                ("flower_yellow_single", 0.3, 1.0, 1.0, "", b""),
            ],
        )

    def test_region_cache_eviction_flushes_footprints_for_rebuild(self):
        planet = Planet.__new__(Planet)
        with tempfile.TemporaryDirectory() as directory:
            planet._storage_path = Path(directory)
            planet._radius = 6371000.0
            planet._lod_num = 17
            planet._resolution_power = 8
            planet.region_cache = OrderedDict()
            planet._max_region_cache_entries = 1
            frame = LocalFrame(GlobalPosition(30.0, 120.0, 0.0), planet._radius)
            tile_a = TileIndex(fid=2, lod=13, u_idx=6619, v_idx=7007, k_idx=0)
            tile_b = TileIndex(fid=2, lod=13, u_idx=6620, v_idx=7007, k_idx=0)
            generic = SemanticRegion(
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
                        [0.0, 0.0],
                        [0.0, 100.0],
                        [100.0, 100.0],
                        [100.0, 0.0],
                        [0.0, 0.0],
                    ],
                    dtype=np.float64,
                ),
            )
            region_a = RegionMap([], frame, generic)
            ctx = PlacementContext(region_a, PlacementConfig())
            mesh = PlacedMesh(
                label="cached_tree",
                center=np.array([10.0, 10.0], dtype=np.float64),
                size_scale=1.0,
                yaw=0.0,
            )
            register_mesh(
                ctx,
                mesh,
                MeshFootprint(
                    label=mesh.label,
                    center=mesh.center,
                    radius=2.0,
                    yaw=mesh.yaw,
                    box_size=None,
                ),
            )
            region_b = RegionMap([], frame, generic)

            planet._remember_tile_region(
                tile_a, TileRegion(region_a, ctx.claims.close())
            )
            planet._remember_tile_region(
                tile_b, TileRegion(region_b, empty_occupancy(region_b))
            )

            self.assertNotIn(tile_a, planet.region_cache)
            footprint_path = planet._footprint_cache_path(tile_a)
            self.assertTrue(footprint_path.exists())
            self.assertTrue(planet._footprint_commit_path(tile_a).exists())

            reloaded = planet.load_tile_region([], tile_a).occupancy

            self.assertEqual(reloaded.count, 1)
            self.assertEqual(reloaded.footprints[0].label, "cached_tree")


if __name__ == "__main__":
    unittest.main()
