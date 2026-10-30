"""A flat landscape baked through the native `Landscape`, as a planet is."""

import numpy as np
import pytest
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.testing import content_config
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.grid import CellKey
from engine.pcg.sink import MeshInstance, Reservation
from engine.scene.flat_world import FlatWorld
from engine.scene.tile_sink import TileSink, partition_of
from engine.scene.world import TileIndex

_LENGTH_M = 4096.0
# Leaves 256 m across at lod 4, of 1 m cells.
_LOD_NUM = 5
_POWER = 8
_PARTITION = TileIndex(0, 3, 4, 4, 0)


def _world(storage, **kwargs) -> FlatWorld:
    projection = LocalFrame(GlobalPosition(30.0, 120.0, 0.0), EARTH_RADIUS_M)
    return FlatWorld(
        _LENGTH_M,
        _LOD_NUM,
        _POWER,
        str(storage),
        projection=projection,
        **kwargs,
    )


def _features(world: FlatWorld) -> list[GISFeature]:
    frame = world.local_frame(_PARTITION)

    def latlon(points):
        return [tuple(p) for p in frame.to_latlon(np.asarray(points, float))]

    park = [(-200.0, 20.0), (-200.0, 200.0), (-20.0, 200.0), (-20.0, 20.0)]
    return [
        GISFeature(
            "road",
            "way",
            1,
            {"highway": "residential"},
            "line",
            latlon([(-300.0, 0.0), (300.0, 0.0)]),
        ),
        GISFeature(
            "park",
            "way",
            2,
            {"leisure": "park"},
            "polygon",
            latlon([*park, park[0]]),
        ),
    ]


def test_a_partition_bakes_into_the_landscapes_storage(tmp_path):
    world = _world(tmp_path)
    tiles = world.place_osm_region(
        _features(world), _PARTITION, content_config()
    )
    leaves = {(t.lod, t.u_idx, t.v_idx) for t in tiles if t.lod == _LOD_NUM - 1}
    assert leaves == {(4, u, v) for u in (8, 9) for v in (8, 9)}
    assert all(t.fid == 0 for t in tiles)
    for _, u, v in leaves:
        assert (tmp_path / "surface0" / f"lod4_u{u}_v{v}.data.bin").exists()
    assert _PARTITION in world.region_cache


def test_what_a_bake_placed_survives_its_tile_leaving_the_cache(tmp_path):
    world = _world(tmp_path)
    features = _features(world)
    world.place_osm_region(features, _PARTITION, content_config())
    placed = world.region_cache[_PARTITION].occupancy.footprints
    assert placed
    world._max_region_cache_entries = 0
    world._remember_tile_region(
        TileIndex(0, 3, 5, 4, 0), world.region_cache[_PARTITION]
    )
    assert _PARTITION not in world.region_cache
    assert (tmp_path / "surface0_footprint" / "lod3_u4_v4.npz").exists()
    world._max_region_cache_entries = 64
    reloaded = world.load_tile_region(features, _PARTITION, content_config())
    assert len(reloaded.occupancy.footprints) == len(placed)


def test_a_sink_maps_flat_chart_records_into_the_tiles_frame():
    world = FlatWorld.__new__(FlatWorld)
    world._length_m, world._lod_num, world._resolution_power = (
        _LENGTH_M,
        _LOD_NUM,
        _POWER,
    )
    world._projection, world._projection_at_m = None, (0.0, 0.0)
    domain = FlatDomain(_LENGTH_M, _LOD_NUM)
    sink = TileSink(world, domain, [])
    partition = partition_of(_PARTITION)
    assert partition == CellKey(0, 3, 4, 4)
    # 2304 is the partition's center.
    point = np.array([[2310.0, 2290.0]])
    sink.add_mesh(
        MeshInstance("kiosk", domain.to_canonical(point)[0], yaw_rad=0.5)
    )
    sink.reserve(Reservation("kiosk", domain.to_canonical(point)[0], 4.0))
    (mesh,) = sink.placed_meshes(partition)
    assert np.allclose(mesh.center, [6.0, -14.0], atol=domain.step_m)
    assert mesh.yaw == 0.5
    (footprint,) = sink.footprints(partition)
    assert np.allclose(footprint.center, mesh.center)


def test_a_sink_takes_only_the_domain_partitioning_its_world():
    world = FlatWorld.__new__(FlatWorld)
    world._length_m, world._lod_num = _LENGTH_M, _LOD_NUM
    with pytest.raises(ValueError, match="flat domain"):
        TileSink(world, PlanetDomain(EARTH_RADIUS_M, _LOD_NUM), [])
    with pytest.raises(ValueError, match="flat domain"):
        TileSink(world, FlatDomain(2 * _LENGTH_M, _LOD_NUM), [])
