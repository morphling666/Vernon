from contextlib import contextmanager

import numpy as np
from engine import api
from engine.location.local_frame import EARTH_RADIUS_M, LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.testing import content_config
from engine.scene.flat_world import FlatWorld
from engine.scene.world import TileIndex

from planet_walker import (
    FLAT_LENGTH_M,
    FLAT_LOD_NUM,
    FLAT_PARTITION_LOD,
    RESOLUTION_POWER,
    walk_planet,
)


@contextmanager
def walking(anchor, storage, *, flat=False):
    """The walk system of an application walking for three frames."""
    app = api.Application.create()
    try:
        walk = walk_planet(app, anchor, storage, False, flat=flat)
        for _ in range(3):
            app.update()
        yield walk
    finally:
        app.destroy()


def test_the_walker_stands_on_the_terrain_its_scene_saves(tmp_path):
    storage = tmp_path / "terrain_data"
    storage.mkdir()
    with walking(GlobalPosition(30.0, 120.0, 0.0), storage) as walk:
        world = walk._scene.world
        walker = walk._walker
        ground = walk._terrain.surface_height(*walker.position[:2], np.inf)
        assert np.isfinite(ground)
        assert walker.position[2] == ground

        scene = tmp_path / "walker.scene.json"
        api.scene_save(world, str(scene))
        text = scene.read_text()
        assert '"vernon:PlanetTerrain"' in text
        assert '"storage": "terrain_data"' in text
        assert '"vernon:PrefabInstance"' in text, "the human is saved"
        assert '"planet"' not in text, "the tiles are not saved"


def test_the_walker_stands_on_the_flat_landscape_baked_for_it(tmp_path):
    storage = tmp_path / "flat_terrain_data"
    storage.mkdir()
    anchor = GlobalPosition(30.0, 120.0, 0.0)
    world = FlatWorld(
        FLAT_LENGTH_M,
        FLAT_LOD_NUM,
        RESOLUTION_POWER,
        str(storage),
        projection=LocalFrame(anchor, EARTH_RADIUS_M),
    )
    # The partition north-east of the landscape's center, where the walker
    # starts, with a street along its south edge.
    partition = TileIndex(0, FLAT_PARTITION_LOD, 4, 4, 0)
    frame = world.local_frame(partition)
    street = frame.to_latlon(np.array([[-500.0, -480.0], [500.0, -480.0]]))
    world.place_osm_region(
        [
            GISFeature(
                "road",
                "way",
                1,
                {"highway": "residential"},
                "line",
                [tuple(p) for p in street],
            )
        ],
        partition,
        content_config(),
    )
    with walking(anchor, storage, flat=True) as walk:
        walker = walk._walker
        ground = walk._terrain.surface_height(*walker.position[:2], np.inf)
        assert np.isfinite(ground)
        assert walker.position[2] == ground

        scene = tmp_path / "walker.scene.json"
        api.scene_save(walk._scene.world, str(scene))
        text = scene.read_text()
        assert '"vernon:Landscape"' in text
        assert '"storage": "flat_terrain_data"' in text
