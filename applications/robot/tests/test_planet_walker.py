import numpy as np
from engine import api
from engine.location.osm_gis import GlobalPosition

from planet_walker import PlanetWalker


def test_the_walker_stands_on_the_terrain_its_scene_saves(tmp_path):
    storage = tmp_path / "terrain_data"
    storage.mkdir()
    with PlanetWalker(GlobalPosition(30.0, 120.0, 0.0), storage, False) as app:
        for _ in range(3):
            app.update()
        world = app._scene.world
        walker = app._walk._walker
        ground = api.terrain_surface_height(
            app._terrain, *walker.position[:2], np.inf
        )
        assert np.isfinite(ground)
        assert walker.position[2] == ground

        scene = tmp_path / "walker.scene.json"
        api.scene_save(world, str(scene))
        text = scene.read_text()
        assert '"vernon:PlanetTerrain"' in text
        assert '"storage": "terrain_data"' in text
        assert '"vernon:PrefabInstance"' in text, "the human is saved"
        assert '"planet"' not in text, "the tiles are not saved"
