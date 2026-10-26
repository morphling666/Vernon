"""Draws the terrain the server baked around a GPS anchor."""

import argparse
from pathlib import Path

import numpy as np
from engine import api
from engine.application import Application
from engine.location.osm_gis import GlobalPosition
from engine.scene.scene import SceneSystem

from planet_walker import (
    BAKED_LATITUDE,
    BAKED_LONGITUDE,
    TERRAIN_DATA,
    reselect,
    spawn_terrain,
)


class TerrainViewer(Application):
    def __init__(
        self, anchor: GlobalPosition, storage: Path, eye: np.ndarray
    ) -> None:
        super().__init__()
        self.add_ui("TerrainViewer")
        self._scene = SceneSystem(self._ui)
        # The scene is in the anchor's east-north-up frame, so +z is up.
        self._scene.set_camera(
            eye, np.zeros(3), np.array([0.0, 0.0, 1.0]), far=20000.0
        )
        self.add_system(self._scene)
        self._terrain = api.terrain_create(
            self._scene.world,
            spawn_terrain(self._scene.world, anchor, storage),
        )
        reselect(self._scene, self._terrain)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, default=BAKED_LATITUDE)
    parser.add_argument("--lon", type=float, default=BAKED_LONGITUDE)
    parser.add_argument("--alt", type=float, default=0.0)
    parser.add_argument("--storage", type=Path, default=TERRAIN_DATA)
    parser.add_argument(
        "--eye",
        type=float,
        nargs=3,
        default=(0.0, -200.0, 120.0),
        help="camera position in meters east, north and up of the anchor",
    )
    args = parser.parse_args()
    anchor = GlobalPosition(args.lat, args.lon, args.alt)
    with TerrainViewer(anchor, args.storage, np.array(args.eye)) as app:
        app.run()


if __name__ == "__main__":
    main()
