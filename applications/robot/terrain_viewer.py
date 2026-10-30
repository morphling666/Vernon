"""Draws the terrain the server baked around a GPS anchor, or with --flat the
flat landscape flat_bake.py baked."""

import argparse
from pathlib import Path

import numpy as np
from engine import api
from engine.application import Application
from engine.location.osm_gis import GlobalPosition

from planet_walker import (
    BAKED_LATITUDE,
    BAKED_LONGITUDE,
    FLAT_TERRAIN_DATA,
    TERRAIN_DATA,
    outdoor_scene,
    reselect,
    spawn_flat_terrain,
    spawn_terrain,
)


class TerrainViewer(Application):
    def __init__(
        self,
        anchor: GlobalPosition,
        storage: Path,
        eye: np.ndarray,
        *,
        flat: bool = False,
    ) -> None:
        super().__init__()
        self.add_ui("TerrainViewer")
        self._scene = outdoor_scene(self._ui)
        # The scene is in the anchor's east-north-up frame, so +z is up.
        self._scene.set_camera(
            eye, np.zeros(3), np.array([0.0, 0.0, 1.0]), far=20000.0
        )
        self.add_system(self._scene)
        terrain = (
            spawn_flat_terrain(self._scene.world, storage)
            if flat
            else spawn_terrain(self._scene.world, anchor, storage)
        )
        self._terrain = api.terrain_create(self._scene.world, terrain)
        reselect(self._scene, self._terrain)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, default=BAKED_LATITUDE)
    parser.add_argument("--lon", type=float, default=BAKED_LONGITUDE)
    parser.add_argument("--alt", type=float, default=0.0)
    parser.add_argument("--storage", type=Path)
    parser.add_argument("--flat", action="store_true")
    parser.add_argument(
        "--eye",
        type=float,
        nargs=3,
        default=(0.0, -200.0, 120.0),
        help="camera position in meters east, north and up of the anchor",
    )
    args = parser.parse_args()
    anchor = GlobalPosition(args.lat, args.lon, args.alt)
    storage = args.storage or (FLAT_TERRAIN_DATA if args.flat else TERRAIN_DATA)
    with TerrainViewer(
        anchor, storage, np.array(args.eye), flat=args.flat
    ) as app:
        app.run()


if __name__ == "__main__":
    main()
