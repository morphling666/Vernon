"""Draws the terrain the server baked around a GPS anchor, or with --flat the
flat landscape flat_bake.py baked."""

import argparse
from pathlib import Path

import numpy as np
from engine import api, application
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


def view_terrain(
    app: application.Application,
    anchor: GlobalPosition,
    storage: Path,
    eye: np.ndarray,
    *,
    flat: bool = False,
) -> None:
    """Opens the app's window on the terrain stored at storage."""
    app.open_window("TerrainViewer", 1280, 720, True)
    scene = outdoor_scene(application.gui(app))
    # The scene is in the anchor's east-north-up frame, so +z is up.
    scene.set_camera(eye, np.zeros(3), np.array([0.0, 0.0, 1.0]), far=20000.0)
    application.add_system(app, scene.world, scene)
    terrain = (
        spawn_flat_terrain(scene.world, storage)
        if flat
        else spawn_terrain(scene.world, anchor, storage)
    )
    reselect(scene, api.Terrain.create(scene.world, terrain))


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
    app = api.Application.create()
    try:
        view_terrain(app, anchor, storage, np.array(args.eye), flat=args.flat)
        app.run()
    finally:
        app.destroy()


if __name__ == "__main__":
    main()
