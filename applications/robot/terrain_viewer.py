"""Draws the terrain the server baked around a GPS anchor."""

import argparse
from pathlib import Path

import numpy as np
from engine.application import Application
from engine.location.local_frame import EARTH_RADIUS_M
from engine.location.osm_gis import GlobalPosition
from engine.scene.planet import Planet, PlanetActor
from engine.scene.scene import SceneSystem

# Where server_app.py bakes its planet, with its lod count and resolution.
TERRAIN_DATA = Path(__file__).resolve().parent / "terrain_data"
LOD_NUM = 17
RESOLUTION_POWER = 8


class TerrainViewer(Application):
    def __init__(
        self, anchor: GlobalPosition, storage: Path, eye: np.ndarray
    ) -> None:
        super().__init__()
        self.add_ui("TerrainViewer")
        self._scene = SceneSystem(self._ui)
        # The scene is in the anchor's east-north-up frame, so +z is up.
        self._scene.add_camera(
            eye, np.zeros(3), np.array([0.0, 0.0, 1.0]), far=20000.0
        )
        self.add_system(self._scene)
        self._planet = Planet(
            EARTH_RADIUS_M, LOD_NUM, RESOLUTION_POWER, str(storage)
        )
        self._actor = PlanetActor(self._planet, self._scene)
        self._actor.update(anchor)
        print(f"drawing {self._actor.tile_count} tiles")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lat", type=float, required=True)
    parser.add_argument("--lon", type=float, required=True)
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
