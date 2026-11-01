"""Renders the baked terrain from a few eyes and writes each view to a PNG,
to judge the scene's look without driving the viewer by hand."""

import argparse
import json
from pathlib import Path

import numpy as np
from engine import api
from engine.location.osm_gis import GlobalPosition

from terrain_viewer import TerrainViewer

# Eyes in meters east, north and up of the anchor, each looking at a focus.
VIEWS = {
    "overview": ((0.0, -200.0, 120.0), (0.0, 0.0, 0.0)),
    "street": ((10.0, -40.0, 6.0), (0.0, 0.0, 2.0)),
    "low": ((-30.0, -25.0, 2.5), (0.0, 0.0, 1.5)),
    # Faces the row --kit stands its models in.
    "kit": ((0.0, -16.0, 3.5), (0.0, 0.0, 3.0)),
}
KIT_DIR = (
    Path(__file__).resolve().parent / "assets" / "props" / "meshes" / "kit"
)
KIT_SPACING = 9.0
# glTF's +Y up to the world's +Z, its front (+Z) toward the camera (-Y), as
# PlanetActor poses a site.
GLTF_TO_WORLD = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]])


def place_kit(
    app: TerrainViewer, names: list[str], leaf_tint: list[float] | None
) -> None:
    """Stands each kit model on the ground along the kit view's row."""
    world = app._scene.world
    for i, name in enumerate(names):
        east = (i - (len(names) - 1) * 0.5) * KIT_SPACING
        ground = api.terrain_ground_height(app._terrain, east, 0.0)
        site = api.spawn_part(
            world,
            name,
            api.Entity(),
            api.Transform(
                kind=api.TransformKind.rigid,
                rotation=GLTF_TO_WORLD.ravel().tolist(),
                uniform_scale=0.0,
                scale=[0.0, 0.0, 0.0],
                linear=[0.0] * 9,
                translation=[east, 0.0, ground],
            ),
        )
        instance = api.import_model(world, str(KIT_DIR / f"{name}.glb"), site)
        if leaf_tint is not None:
            tint_leaves(world, instance, name, leaf_tint)


def tint_leaves(
    world: api.World, instance: api.Entity, name: str, srgb: list[float]
) -> None:
    """Recolors a kit tree's leaves material, if it has one."""
    path = f"{name}/leaves/leaves:material0"
    material = api.prefab_part(world, instance, path)
    if not api.entity_alive(world, material):
        return
    c = np.asarray(srgb)
    linear = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    params = {"params": {"base_color": [*linear.tolist(), 1.0]}}
    api.material_override(world, material, json.dumps(params))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=Path("screenshots"))
    parser.add_argument(
        "--views", nargs="*", default=["overview", "street", "low"]
    )
    parser.add_argument(
        "--kit",
        nargs="*",
        default=[],
        help="kit models to stand in a row before the kit view",
    )
    parser.add_argument(
        "--leaf-tint",
        type=float,
        nargs=3,
        metavar=("R", "G", "B"),
        help="sRGB color the kit trees' leaves are recolored to",
    )
    parser.add_argument(
        "--frames",
        type=int,
        default=240,
        help="frames each view runs before its capture, to stream its tiles",
    )
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)

    from planet_walker import BAKED_LATITUDE, BAKED_LONGITUDE, TERRAIN_DATA

    anchor = GlobalPosition(BAKED_LATITUDE, BAKED_LONGITUDE, 0.0)
    first_eye = np.array(VIEWS[args.views[0]][0])
    with TerrainViewer(anchor, TERRAIN_DATA, first_eye) as app:
        scene = app._scene
        placed = False
        for name in args.views:
            eye, focus = (np.array(point) for point in VIEWS[name])
            scene.set_camera(eye, focus, np.array([0.0, 0.0, 1.0]), far=20000.0)
            for frame in range(args.frames):
                # The ground is known once the tiles under the row stream in.
                if not placed and args.kit and frame == args.frames // 2:
                    place_kit(app, args.kit, args.leaf_tint)
                    placed = True
                api.terrain_update(
                    app._terrain,
                    scene.camera,
                    api.viewport_extent(scene.viewport),
                )
                app.update()
            path = args.out / f"{name}.png"
            api.viewport_capture(scene.viewport, str(path))
            print(f"wrote {path}")


if __name__ == "__main__":
    main()
