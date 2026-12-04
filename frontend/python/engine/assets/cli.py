"""Command line for authoring and cooking Vernon assets.

``import`` turns sources into Layer 2 assets under an asset root: a texture
into its manifest beside a copy of its images, a model into a new folder of
a prefab and its parts (``specs/assets/design.md``, "Import").
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from engine.assets.authoring import (
    AssetImportError,
    destination_directory,
    validate_asset_id,
)
from engine.assets.models import MODEL_EXTENSIONS, import_model
from engine.assets.robots import import_robot, is_robot_source, manifest_id
from engine.assets.textures import (
    DIMENSIONS,
    IMAGE_EXTENSIONS,
    LUT_EXTENSION,
    USAGES,
    TextureImport,
    import_texture,
)

UNIMPLEMENTED_EXTENSIONS = {
    ".tga": "texture",
}


def import_asset(
    request: TextureImport,
    asset_root: Path,
    destination: Path = Path(),
    force: bool = False,
    validate: bool = True,
    base: str | None = None,
    collision_from_visuals: bool = False,
) -> Path:
    """Dispatches on the source extensions to texture, model or robot
    importers.

    A model is imported into the folder ``destination`` names under
    ``asset_root``, or ``<asset_root>/<source stem>`` without one; its id
    defaults to that folder's path below the root. ``force`` replaces an
    existing folder, and a model import always validates. A robot
    (``.urdf``, ``.xml`` or ``*.robot.json``) is imported likewise, its id
    defaulting to a manifest's; ``base`` and ``collision_from_visuals`` apply
    to robots only.
    """
    if not request.sources:
        raise AssetImportError("An import needs at least one source.")

    if len(request.sources) == 1 and is_robot_source(request.sources[0]):
        source = request.sources[0]
        asset_root = asset_root.resolve()
        stem = source.name.split(".", 1)[0]
        folder = (
            destination_directory(asset_root, destination)
            if destination != Path()
            else asset_root / stem
        )
        asset_id = (
            request.asset_id
            or manifest_id(source)
            or folder.relative_to(asset_root).as_posix()
        )
        return import_robot(
            source,
            folder=folder,
            asset_id=asset_id,
            base=base,
            collision_from_visuals=collision_from_visuals,
            replace=force,
        ).prefab_path
    if base is not None or collision_from_visuals:
        raise AssetImportError(
            "--base and --collision-from-visuals apply to robot imports only."
        )

    extensions = {source.suffix.lower() for source in request.sources}
    for extension in extensions:
        if extension in UNIMPLEMENTED_EXTENSIONS:
            raise AssetImportError(
                f"Recognized {UNIMPLEMENTED_EXTENSIONS[extension]} extension "
                f"'{extension}', but its importer is not implemented yet."
            )

    if all(extension in MODEL_EXTENSIONS for extension in extensions):
        if len(request.sources) != 1:
            raise AssetImportError("A model import takes exactly one source.")
        if any(
            value is not None
            for value in (
                request.dimension,
                request.usage,
                request.size,
                request.tiles,
            )
        ):
            raise AssetImportError(
                "Texture options (--dimension, --usage, --size, --tiles) "
                "do not apply to model imports."
            )
        source = request.sources[0]
        asset_root = asset_root.resolve()
        folder = (
            destination_directory(asset_root, destination)
            if destination != Path()
            else asset_root / source.stem
        )
        asset_id = request.asset_id or folder.relative_to(asset_root).as_posix()
        validate_asset_id(asset_id)
        return import_model(
            source, folder=folder, asset_id=asset_id, replace=force
        ).prefab_path

    for extension in extensions:
        if extension not in IMAGE_EXTENSIONS and extension != LUT_EXTENSION:
            raise AssetImportError(
                f"Unsupported asset extension: {extension or '<none>'}"
            )
    return import_texture(request, asset_root, destination, force, validate)


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="python -m engine.assets", description=__doc__
    )
    commands = parser.add_subparsers(dest="command", required=True)

    importing = commands.add_parser(
        "import",
        help="Import sources as one authored asset.",
        description=(
            "Import one texture, or one 3D model (.gltf, .glb, .obj, .fbx, "
            ".dae, .stl, .ply, ...) into a new folder of Layer 2 assets. "
            "Cube faces are listed per cube in +X -X +Y -Y +Z -Z order; "
            "with --size each cube is one equirectangular source instead."
        ),
    )
    importing.add_argument("sources", type=Path, nargs="+")
    importing.add_argument("--asset-root", type=Path, required=True)
    importing.add_argument("--destination", type=Path, default=Path())
    importing.add_argument("--id", dest="asset_id")
    importing.add_argument("--dimension", choices=DIMENSIONS)
    importing.add_argument("--usage", choices=USAGES)
    importing.add_argument(
        "--size",
        type=int,
        help="Face size of cube kinds projected from equirectangular sources.",
    )
    importing.add_argument(
        "--tiles",
        type=int,
        nargs=2,
        metavar=("COLUMNS", "ROWS"),
        help="Slice grid of a 3d texture authored as one atlas image.",
    )
    importing.add_argument("--force", action="store_true")
    importing.add_argument(
        "--base",
        choices=("free", "fixed"),
        help="URDF only: how root links attach to what the robot spawns under.",
    )
    importing.add_argument(
        "--collision-from-visuals",
        action="store_true",
        help="URDF only: links without collisions collide with their visuals.",
    )
    importing.add_argument(
        "--no-validate",
        action="store_true",
        help="Skip validating the imported asset through libvcore.",
    )

    return parser


def main(argv: Sequence[str] | None = None) -> int:
    arguments = _parser().parse_args(argv)
    request = TextureImport(
        sources=tuple(arguments.sources),
        dimension=arguments.dimension,
        usage=arguments.usage,
        asset_id=arguments.asset_id,
        size=arguments.size,
        tiles=tuple(arguments.tiles) if arguments.tiles else None,
    )
    try:
        manifest = import_asset(
            request,
            arguments.asset_root,
            arguments.destination,
            arguments.force,
            not arguments.no_validate,
            arguments.base,
            arguments.collision_from_visuals,
        )
    except AssetImportError as error:
        print(f"Import failed: {error}", file=sys.stderr)
        return 1
    print(manifest)
    return 0
