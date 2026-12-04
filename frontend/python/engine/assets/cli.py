"""Command line for authoring and cooking Vernon assets.

``import`` copies sources into an authored asset root and writes their
manifest; ``cook-model`` parses authoring 3D formats directly into
``libvcore.ImportedScene`` and cooks ``.cooked.vprefab`` + part artifacts.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from engine.assets.authoring import AssetImportError
from engine.assets.models import (
    MODEL_EXTENSIONS,
    ModelImport,
    cook_model,
    import_model,
)
from engine.assets.robots import cook_robot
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
    request: TextureImport | ModelImport,
    asset_root: Path,
    destination: Path = Path(),
    force: bool = False,
    validate: bool = True,
) -> Path:
    """Dispatches on the source extensions to texture or model importers."""
    if isinstance(request, ModelImport):
        return import_model(request, asset_root, destination, force, validate)

    if not request.sources:
        raise AssetImportError("An import needs at least one source.")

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
        return import_model(
            ModelImport(
                source=request.sources[0],
                asset_id=request.asset_id,
            ),
            asset_root,
            destination,
            force,
            validate,
        )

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
            "Import one texture or native 3D model (.gltf, .glb, .obj). "
            "Cube faces are listed per cube in +X -X +Y -Y +Z -Z order; "
            "with --size each cube is one equirectangular source instead. "
            "For authoring 3D formats (.stl, .ply, etc.), use cook-model."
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
        "--no-validate",
        action="store_true",
        help="Skip validating the imported asset through libvcore.",
    )

    cooking = commands.add_parser(
        "cook-model",
        help=(
            "Cook an authoring 3D model (.fbx, .dae, .stl, .ply, .3ds, etc.) "
            "directly through libvcore.ImportedScene into .cooked.vprefab + part "
            "artifacts."
        ),
    )
    cooking.add_argument("source", type=Path)
    cooking.add_argument(
        "--id",
        dest="asset_id",
        required=True,
        help="Logical asset id (e.g. models/part).",
    )
    cooking.add_argument("--output-root", type=Path, required=True)
    cooking.add_argument(
        "--material-root",
        dest="material_roots",
        type=Path,
        action="append",
        required=True,
        help="Asset root containing built-in materials (repeatable).",
    )
    cooking_robot = commands.add_parser(
        "cook-robot",
        help=(
            "Cook a URDF (.urdf), MJCF (.xml), or *.robot.json manifest "
            "directly into .cooked.vprefab + skeleton, bodies, colliders, meshes, "
            "and motors (supports .stl/.dae/.fbx/.obj/.gltf link meshes)."
        ),
    )
    cooking_robot.add_argument("source", type=Path)
    cooking_robot.add_argument(
        "--id",
        dest="asset_id",
        help="Logical asset id (required for raw .urdf/.xml; overrides "
        "manifest id for *.robot.json).",
    )
    cooking_robot.add_argument("--output-root", type=Path, required=True)
    cooking_robot.add_argument(
        "--material-root",
        dest="material_roots",
        type=Path,
        action="append",
        required=True,
        help="Asset root containing built-in materials (repeatable).",
    )
    cooking_robot.add_argument(
        "--base",
        choices=("free", "fixed"),
        help="URDF base attachment override ('free' or 'fixed').",
    )
    cooking_robot.add_argument(
        "--collision-from-visuals",
        action="store_true",
        help="URDF only: generate collisions from visuals for links without "
        "collisions.",
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    arguments = _parser().parse_args(argv)
    if arguments.command == "cook-model":
        try:
            result = cook_model(
                arguments.source,
                output_root=arguments.output_root,
                asset_id=arguments.asset_id,
                material_roots=arguments.material_roots,
            )
        except AssetImportError as error:
            print(f"Cook failed: {error}", file=sys.stderr)
            return 1
        print(result.prefab_path)
        return 0

    if arguments.command == "cook-robot":
        try:
            result = cook_robot(
                arguments.source,
                output_root=arguments.output_root,
                material_roots=arguments.material_roots,
                asset_id=arguments.asset_id,
                base=arguments.base,
                collision_from_visuals=arguments.collision_from_visuals,
            )
        except AssetImportError as error:
            print(f"Cook failed: {error}", file=sys.stderr)
            return 1
        print(result.prefab_path)
        return 0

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
        )
    except AssetImportError as error:
        print(f"Import failed: {error}", file=sys.stderr)
        return 1
    print(manifest)
    return 0
