"""Command line for authoring Vernon assets.

``import`` copies sources into an authored asset root and writes their
manifest; the build cooks authored assets into runtime artifacts.
"""

from __future__ import annotations

import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

from engine.assets.authoring import AssetImportError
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
    ".exr": "texture",
    ".obj": "mesh",
    ".fbx": "mesh",
    ".gltf": "mesh",
    ".glb": "mesh",
}


def import_asset(
    request: TextureImport,
    asset_root: Path,
    destination: Path = Path(),
    force: bool = False,
    validate: bool = True,
) -> Path:
    """Dispatches on the source extensions; only textures import today."""
    for source in request.sources:
        extension = source.suffix.lower()
        if extension in UNIMPLEMENTED_EXTENSIONS:
            raise AssetImportError(
                f"Recognized {UNIMPLEMENTED_EXTENSIONS[extension]} extension "
                f"'{extension}', but its importer is not implemented yet."
            )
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
            "Import one texture. Cube faces are listed per cube in "
            "+X -X +Y -Y +Z -Z order; with --size each cube is one "
            "equirectangular source instead."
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
        help="Skip compiling the imported texture through libvcore.",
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
        )
    except AssetImportError as error:
        print(f"Import failed: {error}", file=sys.stderr)
        return 1
    print(manifest)
    return 0
