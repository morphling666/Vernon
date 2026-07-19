import argparse
import json
import sys
import tempfile
from pathlib import Path

TEXTURE_EXTENSIONS = {".png", ".jpg", ".jpeg"}
CUBEMAP_FACE_NAMES = (
    "positive_x",
    "negative_x",
    "positive_y",
    "negative_y",
    "positive_z",
    "negative_z",
)
KNOWN_UNIMPLEMENTED_EXTENSIONS = {
    ".bmp": "texture",
    ".tga": "texture",
    ".hdr": "texture",
    ".obj": "mesh",
    ".fbx": "mesh",
    ".gltf": "mesh",
    ".glb": "mesh",
}


class AssetImportError(RuntimeError):
    pass


def _within(path: Path, root: Path) -> bool:
    try:
        path.resolve().relative_to(root.resolve())
    except ValueError:
        return False
    return True


def _atomic_write(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.NamedTemporaryFile(
        dir=path.parent, prefix=f".{path.name}.", delete=False
    ) as temporary:
        temporary.write(data)
        temporary_path = Path(temporary.name)
    temporary_path.replace(path)


def _write_with_conflict_check(path: Path, data: bytes, force: bool) -> bool:
    if path.exists():
        if path.read_bytes() == data:
            return False
        if not force:
            raise AssetImportError(
                f"Destination differs from imported asset: {path}. "
                "Use --force to replace it."
            )
    _atomic_write(path, data)
    return True


def _default_asset_id(source_destination: Path, asset_root: Path) -> str:
    relative = source_destination.relative_to(asset_root).with_suffix("")
    return relative.as_posix()


def _validate_asset_id(asset_id: str) -> None:
    if (
        not asset_id
        or asset_id.startswith("/")
        or "\\" in asset_id
        or any(part in {"", ".", ".."} for part in asset_id.split("/"))
    ):
        raise AssetImportError(
            "Asset ID must be a non-empty normalized logical path."
        )


def _cook_texture(manifest_path: Path, asset_root: Path) -> Path:
    try:
        from engine.lib_loader import libvcore
    except ImportError as error:
        raise AssetImportError(
            "Vernon's libvcore Python module is unavailable. Build the 'lib' "
            "target and activate the project virtual environment."
        ) from error
    try:
        return Path(
            libvcore.cook_texture_asset(str(manifest_path), str(asset_root))
        )
    except RuntimeError as error:
        raise AssetImportError(f"Texture cooker failed: {error}") from error


def _cook_cubemap(manifest_path: Path, asset_root: Path) -> Path:
    try:
        from engine.lib_loader import libvcore
    except ImportError as error:
        raise AssetImportError(
            "Vernon's libvcore Python module is unavailable. Build the 'lib' "
            "target and activate the project virtual environment."
        ) from error
    try:
        return Path(
            libvcore.cook_cubemap_asset(str(manifest_path), str(asset_root))
        )
    except RuntimeError as error:
        raise AssetImportError(f"CubeMap cooker failed: {error}") from error


def _texture_manifest(asset_id: str, source_name: str) -> bytes:
    manifest = {
        "schema_version": 1,
        "type": "texture",
        "id": asset_id,
        "source": source_name,
        "streaming": "auto",
        "import": {
            "color_space": "srgb",
            "flip_y": False,
            "generate_mips": True,
        },
        "sampler": {
            "wrap_s": "repeat",
            "wrap_t": "repeat",
            "min_filter": "linear_mipmap_linear",
            "mag_filter": "linear",
        },
    }
    return (json.dumps(manifest, indent=2, ensure_ascii=False) + "\n").encode()


def _cubemap_manifest(asset_id: str, source_names: dict[str, str]) -> bytes:
    manifest = {
        "schema_version": 1,
        "type": "cubemap",
        "id": asset_id,
        "sources": source_names,
        "streaming": "resident",
        "import": {
            "color_space": "srgb",
            "generate_mips": True,
        },
        "sampler": {
            "wrap_s": "clamp_to_edge",
            "wrap_t": "clamp_to_edge",
            "wrap_r": "clamp_to_edge",
            "min_filter": "linear_mipmap_linear",
            "mag_filter": "linear",
        },
    }
    return (json.dumps(manifest, indent=2, ensure_ascii=False) + "\n").encode()


def import_texture(
    source: Path,
    asset_root: Path,
    destination: Path,
    asset_id: str | None,
    force: bool,
    no_cook: bool,
) -> Path:
    destination_directory = (asset_root / destination).resolve()
    if not _within(destination_directory, asset_root):
        raise AssetImportError("Destination escapes the asset root.")
    source_destination = destination_directory / source.name
    manifest_path = destination_directory / f"{source.stem}.texture.json"
    resolved_id = asset_id or _default_asset_id(source_destination, asset_root)
    _validate_asset_id(resolved_id)

    source_bytes = source.read_bytes()
    manifest_bytes = _texture_manifest(resolved_id, source_destination.name)
    previous_source = (
        source_destination.read_bytes() if source_destination.exists() else None
    )
    previous_manifest = (
        manifest_path.read_bytes() if manifest_path.exists() else None
    )
    try:
        _write_with_conflict_check(source_destination, source_bytes, force)
        _write_with_conflict_check(manifest_path, manifest_bytes, force)
        if not no_cook:
            _cook_texture(manifest_path, asset_root)
    except (OSError, AssetImportError) as error:
        if previous_source is None:
            source_destination.unlink(missing_ok=True)
        else:
            _atomic_write(source_destination, previous_source)
        if previous_manifest is None:
            manifest_path.unlink(missing_ok=True)
        else:
            _atomic_write(manifest_path, previous_manifest)
        if isinstance(error, AssetImportError):
            raise
        raise AssetImportError(f"Texture import failed: {error}") from error
    return manifest_path


def import_cubemap(
    sources: dict[str, Path],
    asset_root: Path,
    destination: Path = Path(),
    asset_id: str | None = None,
    force: bool = False,
    no_cook: bool = False,
) -> Path:
    if set(sources) != set(CUBEMAP_FACE_NAMES):
        raise AssetImportError(
            "CubeMap requires exactly positive_x, negative_x, positive_y, "
            "negative_y, positive_z, and negative_z faces."
        )
    asset_root = asset_root.resolve()
    asset_root.mkdir(parents=True, exist_ok=True)
    if destination.is_absolute() or ".." in destination.parts:
        raise AssetImportError(
            "Destination must be relative to the asset root."
        )
    destination_directory = (asset_root / destination).resolve()
    if not _within(destination_directory, asset_root):
        raise AssetImportError("Destination escapes the asset root.")

    resolved_sources = {face: path.resolve() for face, path in sources.items()}
    for face, source in resolved_sources.items():
        if not source.is_file():
            raise AssetImportError(
                f"CubeMap {face} source does not exist: {source}"
            )
        if source.suffix.lower() not in TEXTURE_EXTENSIONS:
            raise AssetImportError(
                f"Unsupported CubeMap {face} extension: "
                f"{source.suffix or '<none>'}"
            )

    resolved_id = (
        asset_id
        or (destination / resolved_sources["positive_x"].stem).as_posix()
    )
    _validate_asset_id(resolved_id)
    manifest_path = destination_directory / (
        f"{resolved_id.rsplit('/', maxsplit=1)[-1]}.cubemap.json"
    )
    destinations = {
        face: destination_directory / f"{face}{source.suffix.lower()}"
        for face, source in resolved_sources.items()
    }
    manifest_bytes = _cubemap_manifest(
        resolved_id,
        {face: path.name for face, path in destinations.items()},
    )
    previous = {
        path: path.read_bytes() if path.exists() else None
        for path in (*destinations.values(), manifest_path)
    }
    try:
        for face, source in resolved_sources.items():
            _write_with_conflict_check(
                destinations[face], source.read_bytes(), force
            )
        _write_with_conflict_check(manifest_path, manifest_bytes, force)
        if not no_cook:
            _cook_cubemap(manifest_path, asset_root)
    except (OSError, AssetImportError) as error:
        for path, original in previous.items():
            if original is None:
                path.unlink(missing_ok=True)
            else:
                _atomic_write(path, original)
        if isinstance(error, AssetImportError):
            raise
        raise AssetImportError(f"CubeMap import failed: {error}") from error
    return manifest_path


def import_asset(
    source: Path,
    asset_root: Path,
    destination: Path = Path(),
    asset_id: str | None = None,
    force: bool = False,
    no_cook: bool = False,
) -> Path:
    source = source.resolve()
    asset_root = asset_root.resolve()
    if not source.is_file():
        raise AssetImportError(f"Source file does not exist: {source}")
    asset_root.mkdir(parents=True, exist_ok=True)
    if destination.is_absolute() or ".." in destination.parts:
        raise AssetImportError(
            "Destination must be relative to the asset root."
        )

    extension = source.suffix.lower()
    if extension in TEXTURE_EXTENSIONS:
        return import_texture(
            source,
            asset_root,
            destination,
            asset_id,
            force,
            no_cook,
        )
    if extension in KNOWN_UNIMPLEMENTED_EXTENSIONS:
        asset_type = KNOWN_UNIMPLEMENTED_EXTENSIONS[extension]
        raise AssetImportError(
            f"Recognized {asset_type} extension '{extension}', "
            "but its importer "
            "is not implemented yet."
        )
    raise AssetImportError(
        f"Unsupported asset extension: {extension or '<none>'}"
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Import a source file into Vernon assets."
    )
    parser.add_argument("source", type=Path, nargs="?")
    parser.add_argument(
        "--cubemap",
        type=Path,
        nargs=6,
        metavar=("PX", "NX", "PY", "NY", "PZ", "NZ"),
        help="Import six CubeMap faces in +X -X +Y -Y +Z -Z order.",
    )
    parser.add_argument("--asset-root", type=Path, required=True)
    parser.add_argument("--destination", type=Path, default=Path())
    parser.add_argument("--id", dest="asset_id")
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--no-cook", action="store_true")
    arguments = parser.parse_args()

    try:
        if arguments.cubemap:
            if arguments.source is not None:
                parser.error("source and --cubemap are mutually exclusive")
            manifest = import_cubemap(
                dict(zip(CUBEMAP_FACE_NAMES, arguments.cubemap, strict=True)),
                arguments.asset_root,
                arguments.destination,
                arguments.asset_id,
                arguments.force,
                arguments.no_cook,
            )
        else:
            if arguments.source is None:
                parser.error("source is required unless --cubemap is used")
            manifest = import_asset(
                arguments.source,
                arguments.asset_root,
                arguments.destination,
                arguments.asset_id,
                arguments.force,
                arguments.no_cook,
            )
    except AssetImportError as error:
        print(f"Import failed: {error}", file=sys.stderr)
        return 1
    print(manifest)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
