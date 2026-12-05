"""Import texture sources into an authored asset root.

The importer copies sources next to a schema-3 ``*.texture.json`` and checks
the result with the engine's own texture compiler through libvcore, so a
manifest that imports is one the build-time cook accepts.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass, replace
from pathlib import Path

from engine.assets.authoring import (
    AssetImportError,
    AuthoredWrites,
    destination_directory,
    json_bytes,
    validate_asset_id,
)

TEXTURE_MANIFEST_VERSION = 3
TEXTURE_MANIFEST_SUFFIX = ".texture.json"
DIMENSIONS = ("2d", "2d_array", "cube", "cube_array", "3d")
USAGES = ("color", "linear", "normal", "data", "hdr")
CUBE_FACE_NAMES = (
    "positive_x",
    "negative_x",
    "positive_y",
    "negative_y",
    "positive_z",
    "negative_z",
)
# Must match textureImageSource/textureLutSource in texture_asset.cpp.
IMAGE_EXTENSIONS = frozenset({".png", ".jpg", ".jpeg", ".bmp", ".hdr", ".exr"})
LUT_EXTENSION = ".cube"
HDR_EXTENSIONS = frozenset({".hdr", ".exr"})


@dataclass(frozen=True)
class TextureImport:
    """One texture to import; ``sources`` are interpreted by ``dimension``.

    2d takes one image. 2d_array takes one image per layer. 3d takes one
    image per slice, one atlas with ``tiles`` (columns, rows), or one ``.cube``
    LUT. cube and cube_array take six faces per cube in +X, -X, +Y, -Y, +Z, -Z
    order, or one equirectangular image per cube with ``size``.
    """

    sources: tuple[Path, ...]
    dimension: str | None = None
    usage: str | None = None
    asset_id: str | None = None
    size: int | None = None
    tiles: tuple[int, int] | None = None


@dataclass(frozen=True)
class TexturePlan:
    dimension: str
    usage: str
    # Manifest fields naming the sources, relative to the manifest.
    source_fields: dict
    # Destination file name of each source, in ``TextureImport.sources`` order.
    names: tuple[str, ...]


def infer_dimension(sources: Sequence[Path]) -> str:
    if len(sources) == 1:
        return "3d" if sources[0].suffix.lower() == LUT_EXTENSION else "2d"
    raise AssetImportError(
        "Several sources need --dimension (2d_array, cube, cube_array, or 3d)."
    )


def infer_usage(sources: Sequence[Path]) -> str:
    suffixes = {source.suffix.lower() for source in sources}
    if suffixes == {LUT_EXTENSION}:
        return "data"
    if suffixes <= HDR_EXTENSIONS:
        return "hdr"
    return "color"


def _check_sources(sources: Sequence[Path], dimension: str) -> None:
    for source in sources:
        if not source.is_file():
            raise AssetImportError(f"Source file does not exist: {source}")
        suffix = source.suffix.lower()
        if suffix == LUT_EXTENSION:
            if dimension != "3d" or len(sources) != 1:
                raise AssetImportError(
                    "A .cube LUT is the only source of a 3d texture."
                )
        elif suffix not in IMAGE_EXTENSIONS:
            raise AssetImportError(
                f"Unsupported texture source extension: {suffix or '<none>'}"
            )


def _distinct_names(sources: Sequence[Path]) -> tuple[str, ...]:
    names = tuple(source.name for source in sources)
    if len(set(names)) != len(names):
        raise AssetImportError(
            "Layer and slice sources must have distinct file names."
        )
    return names


def _plan_cubes(
    request: TextureImport, dimension: str
) -> tuple[dict, tuple[str, ...]]:
    sources = request.sources
    equirect = request.size is not None
    per_cube = 1 if equirect else len(CUBE_FACE_NAMES)
    if len(sources) % per_cube != 0:
        raise AssetImportError(
            "Cube faces come in sixes (+X -X +Y -Y +Z -Z); use --size for "
            "equirectangular sources."
        )
    cubes = len(sources) // per_cube
    if dimension == "cube" and cubes != 1:
        raise AssetImportError(
            "A cube texture takes six faces or one equirectangular source."
        )
    entries = []
    names = []
    for cube in range(cubes):
        prefix = "" if cubes == 1 else f"cube{cube}_"
        if equirect:
            name = f"{prefix}panorama{sources[cube].suffix.lower()}"
            entries.append({"source": name})
            names.append(name)
            continue
        faces = sources[cube * per_cube : (cube + 1) * per_cube]
        face_names = {
            face: f"{prefix}{face}{path.suffix.lower()}"
            for face, path in zip(CUBE_FACE_NAMES, faces, strict=True)
        }
        entries.append({"faces": face_names})
        names.extend(face_names.values())
    fields = dict(entries[0]) if dimension == "cube" else {"cubes": entries}
    if equirect:
        fields["size"] = request.size
    return fields, tuple(names)


def plan_texture(request: TextureImport) -> TexturePlan:
    sources = request.sources
    if not sources:
        raise AssetImportError("A texture import needs at least one source.")
    dimension = request.dimension or infer_dimension(sources)
    if dimension not in DIMENSIONS:
        raise AssetImportError(f"Unknown texture dimension {dimension!r}.")
    usage = request.usage or infer_usage(sources)
    if usage not in USAGES:
        raise AssetImportError(f"Unknown texture usage {usage!r}.")
    _check_sources(sources, dimension)
    cube_kind = dimension in ("cube", "cube_array")
    if request.size is not None and not cube_kind:
        raise AssetImportError("--size applies only to cube kinds.")
    if request.tiles is not None and dimension != "3d":
        raise AssetImportError("--tiles applies only to 3d textures.")

    if cube_kind:
        fields, names = _plan_cubes(request, dimension)
    elif dimension == "2d":
        if len(sources) != 1:
            raise AssetImportError("A 2d texture takes exactly one source.")
        fields, names = {"source": sources[0].name}, (sources[0].name,)
    elif dimension == "2d_array":
        names = _distinct_names(sources)
        fields = {"layers": list(names)}
    elif len(sources) > 1:
        names = _distinct_names(sources)
        fields = {"slices": list(names)}
    else:
        names = (sources[0].name,)
        fields = {"source": sources[0].name}
        if sources[0].suffix.lower() != LUT_EXTENSION:
            if request.tiles is None:
                raise AssetImportError(
                    "A single 3d image is an atlas and needs --tiles."
                )
            fields["tiles"] = list(request.tiles)
    return TexturePlan(dimension, usage, fields, names)


def texture_manifest(asset_id: str, plan: TexturePlan) -> dict:
    return {
        "schema_version": TEXTURE_MANIFEST_VERSION,
        "type": "texture",
        "id": asset_id,
        "dimension": plan.dimension,
        "usage": plan.usage,
        **plan.source_fields,
    }


def _libvcore():
    try:
        from engine.lib_loader import libvcore
    except ImportError as error:
        raise AssetImportError(
            "Vernon's libvcore Python module is unavailable. Build the "
            "'libvcore' target and activate the project virtual environment."
        ) from error
    return libvcore


def validate_texture(manifest_path: Path, asset_root: Path) -> str:
    try:
        return _libvcore().validate_texture_asset(
            str(manifest_path), str(asset_root)
        )
    except RuntimeError as error:
        raise AssetImportError(f"Texture validation failed: {error}") from error


def import_texture(
    request: TextureImport,
    asset_root: Path,
    destination: Path = Path(),
    force: bool = False,
    validate: bool = True,
) -> Path:
    """Copies the sources into ``asset_root / destination`` beside a new
    manifest and returns the manifest path. The id defaults to the
    destination plus the first source's stem."""
    request = replace(
        request, sources=tuple(source.resolve() for source in request.sources)
    )
    asset_root = asset_root.resolve()
    asset_root.mkdir(parents=True, exist_ok=True)
    directory = destination_directory(asset_root, destination)
    plan = plan_texture(request)
    asset_id = (
        request.asset_id
        or (
            directory.relative_to(asset_root) / request.sources[0].stem
        ).as_posix()
    )
    validate_asset_id(asset_id)
    manifest_path = directory / (
        asset_id.rsplit("/", maxsplit=1)[-1] + TEXTURE_MANIFEST_SUFFIX
    )

    try:
        with AuthoredWrites(force) as writes:
            for source, name in zip(request.sources, plan.names, strict=True):
                writes.write(directory / name, source.read_bytes())
            writes.write(
                manifest_path, json_bytes(texture_manifest(asset_id, plan))
            )
            if validate:
                validate_texture(manifest_path, asset_root)
    except OSError as error:
        raise AssetImportError(f"Texture import failed: {error}") from error
    return manifest_path
