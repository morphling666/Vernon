"""Import URDF, MJCF, and ``*.robot.json`` robot descriptions as Layer 2
assets via ``libvcore`` (``specs/assets/design.md``, "Import").

C++ ``VernonRobotics`` reads the URDF (``.urdf``) or MJCF (``.xml``) and
writes a new folder: a prefab with the robot's colliders and bodies inline,
its meshes, skeleton, physics materials and motors, and the meshes mesh
collisions are cut from. Python supplies ``libvcore.ImportedScene`` for link
meshes C++ does not read (``.stl``, ``.dae``, ``.ply``, ``.fbx``, etc. via
``numpy`` / ``assimp-py``).
"""

from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from engine.assets.authoring import AssetImportError, validate_asset_id
from engine.assets.models import (
    AUTHORING_MODEL_EXTENSIONS,
    BUILTIN_ASSET_ROOT,
    PREFAB_SUFFIX,
    build_imported_scene_from_file,
)

ROBOT_MANIFEST_SUFFIX = ".robot.json"
ROBOT_SOURCE_EXTENSIONS = frozenset({".urdf", ".xml"})


@dataclass(frozen=True)
class ImportedRobotResult:
    asset_id: str
    folder: Path
    prefab_path: Path
    files: tuple[Path, ...]


def _load_libvcore():
    from engine import libvcore

    return libvcore


def _is_robot_manifest(path: Path) -> bool:
    return path.name.lower().endswith(ROBOT_MANIFEST_SUFFIX)


def is_robot_source(path: Path) -> bool:
    """Whether ``path`` is a robot description the importer reads."""
    return (
        _is_robot_manifest(path)
        or path.suffix.lower() in ROBOT_SOURCE_EXTENSIONS
    )


def manifest_id(source: Path) -> str | None:
    """The id a ``*.robot.json`` manifest gives, if ``source`` is one."""
    if not _is_robot_manifest(source):
        return None
    try:
        value = json.loads(source.read_text(encoding="utf-8")).get("id")
    except Exception as exc:
        raise AssetImportError(
            f"Cannot read robot manifest '{source.name}': {exc}"
        ) from exc
    return value if isinstance(value, str) and value else None


def import_robot(
    source: Path,
    *,
    folder: Path,
    asset_id: str | None = None,
    material_roots: Sequence[Path] = (BUILTIN_ASSET_ROOT,),
    base: str | None = None,
    collision_from_visuals: bool = False,
    replace: bool = False,
) -> ImportedRobotResult:
    """Import a URDF (``.urdf``), MJCF (``.xml``), or ``*.robot.json``
    manifest as the Layer 2 assets of ``asset_id`` (a manifest's own id by
    default) in the new folder ``folder``.

    Link meshes in formats C++ does not read are parsed here into
    ``libvcore.ImportedScene`` and handed to C++ with the description.
    ``replace`` deletes an existing folder.
    """
    source = source.resolve()
    if not source.is_file():
        raise AssetImportError(f"Robot source does not exist: {source}")
    if not is_robot_source(source):
        raise AssetImportError(
            f"Unsupported robot source '{source.name}'; expected .urdf, "
            f".xml (MJCF), or *{ROBOT_MANIFEST_SUFFIX}."
        )
    if base is not None and base not in {"free", "fixed"}:
        raise AssetImportError("Robot base must be 'free' or 'fixed'.")
    resolved_id = asset_id or manifest_id(source)
    if not resolved_id:
        raise AssetImportError(
            "import_robot requires asset_id for raw .urdf/.xml sources."
        )
    validate_asset_id(resolved_id)

    libvcore = _load_libvcore()
    try:
        referenced = libvcore.robot_referenced_files(str(source))
    except Exception as exc:
        raise AssetImportError(
            f"Failed to read robot '{source.name}': {exc}"
        ) from exc
    mesh_scenes: dict[str, object] = {}
    for reference in (Path(p).resolve() for p in referenced):
        if reference.suffix.lower() in AUTHORING_MODEL_EXTENSIONS:
            mesh_scenes[str(reference)] = build_imported_scene_from_file(
                reference
            )

    folder = folder.resolve()
    try:
        files = libvcore.import_robot(
            str(source),
            resolved_id,
            str(folder),
            [str(Path(root).resolve()) for root in material_roots],
            mesh_scenes,
            base or "",
            bool(collision_from_visuals),
            replace,
        )
    except Exception as exc:
        raise AssetImportError(
            f"Importing robot '{resolved_id}' failed: {exc}"
        ) from exc
    leaf = resolved_id.rsplit("/", 1)[-1]
    return ImportedRobotResult(
        asset_id=resolved_id,
        folder=folder,
        prefab_path=folder / f"{leaf}{PREFAB_SUFFIX}",
        files=tuple(folder / file for file in files),
    )
