"""Cook URDF, MJCF, and ``*.robot.json`` robot descriptions via ``libvcore``.

C++ ``VernonRobotics`` parses the URDF (``.urdf``) or MJCF (``.xml``) physics
and articulation model, while Python supplies ``libvcore.ImportedScene`` for
any non-native link meshes (``.stl``, ``.dae``, ``.ply``, ``.fbx``, etc. via
``numpy`` / ``assimp-py``). Both native (``.obj``/``.gltf``/``.glb``) and
authoring meshes flow through C++ ``splitRobot`` and ``CookWriter`` into
``<id>.vprefab`` + skeleton, bodies, colliders, meshes, materials, and motors.
"""

from __future__ import annotations

import hashlib
import json
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from engine.assets.authoring import AssetImportError, validate_asset_id
from engine.assets.models import (
    AUTHORING_MODEL_EXTENSIONS,
    build_imported_scene_from_file,
)

ROBOT_MANIFEST_SUFFIX = ".robot.json"
ROBOT_SOURCE_EXTENSIONS = frozenset({".urdf", ".xml"})


@dataclass(frozen=True)
class CookedRobotResult:
    asset_id: str
    prefab_path: Path
    outputs: tuple[Path, ...]


def _load_libvcore():
    from engine import libvcore

    return libvcore


def _is_robot_manifest(path: Path) -> bool:
    return path.name.lower().endswith(ROBOT_MANIFEST_SUFFIX)


def _robot_hash64(source: Path, referenced_files: Sequence[Path]) -> int:
    hasher = hashlib.blake2b(digest_size=8)
    for file_path in (source, *referenced_files):
        if file_path.is_file():
            hasher.update(file_path.name.encode("utf-8"))
            hasher.update(b"\x00")
            hasher.update(file_path.read_bytes())
            hasher.update(b"\x00")
    return int.from_bytes(hasher.digest(), byteorder="little", signed=False)


def cook_robot(
    source: Path,
    *,
    output_root: Path,
    material_roots: Sequence[Path],
    asset_id: str | None = None,
    base: str | None = None,
    collision_from_visuals: bool = False,
) -> CookedRobotResult:
    """Cook a URDF (``.urdf``), MJCF (``.xml``), or ``*.robot.json`` manifest
    directly into ``<asset_id>.vprefab`` and its physics/render part artifacts.

    Referenced ``.stl`` / ``.dae`` / ``.ply`` / ``.fbx`` link meshes are parsed
    in Python into ``libvcore.ImportedScene`` and handed directly to C++
    ``splitRobot`` (covering both visual geometry and collision convex hulls).
    """
    source = source.resolve()
    if not source.is_file():
        raise AssetImportError(f"Robot source does not exist: {source}")

    is_manifest = _is_robot_manifest(source)
    if not is_manifest and source.suffix.lower() not in ROBOT_SOURCE_EXTENSIONS:
        raise AssetImportError(
            f"Unsupported robot source '{source.name}'; expected .urdf, "
            f".xml (MJCF), or *{ROBOT_MANIFEST_SUFFIX}."
        )
    if not material_roots:
        raise AssetImportError(
            "cook_robot requires at least one material_root containing "
            "built-in lit materials."
        )
    if base is not None and base not in {"free", "fixed"}:
        raise AssetImportError("Robot base must be 'free' or 'fixed'.")

    resolved_id = asset_id
    if resolved_id is None:
        if is_manifest:
            try:
                manifest_data = json.loads(source.read_text(encoding="utf-8"))
            except Exception as exc:
                raise AssetImportError(
                    f"Cannot read robot manifest '{source.name}': {exc}"
                ) from exc
            resolved_id = manifest_data.get("id")
        if not isinstance(resolved_id, str) or not resolved_id:
            raise AssetImportError(
                "cook_robot requires asset_id for raw .urdf/.xml sources."
            )
    validate_asset_id(resolved_id)

    libvcore = _load_libvcore()
    try:
        ref_strings = libvcore.robot_referenced_files(str(source))
    except Exception as exc:
        raise AssetImportError(
            f"Failed to read robot '{source.name}': {exc}"
        ) from exc

    referenced_paths = [Path(p).resolve() for p in ref_strings]
    mesh_scenes: dict[str, object] = {}
    for ref_path in referenced_paths:
        if ref_path.suffix.lower() in AUTHORING_MODEL_EXTENSIONS:
            mesh_scenes[str(ref_path)] = build_imported_scene_from_file(
                ref_path
            )

    out_root = output_root.resolve()
    mat_roots = [str(Path(r).resolve()) for r in material_roots]
    content_hash = _robot_hash64(source, referenced_paths)

    try:
        rel_outputs = libvcore.cook_robot(
            str(source),
            resolved_id,
            str(out_root),
            mat_roots,
            mesh_scenes,
            base or "",
            bool(collision_from_visuals),
            int(content_hash),
        )
    except Exception as exc:
        raise AssetImportError(
            f"Cooking robot '{resolved_id}' failed: {exc}"
        ) from exc

    outputs = tuple((out_root / rel).resolve() for rel in rel_outputs)
    prefab_path = (out_root / f"{resolved_id}.vprefab").resolve()
    return CookedRobotResult(
        asset_id=resolved_id,
        prefab_path=prefab_path,
        outputs=outputs,
    )
