"""Cook the material Programs that a set of material assets needs.

One bundle per (context, surface type) with a variant per geometry kind, plus
the geometry-only depth and shadow bundles the passes own. See
specs/render/design.md, "Cook partitioning".

The cooked Program reflection is the only parameter schema, so this module
validates the material schema and the surface identity, never parameters.
"""

from __future__ import annotations

import argparse
import importlib
import json
import re
import shutil
import sys
from collections.abc import Iterable, Sequence
from dataclasses import dataclass
from pathlib import Path

import vernon_dsl as vd
from vernon_dsl.bundle import make_target_options
from vernon_dsl.program_assets import cook_program_asset
from vernon_dsl.source_identity import (
    project_module_name,
    project_module_path,
    project_root,
)
from vernon_dsl.types import type_identity

MATERIAL_SCHEMA_VERSION = 1
MATERIAL_SUFFIX = ".material.json"
PROGRAM_ROOT = "programs/materials"

DOMAINS = ("surface", "decal", "post_process", "ui")
BLEND_CONTEXTS = {
    "opaque": "forward",
    "masked": "forward",
    "translucent": "translucent",
    "additive": "additive",
}
MASK_CHANNELS = ("r", "g", "b", "a")
MATERIAL_KEYS = frozenset(
    {
        "schema_version",
        "type",
        "id",
        "domain",
        "blend",
        "surface",
        "parameters",
        "opacity_mask",
        "max_vertex_offset",
    }
)
# The contexts an opaque or masked material's surface cooks beside its color
# context: blends a runtime material derives (Material::masked) need the
# masked ones too.
RASTER_CONTEXTS = (
    "depth",
    "masked_depth",
    "shadow",
    "masked_shadow",
)
_IDENTIFIER = r"[A-Za-z_][A-Za-z0-9_]*"
TYPE_IDENTITY = re.compile(rf"{_IDENTIFIER}(\.{_IDENTIFIER})*:{_IDENTIFIER}")
# Materials run on both frame tiers, so they cook at the compatibility tier's
# GLSL 330 and GLSL ES 300.
MINIMUM_TARGET_OPTIONS = {
    "opengl": {"version": 330},
    "opengles": {"version": 300},
}

ENGINE_ROOT = project_root(Path(__file__).resolve().parent)
SHADER_LIBRARY = Path(__file__).resolve().parent.parent / "render" / "shader"


class MaterialCookError(ValueError):
    pass


@dataclass(frozen=True)
class Material:
    id: str
    path: Path
    blend: str
    surface: str


@dataclass(frozen=True)
class Bundle:
    id: str
    context: str
    surface: str | None


def _valid_asset_id(value: object) -> bool:
    return (
        isinstance(value, str)
        and bool(value)
        and not value.startswith("/")
        and not value.endswith("/")
        and "\\" not in value
        and ".." not in value
        and "//" not in value
    )


def _require(condition: bool, path: Path, message: str) -> None:
    if not condition:
        raise MaterialCookError(f"{path}: {message}")


def parse_material(path: Path) -> Material:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, json.JSONDecodeError) as error:
        raise MaterialCookError(f"{path}: {error}") from error
    _require(isinstance(data, dict), path, "material must be a JSON object")
    unknown = sorted(data.keys() - MATERIAL_KEYS)
    _require(not unknown, path, f"unknown material key {unknown}")
    _require(
        data.get("schema_version") == MATERIAL_SCHEMA_VERSION,
        path,
        f"schema_version must be {MATERIAL_SCHEMA_VERSION}",
    )
    _require(data.get("type") == "material", path, "type must be 'material'")
    _require(_valid_asset_id(data.get("id")), path, "id must be an asset id")
    domain = data.get("domain")
    _require(domain in DOMAINS, path, f"domain must be one of {DOMAINS}")
    _require(
        domain == "surface",
        path,
        f"domain {domain!r} has no material contexts yet",
    )
    blend = data.get("blend")
    _require(
        blend in BLEND_CONTEXTS,
        path,
        f"blend must be one of {tuple(BLEND_CONTEXTS)}",
    )
    surface = data.get("surface")
    _require(
        isinstance(surface, str) and TYPE_IDENTITY.fullmatch(surface),
        path,
        "surface must be a type identity '<module>:<Class>'",
    )
    _require(
        isinstance(data.get("parameters"), dict),
        path,
        "parameters must be an object",
    )
    mask = data.get("opacity_mask")
    if blend == "masked":
        _require(isinstance(mask, dict), path, "masked needs opacity_mask")
        _require(
            _valid_asset_id(mask.get("texture")),
            path,
            "opacity_mask.texture must be an asset id",
        )
        _require(
            mask.get("channel") in MASK_CHANNELS,
            path,
            f"opacity_mask.channel must be one of {MASK_CHANNELS}",
        )
        cutoff = mask.get("cutoff")
        _require(
            isinstance(cutoff, (int, float))
            and not isinstance(cutoff, bool)
            and 0.0 <= cutoff <= 1.0,
            path,
            "opacity_mask.cutoff must be a number in [0, 1]",
        )
    else:
        _require(mask is None, path, "only masked materials have opacity_mask")
    reach = data.get("max_vertex_offset", 0.0)
    _require(
        isinstance(reach, (int, float))
        and not isinstance(reach, bool)
        and reach >= 0.0,
        path,
        "max_vertex_offset must be a non-negative number",
    )
    return Material(data["id"], path, blend, surface)


def discover_materials(roots: Iterable[Path]) -> list[Material]:
    materials: dict[str, Material] = {}
    for root in roots:
        for path in sorted(Path(root).rglob(f"*{MATERIAL_SUFFIX}")):
            material = parse_material(path)
            if material.id in materials:
                raise MaterialCookError(
                    f"{path}: duplicate material id {material.id!r}, "
                    f"first declared in {materials[material.id].path}"
                )
            materials[material.id] = material
    return list(materials.values())


def _import_project_module(name: str, root: Path):
    # Library and content modules are imported by their project-module name
    # only: a second import under another name would duplicate every Struct
    # and params class they declare.
    if str(root) not in sys.path:
        sys.path.insert(0, str(root))
    return importlib.import_module(name)


def _library_module(name: str):
    path = SHADER_LIBRARY / f"{name}.py"
    return _import_project_module(
        project_module_name(path, ENGINE_ROOT), ENGINE_ROOT
    )


def resolve_surface(identity: str, project_roots: Sequence[Path]) -> type:
    module_name, _, class_name = identity.partition(":")
    for root in project_roots:
        path = project_module_path(module_name, Path(root).resolve())
        if path is None or not path.is_file():
            continue
        module = _import_project_module(module_name, Path(root).resolve())
        surface = getattr(module, class_name, None)
        if surface is None or not vd.types.is_params(surface):
            raise MaterialCookError(
                f"surface {identity!r} is not a params class"
            )
        for method, signature in (
            (
                "surface",
                "surface(SurfaceInputs, GEOMETRY_DATA, SurfaceContext)",
            ),
            ("vertex", "vertex(VertexInputs, VertexContext)"),
        ):
            if not callable(getattr(surface, method, None)):
                raise MaterialCookError(
                    f"surface {identity!r} has no {signature} method"
                )
        if type_identity(surface) != identity:
            raise MaterialCookError(
                f"surface {identity!r} resolves to {type_identity(surface)!r}"
            )
        return surface
    raise MaterialCookError(
        f"surface {identity!r} is not a module under any project root"
    )


def bundle_id(context: str, surface: str | None) -> str:
    if surface is None:
        return f"{PROGRAM_ROOT}/{context}"
    return f"{PROGRAM_ROOT}/{context}/" + surface.replace(".", "/").replace(
        ":", "/"
    )


def plan_bundles(materials: Iterable[Material]) -> list[Bundle]:
    materials = list(materials)
    if not materials:
        return []
    library = _library_module("contexts")
    bundles = {
        bundle_id(name, None): Bundle(bundle_id(name, None), name, None)
        for name, context in library.CONTEXTS.items()
        if context.pass_program is not None
    }
    for material in materials:
        color = BLEND_CONTEXTS[material.blend]
        contexts = (color, *RASTER_CONTEXTS) if color == "forward" else (color,)
        for context in contexts:
            bundle = Bundle(
                bundle_id(context, material.surface),
                context,
                material.surface,
            )
            bundles[bundle.id] = bundle
    return sorted(bundles.values(), key=lambda bundle: bundle.id)


def bundle_declaration(
    bundle: Bundle, project_roots: Sequence[Path]
) -> vd.ProgramAssetDeclaration:
    contexts = _library_module("contexts")
    kinds = _library_module("geometry").GEOMETRY_KINDS
    surface = (
        None
        if bundle.surface is None
        else resolve_surface(bundle.surface, project_roots)
    )
    variants = tuple(
        {contexts.GEOMETRY: kind.vertex}
        | (
            {}
            if surface is None
            else {
                contexts.MATERIAL: surface,
                contexts.GEOMETRY_DATA: kind.data,
            }
        )
        for kind in kinds
    )
    context = contexts.CONTEXTS[bundle.context]
    return vd.program_asset(
        id=bundle.id,
        program=(
            context.pass_program if surface is None else context.surface_program
        ),
        variants=variants,
    )


def cook_materials(
    material_roots: Sequence[Path],
    output_root: Path,
    target: str = "opengl",
    target_options: dict | None = None,
    project_roots: Sequence[Path] = (),
    provided_roots: Sequence[Path] = (),
) -> list[Path]:
    """Cook every bundle the materials need into `output_root`, replacing
    the previous material Programs there.

    Bundles the materials under `provided_roots` need are cooked by another
    cook into another mount; they are left out so no asset id is mounted
    twice.
    """

    roots = [*project_roots, ENGINE_ROOT]
    provided = discover_materials(provided_roots)
    provided_ids = {bundle.id for bundle in plan_bundles(provided)}
    materials = discover_materials([*provided_roots, *material_roots])
    bundles = [
        bundle
        for bundle in plan_bundles(materials)
        if bundle.id not in provided_ids
    ]
    declarations = [bundle_declaration(bundle, roots) for bundle in bundles]
    options = make_target_options(
        target,
        {**MINIMUM_TARGET_OPTIONS.get(target, {}), **(target_options or {})},
    )
    destination = Path(output_root) / PROGRAM_ROOT
    shutil.rmtree(destination, ignore_errors=True)
    return [
        cook_program_asset(
            program_asset=declaration,
            output=Path(output_root) / bundle.id,
            target=options,
        )
        for bundle, declaration in zip(bundles, declarations, strict=True)
    ]


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--materials",
        type=Path,
        action="append",
        required=True,
        help="directory scanned recursively for *.material.json",
    )
    parser.add_argument(
        "--project-root",
        type=Path,
        action="append",
        default=[],
        help="pyproject root that content surface identities are under",
    )
    parser.add_argument(
        "--provided",
        type=Path,
        action="append",
        default=[],
        help="material directory whose bundles another cook produces",
    )
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--target", default="opengl")
    parser.add_argument("--opengl-version", type=int)
    parser.add_argument(
        "--stamp", type=Path, help="file touched after a successful cook"
    )
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    arguments = _parser().parse_args(argv)
    options = (
        {"version": arguments.opengl_version}
        if arguments.opengl_version is not None
        else {}
    )
    try:
        manifests = cook_materials(
            arguments.materials,
            arguments.output,
            arguments.target,
            options,
            arguments.project_root,
            arguments.provided,
        )
    except MaterialCookError as error:
        print(f"error: {error}", file=sys.stderr)
        return 1
    if arguments.stamp is not None:
        arguments.stamp.parent.mkdir(parents=True, exist_ok=True)
        arguments.stamp.write_text(
            "".join(f"{manifest}\n" for manifest in manifests),
            encoding="utf-8",
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
