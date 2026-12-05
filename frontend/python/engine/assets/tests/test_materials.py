import json
from pathlib import Path

import pytest
from engine.assets import materials as cooker

BUILTIN_MATERIALS = cooker.ENGINE_ROOT / "assets" / "builtin" / "materials"
LIBRARY = "frontend.python.engine.render.shader"
DEFAULT_LIT = f"{LIBRARY}.surfaces:DefaultLitSurface"
UNLIT = f"{LIBRARY}.surfaces:UnlitSurface"
TERRAIN = f"{LIBRARY}.surfaces:TerrainSurface"
FOLIAGE = f"{LIBRARY}.surfaces:FoliageSurface"
WINDOW = f"{LIBRARY}.window:WindowSurface"
MESH_DATA = f"{LIBRARY}.geometry:MeshSurfaceData"
GEOMETRY_DATA = {
    f"{LIBRARY}.geometry:StaticMesh": MESH_DATA,
    f"{LIBRARY}.geometry:SkinnedMesh": MESH_DATA,
    f"{LIBRARY}.geometry:DeformedMesh": MESH_DATA,
    f"{LIBRARY}.geometry:ParticleMesh": MESH_DATA,
    f"{LIBRARY}.geometry:Terrain": f"{LIBRARY}.geometry:TerrainSurfaceData",
}
GEOMETRY_KINDS = set(GEOMETRY_DATA)
MASK = {"texture": "textures/white", "channel": "a", "cutoff": 0.5}


def _material(**overrides) -> dict:
    material = {
        "schema_version": 1,
        "type": "material",
        "id": "materials/test",
        "domain": "surface",
        "blend": "opaque",
        "surface": UNLIT,
        "parameters": {},
    }
    material.update(overrides)
    return {key: value for key, value in material.items() if value is not None}


def _write(directory: Path, name: str, material: dict) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"{name}.material.json"
    path.write_text(json.dumps(material), encoding="utf-8")
    return path


def _variant_keys(manifest: Path) -> list[dict[str, str]]:
    data = json.loads(manifest.read_text(encoding="utf-8"))
    return [
        {entry["name"]: entry["value"]["value"] for entry in variant["key"]}
        for variant in data["variants"]
    ]


def _path_id(identity: str) -> str:
    return identity.replace(".", "/").replace(":", "/")


RASTER_CONTEXTS = ("depth", "masked_depth", "shadow", "masked_shadow")


def _opaque_bundles(surface: str) -> list[str]:
    return [
        cooker.bundle_id(context, surface)
        for context in ("forward", *RASTER_CONTEXTS)
    ]


def test_builtin_materials_plan_one_bundle_per_context_and_surface():
    bundles = cooker.plan_bundles(
        cooker.discover_materials([BUILTIN_MATERIALS])
    )
    assert [bundle.id for bundle in bundles] == sorted(
        [
            "programs/materials/depth",
            "programs/materials/shadow",
            cooker.bundle_id("additive", UNLIT),
            cooker.bundle_id("translucent", DEFAULT_LIT),
            cooker.bundle_id("translucent", UNLIT),
            *_opaque_bundles(DEFAULT_LIT),
            *_opaque_bundles(FOLIAGE),
            *_opaque_bundles(TERRAIN),
            *_opaque_bundles(UNLIT),
            *_opaque_bundles(WINDOW),
        ]
    )


def test_masked_and_opaque_share_forward_and_additive_gets_its_own_bundle(
    tmp_path,
):
    _write(tmp_path, "opaque", _material(id="materials/opaque"))
    _write(
        tmp_path,
        "masked",
        _material(id="materials/masked", blend="masked", opacity_mask=MASK),
    )
    _write(tmp_path, "glow", _material(id="materials/glow", blend="additive"))
    materials = cooker.discover_materials([tmp_path])
    ids = [bundle.id for bundle in cooker.plan_bundles(materials)]
    assert ids == sorted(
        [
            "programs/materials/depth",
            "programs/materials/shadow",
            cooker.bundle_id("additive", UNLIT),
            *_opaque_bundles(UNLIT),
        ]
    )


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"schema_version": 2}, "schema_version"),
        ({"type": "texture"}, "type must be 'material'"),
        ({"id": "/materials/test"}, "id must be an asset id"),
        ({"domain": "decal"}, "has no material contexts"),
        ({"blend": "multiply"}, "blend must be one of"),
        ({"surface": "surfaces.UnlitSurface"}, "type identity"),
        ({"surface": "1surfaces:UnlitSurface"}, "type identity"),
        ({"shading_model": "default_lit"}, "unknown material key"),
        ({"parameters": []}, "parameters must be an object"),
        ({"blend": "masked"}, "masked needs opacity_mask"),
        (
            {"blend": "masked", "opacity_mask": {**MASK, "channel": "x"}},
            "opacity_mask.channel",
        ),
        (
            {"blend": "masked", "opacity_mask": {**MASK, "cutoff": 2.0}},
            "opacity_mask.cutoff",
        ),
        ({"opacity_mask": MASK}, "only masked materials"),
        ({"max_vertex_offset": -1.0}, "max_vertex_offset"),
        ({"max_vertex_offset": True}, "max_vertex_offset"),
    ],
)
def test_invalid_material_schema_is_rejected(tmp_path, overrides, message):
    path = _write(tmp_path, "bad", _material(**overrides))
    with pytest.raises(cooker.MaterialCookError, match=message):
        cooker.parse_material(path)


def test_duplicate_material_ids_are_rejected(tmp_path):
    _write(tmp_path / "a", "first", _material())
    _write(tmp_path / "b", "second", _material())
    with pytest.raises(cooker.MaterialCookError, match="duplicate material id"):
        cooker.discover_materials([tmp_path])


@pytest.mark.parametrize(
    ("surface", "message"),
    [
        (f"{LIBRARY}.missing:Surface", "not a module under any project root"),
        (f"{LIBRARY}.surfaces:Missing", "is not a params class"),
        (f"{LIBRARY}.shading:DefaultLit", "is not a params class"),
        (f"{LIBRARY}.geometry:StaticMesh", "has no surface"),
    ],
)
def test_unresolvable_surface_is_rejected(tmp_path, surface, message):
    _write(tmp_path / "materials", "bad", _material(surface=surface))
    with pytest.raises(cooker.MaterialCookError, match=message):
        cooker.cook_materials([tmp_path / "materials"], tmp_path / "out")
    assert not (tmp_path / "out").exists()


def test_cooked_bundles_carry_one_variant_per_geometry_kind(tmp_path):
    manifests = cooker.cook_materials(
        [BUILTIN_MATERIALS],
        tmp_path,
        target="opengl",
        target_options={"version": 450},
    )
    by_id = {
        json.loads(path.read_text(encoding="utf-8"))["id"]: path
        for path in manifests
    }
    forward = by_id[cooker.bundle_id("forward", DEFAULT_LIT)]
    keys = _variant_keys(forward)
    assert {key["GEOMETRY"]: key["GEOMETRY_DATA"] for key in keys} == (
        GEOMETRY_DATA
    )
    assert {key["MATERIAL"] for key in keys} == {DEFAULT_LIT}

    for geometry_only in ("depth", "shadow"):
        keys = _variant_keys(by_id[f"programs/materials/{geometry_only}"])
        assert {key["GEOMETRY"] for key in keys} == GEOMETRY_KINDS
        assert all(
            "MATERIAL" not in key and "GEOMETRY_DATA" not in key for key in keys
        )
    for context in RASTER_CONTEXTS:
        keys = _variant_keys(by_id[cooker.bundle_id(context, DEFAULT_LIT)])
        assert {key["GEOMETRY"] for key in keys} == GEOMETRY_KINDS
        assert {key["MATERIAL"] for key in keys} == {DEFAULT_LIT}

    terrain = by_id[cooker.bundle_id("forward", TERRAIN)].read_text(
        encoding="utf-8"
    )
    for slot in (
        "material.layers",
        "geometry_data.weights",
        "geometry_data.layers",
        "geometry.heights",
        "geometry.patch",
        "geometry.grid",
    ):
        assert f'"path": "{slot}"' in terrain
    masked_depth = by_id[cooker.bundle_id("masked_depth", DEFAULT_LIT)]
    masked = masked_depth.read_text(encoding="utf-8")
    for slot in (
        "material.params",
        "opacity_mask.constants",
        "opacity_mask.texture",
        "opacity_mask.sampler",
        "instances.row",
        "instances.transforms",
        "instances.ids",
        "geometry.position",
    ):
        assert f'"path": "{slot}"' in masked
    foliage_shadow = by_id[cooker.bundle_id("masked_shadow", FOLIAGE)]
    swaying = foliage_shadow.read_text(encoding="utf-8")
    for slot in ("material.wind", "view", "opacity_mask.texture"):
        assert f'"path": "{slot}"' in swaying

    reflection = forward.read_text(encoding="utf-8")
    for slot in (
        "material.params",
        "material.base_color_map",
        "material.base_color_sampler",
        "view",
        "instances.row",
        "instances.transforms",
        "instances.ids",
        "lighting",
        "geometry.position",
    ):
        assert f'"path": "{slot}"' in reflection


def test_recook_replaces_bundles_of_removed_materials(tmp_path):
    materials = tmp_path / "materials"
    _write(materials, "unlit", _material(blend="translucent"))
    output = tmp_path / "out"
    cooker.cook_materials([materials], output)
    translucent = output / cooker.bundle_id("translucent", UNLIT)
    assert translucent.is_dir()

    _write(materials, "unlit", _material())
    cooker.cook_materials([materials], output)
    assert not translucent.exists()
    assert (output / cooker.bundle_id("forward", UNLIT)).is_dir()


def test_content_surface_cooks_from_its_own_project(tmp_path):
    project = tmp_path / "content_project"
    (project / "content").mkdir(parents=True)
    (project / "pyproject.toml").write_text(
        '[project]\nname = "content"\n', encoding="utf-8"
    )
    (project / "content" / "glow.py").write_text(
        "from __future__ import annotations\n"
        "from typing import Annotated\n"
        "import vernon_dsl as vd\n"
        f"from {LIBRARY}.shading import Unlit\n"
        f"from {LIBRARY}.surface import (\n"
        "    GEOMETRY_DATA, SurfaceContext, SurfaceInputs, VertexContext,\n"
        "    VertexInputs)\n"
        "@vd.struct(shared=True)\n"
        "class GlowParams:\n"
        "    color: vd.Vector[vd.f32, 4]\n"
        "@vd.params\n"
        "class Glow:\n"
        "    params: Annotated[GlowParams, vd.uniform(set=3)]\n"
        "    @vd.func\n"
        "    def vertex(\n"
        "        self, vertex: VertexInputs, context: VertexContext\n"
        "    ) -> VertexInputs:\n"
        "        return vertex\n"
        "    @vd.func\n"
        "    def surface(\n"
        "        self, inputs: SurfaceInputs, geometry: GEOMETRY_DATA,\n"
        "        context: SurfaceContext,\n"
        "    ) -> Unlit:\n"
        "        c = self.params.color * (inputs.uv[0] + 0.5)\n"
        "        return Unlit(vd.Vector([c[0], c[1], c[2]]), c[3])\n",
        encoding="utf-8",
    )
    materials = tmp_path / "materials"
    _write(materials, "glow", _material(surface="content.glow:Glow"))
    _write(
        materials,
        "lit",
        _material(id="materials/lit", surface=DEFAULT_LIT),
    )
    manifests = cooker.cook_materials(
        [materials],
        tmp_path / "out",
        project_roots=[project],
        provided_roots=[BUILTIN_MATERIALS],
    )
    # The geometry-only depth and shadow bundles are the provided cook's.
    ids = [json.loads(path.read_text())["id"] for path in manifests]
    assert ids == sorted(_opaque_bundles("content.glow:Glow"))
    for manifest in manifests:
        assert {key["MATERIAL"] for key in _variant_keys(manifest)} == {
            "content.glow:Glow"
        }


def _content_project(tmp_path: Path, source: str, module: str = "sway") -> Path:
    # Imported surface modules stay cached by name, so each test that writes
    # its own source needs its own module name.
    project = tmp_path / "content_project"
    (project / "content").mkdir(parents=True)
    (project / "pyproject.toml").write_text(
        '[project]\nname = "content"\n', encoding="utf-8"
    )
    (project / "content" / f"{module}.py").write_text(source, encoding="utf-8")
    return project


SWAY_SURFACE = (
    "from __future__ import annotations\n"
    "from typing import Annotated\n"
    "import vernon_dsl as vd\n"
    f"from {LIBRARY}.shading import Unlit\n"
    f"from {LIBRARY}.surface import (\n"
    "    GEOMETRY_DATA, SurfaceContext, SurfaceInputs, VertexContext,\n"
    "    VertexInputs)\n"
    "@vd.struct(shared=True)\n"
    "class SwayParams:\n"
    "    color: vd.Vector[vd.f32, 4]\n"
    "    wind: vd.Vector[vd.f32, 4]\n"
    # One helper serves both stages through the contexts' shared methods.
    "@vd.func\n"
    "def wave(context, point: vd.Vector[vd.f32, 3]) -> vd.f32:\n"
    "    return vd.sin(\n"
    "        context.scene_seconds() + context.world_position(point)[0])\n"
    "@vd.params\n"
    "class Sway:\n"
    "    params: Annotated[SwayParams, vd.uniform(set=3)]\n"
    "    @vd.func\n"
    "    def surface(\n"
    "        self, inputs: SurfaceInputs, geometry: GEOMETRY_DATA,\n"
    "        context: SurfaceContext,\n"
    "    ) -> Unlit:\n"
    "        c = self.params.color * (0.75 + 0.25 * wave(\n"
    "            context, inputs.position))\n"
    "        return Unlit(vd.Vector([c[0], c[1], c[2]]), c[3])\n"
    "    @vd.func\n"
    "    def vertex(\n"
    "        self, vertex: VertexInputs, context: VertexContext\n"
    "    ) -> VertexInputs:\n"
    "        wind = self.params.wind\n"
    "        s = wave(context, vertex.position) * wind[3]\n"
    "        bend = context.world_to_local(\n"
    "            vd.Vector([wind[0], wind[1], wind[2]]) * s)\n"
    "        return VertexInputs(vertex.position + bend,\n"
    "            vd.normalize(vertex.normal + bend), vertex.tangent,\n"
    "            vertex.uv, vertex.color)\n"
)


def test_vertex_function_runs_in_every_context_of_its_surface(tmp_path):
    project = _content_project(tmp_path, SWAY_SURFACE)
    materials = tmp_path / "materials"
    _write(
        materials,
        "sway",
        _material(surface="content.sway:Sway", max_vertex_offset=0.5),
    )
    manifests = cooker.cook_materials(
        [materials],
        tmp_path / "out",
        project_roots=[project],
        provided_roots=[BUILTIN_MATERIALS],
    )
    by_id = {
        json.loads(path.read_text(encoding="utf-8"))["id"]: path
        for path in manifests
    }
    assert sorted(by_id) == sorted(_opaque_bundles("content.sway:Sway"))
    depth = by_id[cooker.bundle_id("masked_depth", "content.sway:Sway")]
    reflection = depth.read_text(encoding="utf-8")
    for slot in ("material.params", "opacity_mask.texture", "view"):
        assert f'"path": "{slot}"' in reflection
    assert '"path": "geometry_data.' not in reflection


def test_surface_without_vertex_function_is_rejected(tmp_path):
    marker = "    @vd.func\n    def vertex(\n"
    assert marker in SWAY_SURFACE
    project = _content_project(
        tmp_path, SWAY_SURFACE[: SWAY_SURFACE.index(marker)], "rigid"
    )
    materials = tmp_path / "materials"
    _write(materials, "rigid", _material(surface="content.rigid:Sway"))
    with pytest.raises(cooker.MaterialCookError, match="has no vertex"):
        cooker.cook_materials(
            [materials], tmp_path / "out", project_roots=[project]
        )
