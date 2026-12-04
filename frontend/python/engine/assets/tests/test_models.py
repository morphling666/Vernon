from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
import pytest
from engine import libvcore
from engine.assets.authoring import AssetImportError
from engine.assets.cli import main
from engine.assets.models import (
    ModelImport,
    cook_model,
    cook_scene,
    import_model,
)

REPO_ROOT = Path(__file__).resolve().parents[5]
BUILTIN_MATERIAL_ROOT = REPO_ROOT / "assets" / "builtin"


def _write_obj_with_mtl(directory: Path) -> Path:
    (directory / "crate.mtl").write_text(
        "newmtl wood\nKd 0.6 0.4 0.2\nNs 32\n", encoding="utf-8"
    )
    obj = directory / "crate.obj"
    obj.write_text(
        "mtllib crate.mtl\n"
        "o crate\n"
        "v 0 0 0\n"
        "v 1 0 0\n"
        "v 0 1 0\n"
        "usemtl wood\n"
        "f 1 2 3\n",
        encoding="utf-8",
    )
    return obj


def _write_ascii_stl(path: Path) -> Path:
    path.write_text(
        "solid tri\n"
        "  facet normal 0 0 1\n"
        "    outer loop\n"
        "      vertex 0 0 0\n"
        "      vertex 1 0 0\n"
        "      vertex 0 1 0\n"
        "    endloop\n"
        "  endfacet\n"
        "endsolid tri\n",
        encoding="utf-8",
    )
    return path


def _write_binary_stl(path: Path) -> Path:
    header = b"vernon binary stl test".ljust(80, b"\x00")
    tri = struct.pack(
        "<12fH",
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0,
    )
    path.write_bytes(header + struct.pack("<I", 1) + tri)
    return path


def _write_colored_ply(path: Path) -> Path:
    path.write_text(
        "ply\n"
        "format ascii 1.0\n"
        "element vertex 3\n"
        "property float x\n"
        "property float y\n"
        "property float z\n"
        "property float nx\n"
        "property float ny\n"
        "property float nz\n"
        "property uchar red\n"
        "property uchar green\n"
        "property uchar blue\n"
        "element face 1\n"
        "property list uchar int vertex_indices\n"
        "end_header\n"
        "0 0 0 0 0 1 255 0 0\n"
        "1 0 0 0 0 1 0 255 0\n"
        "0 1 0 0 0 1 0 0 255\n"
        "3 0 1 2\n",
        encoding="utf-8",
    )
    return path


def test_obj_import_copies_mtl_writes_manifest_and_validates(tmp_path: Path):
    src_dir = tmp_path / "source"
    src_dir.mkdir()
    obj = _write_obj_with_mtl(src_dir)
    root = tmp_path / "assets"
    root.mkdir()

    manifest_path = import_model(
        ModelImport(source=obj, asset_id="models/crate"),
        asset_root=root,
        destination=Path("models/crate"),
    )
    assert manifest_path == root / "models/crate/crate.model.json"
    assert (root / "models/crate/crate.obj").is_file()
    assert (root / "models/crate/crate.mtl").is_file()
    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    assert manifest == {
        "schema_version": 1,
        "type": "model",
        "id": "models/crate",
        "source": "crate.obj",
    }

    # Identical re-import succeeds idempotently.
    repeat = import_model(
        ModelImport(source=obj, asset_id="models/crate"),
        asset_root=root,
        destination=Path("models/crate"),
    )
    assert repeat == manifest_path


@pytest.mark.parametrize("writer", [_write_ascii_stl, _write_binary_stl])
def test_stl_cooks_directly_to_prefab_without_glb_hop(tmp_path: Path, writer):
    stl = writer(tmp_path / "part.stl")
    cooked_root = tmp_path / "cooked"

    result = cook_model(
        stl,
        output_root=cooked_root,
        asset_id="models/part",
        material_roots=[BUILTIN_MATERIAL_ROOT],
    )
    assert result.prefab_path.is_file()
    assert result.prefab_path.name == "part.vprefab"
    assert not list(cooked_root.rglob("*.glb"))

    node_count = libvcore.verify_cooked_prefab(
        "models/part", [str(BUILTIN_MATERIAL_ROOT), str(cooked_root)]
    )
    assert node_count == 1


def test_colored_ply_cooks_directly_to_prefab_and_loads(tmp_path: Path):
    ply = _write_colored_ply(tmp_path / "colored.ply")
    cooked_root = tmp_path / "cooked"

    result = cook_model(
        ply,
        output_root=cooked_root,
        asset_id="models/colored",
        material_roots=[BUILTIN_MATERIAL_ROOT],
    )
    assert result.prefab_path.is_file()
    assert any(p.suffix == ".vmesh" for p in result.outputs)

    node_count = libvcore.verify_cooked_prefab(
        "models/colored", [str(BUILTIN_MATERIAL_ROOT), str(cooked_root)]
    )
    assert node_count == 1


def test_programmatic_imported_scene_cooks_material_and_hierarchy(
    tmp_path: Path,
):
    mesh = libvcore.ImportedMesh()
    mesh.name = "link0"
    mesh.points = np.array(
        [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0]], dtype=np.float32
    )
    mesh.corner_points = [0, 1, 2]
    mesh.face_sizes = [3]
    mesh.slot_names = ["metal"]

    mat = libvcore.ImportedMaterial()
    mat.name = "metal"
    mat.base_color = np.array([0.8, 0.2, 0.1, 1.0], dtype=np.float32)
    mat.metallic = 0.7
    mat.roughness = 0.3

    renderer = libvcore.ImportedRenderer()
    renderer.name = "link0_visual"
    renderer.mesh = 0
    renderer.materials = [(0, 0)]

    root_node = libvcore.ImportedNode()
    root_node.name = "robot_root"
    child_node = libvcore.ImportedNode()
    child_node.name = "arm_link"
    child_node.parent = 0
    child_node.translation = np.array([0.0, 0.5, 0.0], dtype=np.float64)
    child_node.renderers = [renderer]

    scene = libvcore.ImportedScene()
    scene.meshes = [mesh]
    scene.materials = [mat]
    scene.nodes = [root_node, child_node]

    cooked_root = tmp_path / "cooked"
    result = cook_scene(
        scene,
        output_root=cooked_root,
        asset_id="robots/custom_arm",
        material_roots=[BUILTIN_MATERIAL_ROOT],
    )
    assert result.prefab_path.is_file()
    assert any(
        p.name.endswith(".material_instance.json") for p in result.outputs
    )

    node_count = libvcore.verify_cooked_prefab(
        "robots/custom_arm", [str(BUILTIN_MATERIAL_ROOT), str(cooked_root)]
    )
    assert node_count == 2


def test_authoring_format_sent_to_import_points_to_cook_model(tmp_path: Path):
    fbx = tmp_path / "character.fbx"
    fbx.write_bytes(b"Kaydara FBX Binary  \x00")
    root = tmp_path / "assets"
    root.mkdir()

    with pytest.raises(AssetImportError, match="cook-model"):
        import_model(
            ModelImport(source=fbx),
            asset_root=root,
            destination=Path("models/hero"),
        )


def test_dae_cooks_directly_with_textures_via_assimp_py(tmp_path: Path):
    dae = (
        REPO_ROOT
        / "assets"
        / "third_party"
        / "resources"
        / "objects"
        / "vampire"
        / "dancing_vampire.dae"
    )
    if not dae.is_file():
        pytest.skip("vampire .dae test asset not present")

    cooked_root = tmp_path / "cooked"
    result = cook_model(
        dae,
        output_root=cooked_root,
        asset_id="models/vampire",
        material_roots=[BUILTIN_MATERIAL_ROOT],
    )
    assert result.prefab_path.is_file()
    assert any(p.suffix == ".vmesh" for p in result.outputs)
    assert any(
        p.name.endswith(".material_instance.json") for p in result.outputs
    )
    assert any(p.suffix == ".vtex" for p in result.outputs)
    assert not list(cooked_root.rglob("*.glb"))

    node_count = libvcore.verify_cooked_prefab(
        "models/vampire", [str(BUILTIN_MATERIAL_ROOT), str(cooked_root)]
    )
    assert node_count >= 1


def test_fbx_cooks_directly_with_hierarchy_via_assimp_py(tmp_path: Path):
    fbx = (
        REPO_ROOT
        / "assets"
        / "third_party"
        / "models"
        / "fbx"
        / "black_dragon"
        / "source"
        / "ef2da8ba53194e35a4be77969cff3949.fbx.fbx"
    )
    if not fbx.is_file():
        pytest.skip("black_dragon .fbx test asset not present")

    cooked_root = tmp_path / "cooked"
    result = cook_model(
        fbx,
        output_root=cooked_root,
        asset_id="models/dragon",
        material_roots=[BUILTIN_MATERIAL_ROOT],
    )
    assert result.prefab_path.is_file()
    assert sum(1 for p in result.outputs if p.suffix == ".vmesh") == 4
    assert any(
        p.name.endswith(".material_instance.json") for p in result.outputs
    )
    assert not list(cooked_root.rglob("*.glb"))

    node_count = libvcore.verify_cooked_prefab(
        "models/dragon", [str(BUILTIN_MATERIAL_ROOT), str(cooked_root)]
    )
    assert node_count >= 4


def test_corrupt_glb_rolls_back_import(tmp_path: Path):
    bad = tmp_path / "broken.glb"
    bad.write_bytes(b"not a valid glb")
    root = tmp_path / "assets"
    root.mkdir()

    with pytest.raises(AssetImportError):
        import_model(
            ModelImport(source=bad),
            asset_root=root,
            destination=Path("models/broken"),
        )
    assert not (root / "models/broken/broken.glb").exists()
    assert not (root / "models/broken/broken.model.json").exists()


def test_cli_imports_native_and_direct_cooks_stl(tmp_path: Path):
    src_dir = tmp_path / "src"
    src_dir.mkdir()
    obj = _write_obj_with_mtl(src_dir)
    stl = _write_ascii_stl(src_dir / "link.stl")
    root = tmp_path / "assets"
    root.mkdir()
    cooked = tmp_path / "cooked"

    assert (
        main(
            [
                "import",
                str(obj),
                "--asset-root",
                str(root),
                "--destination",
                "models/crate",
                "--id",
                "models/crate",
            ]
        )
        == 0
    )
    assert (
        main(
            [
                "cook-model",
                str(stl),
                "--id",
                "models/link",
                "--output-root",
                str(cooked),
                "--material-root",
                str(BUILTIN_MATERIAL_ROOT),
            ]
        )
        == 0
    )
    assert (root / "models/crate/crate.model.json").is_file()
    assert (cooked / "models/link.vprefab").is_file()
