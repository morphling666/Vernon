from __future__ import annotations

import json
import struct
from pathlib import Path

import numpy as np
import pytest
from engine import libvcore
from engine.assets.authoring import AssetImportError
from engine.assets.cli import main
from engine.assets.models import import_model, import_scene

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


def _suffixes(result) -> list[str]:
    return sorted(file.name.split(".", 1)[1] for file in result.files)


def _prefab(result) -> dict:
    return json.loads(result.prefab_path.read_text(encoding="utf-8"))


def test_obj_import_writes_a_new_folder_of_layer_two_assets(tmp_path: Path):
    src_dir = tmp_path / "source"
    src_dir.mkdir()
    obj = _write_obj_with_mtl(src_dir)
    folder = tmp_path / "assets" / "models" / "crate"

    result = import_model(obj, folder=folder, asset_id="models/crate")
    assert result.prefab_path == folder / "crate.prefab.json"
    assert result.prefab_path.is_file()
    assert {"mesh.json", "vmesh", "material_instance.json"} <= set(
        _suffixes(result)
    )
    prefab = _prefab(result)
    assert prefab["id"] == "models/crate"
    assert prefab["import"]["source"] == "crate.obj"
    assert prefab["import"]["importer"] == "obj"
    # The folder holds what the import wrote and nothing of the source.
    assert sorted(result.files) == sorted(
        path for path in folder.rglob("*") if path.is_file()
    )
    assert not list(folder.rglob("*.obj"))

    with pytest.raises(AssetImportError, match="exists"):
        import_model(obj, folder=folder, asset_id="models/crate")
    replaced = import_model(
        obj, folder=folder, asset_id="models/crate", replace=True
    )
    assert replaced.files == result.files


@pytest.mark.parametrize("writer", [_write_ascii_stl, _write_binary_stl])
def test_stl_imports_through_python(tmp_path: Path, writer):
    stl = writer(tmp_path / "part.stl")
    result = import_model(stl, folder=tmp_path / "part", asset_id="models/part")
    assert result.prefab_path.name == "part.prefab.json"
    assert _prefab(result)["import"]["importer"] == "stl"
    assert "vmesh" in _suffixes(result)
    assert not list((tmp_path / "part").rglob("*.glb"))


def test_colored_ply_imports_its_vertex_colors(tmp_path: Path):
    ply = _write_colored_ply(tmp_path / "colored.ply")
    result = import_model(
        ply, folder=tmp_path / "colored", asset_id="models/colored"
    )
    assert _prefab(result)["import"]["importer"] == "ply"
    assert "vmesh" in _suffixes(result)


def test_programmatic_imported_scene_imports_material_and_hierarchy(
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

    source = tmp_path / "arm.custom"
    source.write_bytes(b"custom arm")
    result = import_scene(
        scene,
        source=source,
        folder=tmp_path / "custom_arm",
        asset_id="robots/custom_arm",
        importer="custom",
    )
    prefab = _prefab(result)
    assert [node["name"] for node in prefab["nodes"]] == [
        "robot_root",
        "arm_link",
    ]
    assert prefab["nodes"][1]["parent"] == "robot_root"
    assert prefab["nodes"][1]["translation"] == [0.0, 0.5, 0.0]
    mesh_document = json.loads(
        (tmp_path / "custom_arm" / "meshes" / "link0.mesh.json").read_text(
            encoding="utf-8"
        )
    )
    # Materials name slots by their names in the source.
    assert mesh_document["materials"] == {
        "metal": "robots/custom_arm/materials/metal"
    }


def test_unknown_extensions_are_rejected(tmp_path: Path):
    source = tmp_path / "notes.txt"
    source.write_text("not a model", encoding="utf-8")
    with pytest.raises(AssetImportError, match="not a supported"):
        import_model(source, folder=tmp_path / "notes", asset_id="models/notes")


def test_dae_imports_with_textures_via_assimp_py(tmp_path: Path):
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

    result = import_model(
        dae, folder=tmp_path / "vampire", asset_id="models/vampire"
    )
    suffixes = set(_suffixes(result))
    assert {"mesh.json", "material_instance.json", "texture.json"} <= suffixes
    assert _prefab(result)["import"]["importer"] == "assimp"


def test_fbx_imports_with_hierarchy_via_assimp_py(tmp_path: Path):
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

    result = import_model(
        fbx, folder=tmp_path / "dragon", asset_id="models/dragon"
    )
    assert _suffixes(result).count("mesh.json") == 4
    assert len(_prefab(result)["nodes"]) >= 4


def test_corrupt_glb_leaves_no_folder(tmp_path: Path):
    bad = tmp_path / "broken.glb"
    bad.write_bytes(b"not a valid glb")
    folder = tmp_path / "assets" / "models" / "broken"

    with pytest.raises(AssetImportError):
        import_model(bad, folder=folder, asset_id="models/broken")
    assert not folder.exists()
    assert not folder.with_name("broken.importing").exists()


def test_cli_imports_native_and_python_read_models(tmp_path: Path):
    src_dir = tmp_path / "src"
    src_dir.mkdir()
    obj = _write_obj_with_mtl(src_dir)
    stl = _write_ascii_stl(src_dir / "link.stl")
    root = tmp_path / "assets"
    root.mkdir()

    assert (
        main(
            [
                "import",
                str(obj),
                "--asset-root",
                str(root),
                "--destination",
                "models/crate",
            ]
        )
        == 0
    )
    assert main(["import", str(stl), "--asset-root", str(root)]) == 0
    crate = json.loads(
        (root / "models/crate/crate.prefab.json").read_text(encoding="utf-8")
    )
    assert crate["id"] == "models/crate"
    link = json.loads(
        (root / "link/link.prefab.json").read_text(encoding="utf-8")
    )
    assert link["id"] == "link"
    # Importing into an existing folder needs --force, which replaces it.
    assert main(["import", str(stl), "--asset-root", str(root)]) == 1
    assert main(["import", str(stl), "--asset-root", str(root), "--force"]) == 0
