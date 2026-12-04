import json
from pathlib import Path

import numpy as np
import pytest
from engine.assets import cli, textures
from engine.assets.authoring import AssetImportError
from engine.assets.textures import CUBE_FACE_NAMES, TextureImport
from PIL import Image


def write_image(path: Path, value: int, size: int = 4) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    pixels = np.full((size, size, 4), value, dtype=np.uint8)
    Image.fromarray(pixels, "RGBA").save(path)
    return path


def write_bytes(path: Path, data: bytes = b"not an image") -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(data)
    return path


def write_lut(path: Path, size: int = 2) -> Path:
    axis = np.linspace(0.0, 1.0, size)
    blue, green, red = np.meshgrid(axis, axis, axis, indexing="ij")
    rows = np.stack([red, green, blue], axis=-1).reshape(-1, 3)
    body = "\n".join(" ".join(f"{v:.6f}" for v in row) for row in rows)
    path.write_text(f"LUT_3D_SIZE {size}\n{body}\n")
    return path


def faces(directory: Path, prefix: str = "") -> tuple[Path, ...]:
    return tuple(
        write_image(directory / f"{prefix}{index}.png", 40 * index)
        for index in range(len(CUBE_FACE_NAMES))
    )


def authored_files(root: Path) -> list[str]:
    return sorted(
        path.relative_to(root).as_posix()
        for path in root.rglob("*")
        if path.is_file()
    )


def manifest_of(path: Path) -> dict:
    return json.loads(path.read_text())


def test_2d_import_writes_schema_3_manifest_and_validates(tmp_path: Path):
    source = write_image(tmp_path / "Source.PNG", 255)
    root = tmp_path / "assets"

    manifest = textures.import_texture(
        TextureImport((source,)), root, Path("textures/environment")
    )

    assert manifest == root.resolve() / (
        "textures/environment/Source.texture.json"
    )
    assert manifest_of(manifest) == {
        "schema_version": 3,
        "type": "texture",
        "id": "textures/environment/Source",
        "dimension": "2d",
        "usage": "color",
        "source": "Source.PNG",
    }
    assert authored_files(root) == [
        "textures/environment/Source.PNG",
        "textures/environment/Source.texture.json",
    ]


def test_2d_array_keeps_layer_order(tmp_path: Path):
    sources = tuple(
        write_image(tmp_path / f"{name}.png", value)
        for name, value in (("dirt", 10), ("grass", 20), ("sand", 30))
    )
    root = tmp_path / "assets"

    manifest = textures.import_texture(
        TextureImport(sources, "2d_array", asset_id="landscape/layers"),
        root,
    )

    data = manifest_of(manifest)
    assert manifest.name == "layers.texture.json"
    assert data["dimension"] == "2d_array"
    assert data["layers"] == ["dirt.png", "grass.png", "sand.png"]


def test_layer_names_must_be_distinct(tmp_path: Path):
    first = write_image(tmp_path / "a" / "layer.png", 1)
    second = write_image(tmp_path / "b" / "layer.png", 2)
    with pytest.raises(AssetImportError, match="distinct"):
        textures.import_texture(
            TextureImport((first, second), "2d_array"), tmp_path / "assets"
        )


def test_cube_faces_are_renamed_by_face(tmp_path: Path):
    root = tmp_path / "assets"

    manifest = textures.import_texture(
        TextureImport(faces(tmp_path), "cube", asset_id="cubemaps/sky/day"),
        root,
        Path("cubemaps/sky"),
    )

    data = manifest_of(manifest)
    assert manifest == root.resolve() / "cubemaps/sky/day.texture.json"
    assert data["faces"] == {face: f"{face}.png" for face in CUBE_FACE_NAMES}
    for index, face in enumerate(CUBE_FACE_NAMES):
        copied = root / "cubemaps/sky" / f"{face}.png"
        assert copied.read_bytes() == (tmp_path / f"{index}.png").read_bytes()


def test_cube_array_prefixes_faces_per_cube(tmp_path: Path):
    sources = faces(tmp_path, "a") + faces(tmp_path, "b")

    manifest = textures.import_texture(
        TextureImport(sources, "cube_array", asset_id="probes"),
        tmp_path / "assets",
    )

    cubes = manifest_of(manifest)["cubes"]
    assert [cube["faces"]["negative_z"] for cube in cubes] == [
        "cube0_negative_z.png",
        "cube1_negative_z.png",
    ]


def test_equirect_cube_records_face_size(tmp_path: Path):
    panorama = write_image(tmp_path / "sky.png", 128, size=8)

    manifest = textures.import_texture(
        TextureImport((panorama,), "cube", size=4), tmp_path / "assets"
    )

    data = manifest_of(manifest)
    assert data["source"] == "panorama.png"
    assert data["size"] == 4
    assert data["id"] == "sky"


@pytest.mark.parametrize(
    ("count", "dimension", "size"),
    [
        (5, "cube", None),
        (12, "cube", None),
        (2, "cube", 4),
        (7, "cube_array", None),
    ],
)
def test_cube_source_counts_are_checked(
    tmp_path: Path, count: int, dimension: str, size: int | None
):
    sources = tuple(
        write_image(tmp_path / f"{index}.png", index) for index in range(count)
    )
    with pytest.raises(AssetImportError, match="[Cc]ube"):
        textures.import_texture(
            TextureImport(sources, dimension, size=size),
            tmp_path / "assets",
            validate=False,
        )


def test_3d_slices_atlas_and_lut(tmp_path: Path):
    root = tmp_path / "assets"
    slices = tuple(
        write_image(tmp_path / f"z{index}.png", index) for index in range(3)
    )
    atlas = write_image(tmp_path / "atlas.png", 7, size=8)
    lut = write_lut(tmp_path / "grade.cube")

    sliced = textures.import_texture(TextureImport(slices, "3d"), root)
    tiled = textures.import_texture(
        TextureImport((atlas,), "3d", tiles=(2, 2)), root
    )
    graded = textures.import_texture(TextureImport((lut,)), root)

    assert manifest_of(sliced)["slices"] == ["z0.png", "z1.png", "z2.png"]
    assert manifest_of(tiled)["tiles"] == [2, 2]
    assert manifest_of(graded) | {"source": None} == {
        "schema_version": 3,
        "type": "texture",
        "id": "grade",
        "dimension": "3d",
        "usage": "data",
        "source": None,
    }


def test_single_3d_image_needs_tiles(tmp_path: Path):
    atlas = write_image(tmp_path / "atlas.png", 7)
    with pytest.raises(AssetImportError, match="--tiles"):
        textures.import_texture(
            TextureImport((atlas,), "3d"), tmp_path / "assets"
        )


def test_lut_must_be_the_only_3d_source(tmp_path: Path):
    lut = write_lut(tmp_path / "grade.cube")
    with pytest.raises(AssetImportError, match="LUT"):
        textures.import_texture(
            TextureImport((lut,), "2d"), tmp_path / "assets"
        )


@pytest.mark.parametrize("name", ["sky.HDR", "sky.EXR"])
def test_hdr_sources_default_to_hdr_usage(tmp_path: Path, name: str):
    source = write_bytes(tmp_path / name)
    plan = textures.plan_texture(TextureImport((source,)))
    assert plan.usage == "hdr"


def test_several_sources_need_a_dimension(tmp_path: Path):
    sources = (
        write_image(tmp_path / "a.png", 1),
        write_image(tmp_path / "b.png", 2),
    )
    with pytest.raises(AssetImportError, match="--dimension"):
        textures.import_texture(TextureImport(sources), tmp_path / "assets")


@pytest.mark.parametrize("name", ["image.tga"])
def test_recognized_but_unimplemented_extensions_fail(
    tmp_path: Path, name: str
):
    source = write_bytes(tmp_path / name)
    with pytest.raises(AssetImportError, match="not implemented"):
        cli.import_asset(TextureImport((source,)), tmp_path / "assets")


def test_unknown_extension_fails(tmp_path: Path):
    source = write_bytes(tmp_path / "asset.unknown")
    with pytest.raises(AssetImportError, match="Unsupported"):
        cli.import_asset(TextureImport((source,)), tmp_path / "assets")


@pytest.mark.parametrize(
    ("destination", "message"),
    [(Path("../escape"), "relative"), (Path("/absolute"), "relative")],
)
def test_destination_must_stay_inside_asset_root(
    tmp_path: Path, destination: Path, message: str
):
    source = write_image(tmp_path / "color.png", 1)
    with pytest.raises(AssetImportError, match=message):
        textures.import_texture(
            TextureImport((source,)), tmp_path / "assets", destination
        )


def test_asset_id_must_be_normalized(tmp_path: Path):
    source = write_image(tmp_path / "color.png", 1)
    with pytest.raises(AssetImportError, match="normalized"):
        textures.import_texture(
            TextureImport((source,), asset_id="a//b"), tmp_path / "assets"
        )


def test_conflict_requires_force(tmp_path: Path):
    source = write_image(tmp_path / "color.png", 1)
    root = tmp_path / "assets"
    textures.import_texture(TextureImport((source,)), root)
    original = (root / "color.png").read_bytes()
    write_image(source, 2)

    with pytest.raises(AssetImportError, match="--force"):
        textures.import_texture(TextureImport((source,)), root)
    assert (root / "color.png").read_bytes() == original

    textures.import_texture(TextureImport((source,)), root, force=True)
    assert (root / "color.png").read_bytes() == source.read_bytes()


def test_reimporting_identical_content_is_a_no_op(tmp_path: Path):
    source = write_image(tmp_path / "color.png", 1)
    root = tmp_path / "assets"
    first = textures.import_texture(TextureImport((source,)), root)
    assert textures.import_texture(TextureImport((source,)), root) == first


def test_undecodable_texture_rolls_back_import(tmp_path: Path):
    source = write_bytes(tmp_path / "color.png")
    root = tmp_path / "assets"

    with pytest.raises(AssetImportError, match="validation"):
        textures.import_texture(TextureImport((source,)), root)
    assert authored_files(root) == []


def test_failed_forced_import_restores_previous_files(tmp_path: Path):
    source = write_image(tmp_path / "color.png", 1)
    root = tmp_path / "assets"
    manifest = textures.import_texture(TextureImport((source,)), root)
    before = {name: (root / name).read_bytes() for name in authored_files(root)}
    write_bytes(source)

    with pytest.raises(AssetImportError, match="validation"):
        textures.import_texture(
            TextureImport((source,), usage="linear"), root, force=True
        )
    assert {
        name: (root / name).read_bytes() for name in authored_files(root)
    } == before
    assert manifest_of(manifest)["usage"] == "color"


def test_undecodable_cube_face_rolls_back_every_face(tmp_path: Path):
    sources = faces(tmp_path)[:5] + (write_bytes(tmp_path / "bad.png"),)
    root = tmp_path / "assets"

    with pytest.raises(AssetImportError, match="validation"):
        textures.import_texture(TextureImport(sources, "cube"), root)
    assert authored_files(root) == []


def test_command_line_imports_and_reports_failures(
    tmp_path: Path, capsys: pytest.CaptureFixture[str]
):
    root = tmp_path / "assets"
    sources = [str(path) for path in faces(tmp_path)]

    assert (
        cli.main(
            [
                "import",
                *sources,
                "--asset-root",
                str(root),
                "--dimension",
                "cube",
            ]
        )
        == 0
    )
    assert capsys.readouterr().out.strip().endswith("0.texture.json")

    missing = str(tmp_path / "missing.png")
    assert cli.main(["import", missing, "--asset-root", str(root)]) == 1
    assert "does not exist" in capsys.readouterr().err
