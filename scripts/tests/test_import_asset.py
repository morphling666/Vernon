import json
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import import_asset  # noqa: E402


def make_source(tmp_path: Path, name: str = "Source.PNG") -> Path:
    source = tmp_path / name
    source.write_bytes(b"image bytes")
    return source


def make_cubemap_sources(tmp_path: Path) -> dict[str, Path]:
    sources = {}
    for index, face in enumerate(import_asset.CUBEMAP_FACE_NAMES):
        source = tmp_path / f"{face}.PNG"
        source.write_bytes(f"face {index}".encode())
        sources[face] = source
    return sources


def test_texture_import_copies_source_and_writes_manifest(tmp_path: Path):
    source = make_source(tmp_path)
    asset_root = tmp_path / "assets"

    manifest = import_asset.import_asset(
        source,
        asset_root,
        destination=Path("textures/environment"),
        no_cook=True,
    )

    copied = asset_root / "textures/environment/Source.PNG"
    assert copied.read_bytes() == b"image bytes"
    data = json.loads(manifest.read_text())
    assert data["type"] == "texture"
    assert data["id"] == "textures/environment/Source"
    assert data["source"] == "Source.PNG"
    assert data["streaming"] == "auto"
    assert data["import"]["generate_mips"] is True


@pytest.mark.parametrize("name", ["model.glb", "model.OBJ", "image.tga"])
def test_recognized_but_unimplemented_extensions_fail(
    tmp_path: Path, name: str
):
    source = make_source(tmp_path, name)
    with pytest.raises(import_asset.AssetImportError, match="not implemented"):
        import_asset.import_asset(source, tmp_path / "assets", no_cook=True)


def test_unknown_extension_fails(tmp_path: Path):
    source = make_source(tmp_path, "asset.unknown")
    with pytest.raises(import_asset.AssetImportError, match="Unsupported"):
        import_asset.import_asset(source, tmp_path / "assets", no_cook=True)


def test_destination_must_stay_inside_asset_root(tmp_path: Path):
    source = make_source(tmp_path)
    with pytest.raises(import_asset.AssetImportError, match="relative"):
        import_asset.import_asset(
            source,
            tmp_path / "assets",
            destination=Path("../escape"),
            no_cook=True,
        )


def test_conflict_requires_force(tmp_path: Path):
    source = make_source(tmp_path, "color.png")
    asset_root = tmp_path / "assets"
    import_asset.import_asset(source, asset_root, no_cook=True)
    source.write_bytes(b"changed")

    with pytest.raises(import_asset.AssetImportError, match="--force"):
        import_asset.import_asset(source, asset_root, no_cook=True)
    assert (asset_root / "color.png").read_bytes() == b"image bytes"

    import_asset.import_asset(source, asset_root, force=True, no_cook=True)
    assert (asset_root / "color.png").read_bytes() == b"changed"


def test_cooker_failure_rolls_back_import(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    source = make_source(tmp_path, "color.png")
    asset_root = tmp_path / "assets"
    monkeypatch.setattr(
        import_asset,
        "_cook_texture",
        lambda *args: (_ for _ in ()).throw(
            import_asset.AssetImportError("Texture cooker failed")
        ),
    )

    with pytest.raises(import_asset.AssetImportError, match="failed"):
        import_asset.import_asset(source, asset_root, no_cook=False)
    assert not (asset_root / "color.png").exists()
    assert not (asset_root / "color.texture.json").exists()


def test_import_calls_pybind_cooker(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    source = make_source(tmp_path, "color.png")
    asset_root = tmp_path / "assets"
    calls = []
    monkeypatch.setattr(
        import_asset,
        "_cook_texture",
        lambda manifest, root: calls.append((manifest, root)),
    )

    manifest = import_asset.import_asset(source, asset_root, no_cook=False)
    assert calls == [(manifest, asset_root.resolve())]


def test_cubemap_import_copies_six_faces_and_writes_manifest(tmp_path: Path):
    sources = make_cubemap_sources(tmp_path)
    asset_root = tmp_path / "assets"

    manifest = import_asset.import_cubemap(
        sources,
        asset_root,
        destination=Path("cubemaps/sky"),
        asset_id="cubemaps/sky/day",
        no_cook=True,
    )

    data = json.loads(manifest.read_text())
    assert manifest == asset_root / "cubemaps/sky/day.cubemap.json"
    assert data["type"] == "cubemap"
    assert data["id"] == "cubemaps/sky/day"
    assert list(data["sources"]) == list(import_asset.CUBEMAP_FACE_NAMES)
    for index, face in enumerate(import_asset.CUBEMAP_FACE_NAMES):
        copied = asset_root / "cubemaps/sky" / f"{face}.png"
        assert copied.read_bytes() == f"face {index}".encode()
        assert data["sources"][face] == copied.name


def test_cubemap_import_calls_pybind_cooker(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
):
    sources = make_cubemap_sources(tmp_path)
    asset_root = tmp_path / "assets"
    calls = []
    monkeypatch.setattr(
        import_asset,
        "_cook_cubemap",
        lambda manifest, root: calls.append((manifest, root)),
    )

    manifest = import_asset.import_cubemap(sources, asset_root, no_cook=False)
    assert calls == [(manifest, asset_root.resolve())]
