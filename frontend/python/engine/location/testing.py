"""Placement content for engine tests.

The engine ships no assets or themes (apps do), so its tests load a fixture
library: a snapshot of the robot's content, free to drift from it.
"""

from __future__ import annotations

from pathlib import Path

from engine.location.placement.config import ContentPaths, PlacementConfig

TEST_CONTENT_DIR = Path(__file__).resolve().parent / "tests" / "data"
TEST_ASSETS = TEST_CONTENT_DIR / "placement_assets.yaml"
TEST_THEMES = TEST_CONTENT_DIR / "placement_themes.yaml"


def _with(base: Path, extra: ContentPaths) -> list[Path]:
    if extra is None:
        return [base]
    if isinstance(extra, (str, Path)):
        return [base, Path(extra)]
    return [base, *map(Path, extra)]


def content_config(
    globals_path: str | None = None,
    asset_path: ContentPaths = None,
    theme_path: ContentPaths = None,
    **fields,
) -> PlacementConfig:
    """`PlacementConfig.load` over the fixture content, with `asset_path` and
    `theme_path` overlaid on it and `fields` set after."""
    cfg = PlacementConfig.load(
        globals_path=globals_path,
        asset_path=_with(TEST_ASSETS, asset_path),
        theme_path=_with(TEST_THEMES, theme_path),
    )
    for name, value in fields.items():
        if not hasattr(cfg, name):
            raise AttributeError(f"PlacementConfig has no field {name!r}")
        setattr(cfg, name, value)
    return cfg
