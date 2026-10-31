"""The robot's placement content: the kit assets OSM dressing may place and
the theme recipes that place them (assets/placement/)."""

from pathlib import Path

from engine.location.placement import PlacementConfig

PLACEMENT_DIR = Path(__file__).resolve().parent / "assets" / "placement"
PLACEMENT_ASSETS = PLACEMENT_DIR / "assets.yaml"
PLACEMENT_THEMES = PLACEMENT_DIR / "themes.yaml"
# The meshes the engine draws the placed labels with (terrain/prop_catalog.h).
PLACEMENT_PROPS = PLACEMENT_DIR / "props.json"


def load_placement_content() -> PlacementConfig:
    """Engine placement defaults with the robot's assets and themes, before
    any gameplay policies."""
    return PlacementConfig.load(
        asset_path=PLACEMENT_ASSETS, theme_path=PLACEMENT_THEMES
    )
