"""The prop catalog draws every label the robot's content places: placement
assets, service site footprints, and the ground cover its spawn fields grow."""

import json

from engine.location import placement as p
from engine.pcg.graphs import load_site_specs

from game_runtime import FLOWER_LABELS
from pcg.content import SITES
from placement_content import PLACEMENT_PROPS, load_placement_content


def _catalog() -> dict:
    return json.loads(PLACEMENT_PROPS.read_text(encoding="utf-8"))


def test_every_mesh_exists():
    catalog = _catalog()
    root = PLACEMENT_PROPS.parent / catalog["mesh_root"]
    missing = [
        label
        for label, prop in catalog["props"].items()
        if not (root / prop["mesh"]).is_file()
    ]
    assert not missing


def test_every_placed_label_has_a_mesh():
    props = _catalog()["props"]
    assets = load_placement_content().theme_library.assets
    assert sorted(set(assets) - set(props)) == []
    footprints = {
        site.footprint_label
        for site in load_site_specs(SITES).sites
        if site.footprint_label
    }
    assert sorted(footprints - set(props)) == []


def test_ground_cover_grows_what_the_spawn_fields_name():
    catalog = _catalog()
    cover = catalog["ground_cover"]
    for key in ("lawn_short", "lawn_long", "tall"):
        assert cover[key]["prop"] in catalog["props"]
    flowers = cover["flowers"]
    assert all(f["prop"] in catalog["props"] for f in flowers)
    assert tuple(f["spawn_label"] for f in flowers) == FLOWER_LABELS
    assert cover["encounter_category"] == p.SpawnCategory.MONSTER.value
    assert cover["meadow_category"] == p.SpawnCategory.VEGETATION.value
