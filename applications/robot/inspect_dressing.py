"""Bakes one partition the way the server (planet) or `flat_bake.py` (flat)
does, into a scratch directory, and writes what each dressing stage made:

    <out>/stages.txt   timing, digest and output summary per module path
    <out>/stages.json  the same, with every call's digest
    <out>/<path>.png   each leaf stage's leaves (leaf_images.py)

python inspect_dressing.py face2_lod13_u6618_v7008 --out <dir>
python inspect_dressing.py --flat 4,4 --out <dir>
"""

import argparse
import json
import os
import re
import tempfile
from pathlib import Path

from engine.location.osm_gis import GlobalPosition
from engine.location.placement import Dressing
from engine.location.placement.leaf_images import leaf_stage_images
from engine.location.region_cache import DEFAULT_OSM_DATABASE_URL
from engine.pcg.module import Cook
from engine.pcg.tools.stages import stage_report, stage_rows
from engine.scene.world import TileIndex

from game_runtime import placement_config


def _bake_planet(key: str, storage: Path, database_url: str, cook: Cook):
    from engine.location.local_frame import EARTH_RADIUS_M
    from engine.location.region_cache import OsmRegionDbService
    from engine.pcg.bake import bake_partition
    from engine.pcg.domains.planet import PlanetDomain
    from engine.scene.planet import Planet
    from engine.scene.tile_sink import TileSink, partition_of

    from pcg import EARTH_WORLD, load_sites, load_world_config

    match = re.fullmatch(r"face(\d+)_lod(\d+)_u(\d+)_v(\d+)", key)
    if match is None:
        raise SystemExit(f"not a partition key: {key}")
    fid, lod, u, v = map(int, match.groups())
    osm = OsmRegionDbService.connect(database_url)
    world = load_world_config(EARTH_WORLD, database_url=database_url)
    world.check_engine_domain(PlanetDomain(EARTH_RADIUS_M, 17))
    sites = load_sites(world, memo_dir=storage / "pcg_memo")
    sink = TileSink(
        Planet(EARTH_RADIUS_M, 17, 8, str(storage)),
        world.domain,
        osm.features_for_tile(key).features,
        config=placement_config(),
        manifest_path=storage / f"{key}.json",
        context=osm.road_context_for_tile(key),
        cook=cook,
    )
    bake_partition(
        sites.runner,
        partition_of(TileIndex(fid, lod, u, v, 0)),
        sink,
        sites.realizers,
        engine_build="inspect",
    )


def _bake_flat(uv: str, storage: Path, database_url: str, cook: Cook):
    from flat_bake import bake
    from planet_walker import (
        BAKED_LATITUDE,
        BAKED_LONGITUDE,
        FLAT_PARTITION_LOD,
    )

    u, v = map(int, uv.split(","))
    bake(
        storage,
        GlobalPosition(BAKED_LATITUDE, BAKED_LONGITUDE, 0.0),
        [TileIndex(0, FLAT_PARTITION_LOD, u, v, 0)],
        database_url,
        cook=cook,
    )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("key", nargs="?", help="planet partition key")
    parser.add_argument("--flat", help="flat partition 'u,v' instead")
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    if (args.key is None) == (args.flat is None):
        parser.error("give a planet partition key or --flat u,v")

    paths = [p for p, _ in Dressing(placement_config()).modules() if p]
    cook = Cook(digest=True, capture=[p for p in paths if "." in p])
    database_url = os.environ.get(
        "VERNON_OSM_DATABASE_URL", DEFAULT_OSM_DATABASE_URL
    )
    storage = Path(tempfile.mkdtemp(prefix="inspect_dressing_"))
    if args.flat is not None:
        _bake_flat(args.flat, storage, database_url, cook)
    else:
        _bake_planet(args.key, storage, database_url, cook)

    args.out.mkdir(parents=True, exist_ok=True)
    report = stage_report(cook)
    (args.out / "stages.txt").write_text(report + "\n", encoding="utf-8")
    (args.out / "stages.json").write_text(
        json.dumps(stage_rows(cook), indent=1) + "\n", encoding="utf-8"
    )
    for path, images in leaf_stage_images(cook).items():
        for n, image in enumerate(images):
            suffix = f"_{n}" if len(images) > 1 else ""
            image.save(args.out / f"{path}{suffix}.png")
    print(report)
    print(f"[inspect] wrote {args.out}; scratch bake in {storage}")


if __name__ == "__main__":
    main()
