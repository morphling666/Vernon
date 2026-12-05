"""Bakes the server's Pudong OSM onto the flat landscape `planet_walker.py
--flat` walks.

The OSM tiles are the server's Postgres cache, laid on the landscape through
the tangent plane at the baked anchor; the sites and dressing are the
server's. Each partition bakes once: a partition with a manifest is skipped,
and rebaking one goes to a fresh --storage.
"""

import argparse
import os
import time
from pathlib import Path

from engine.location.flat_osm import FlatOsm
from engine.location.osm_gis import GlobalPosition
from engine.location.osm_source import PostgresTileStore
from engine.location.region_cache import DEFAULT_OSM_DATABASE_URL
from engine.pcg.bake import bake_partition
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.feature import Capability
from engine.pcg.module import Cook
from engine.pcg.world import World
from engine.scene.flat_world import FlatWorld
from engine.scene.tile_sink import TileSink, partition_of
from engine.scene.world import TileIndex

from game_runtime import placement_config
from pcg import load_sites
from planet_walker import (
    BAKED_LATITUDE,
    BAKED_LONGITUDE,
    FLAT_LENGTH_M,
    FLAT_LOD_NUM,
    FLAT_PARTITION_LOD,
    FLAT_TERRAIN_DATA,
    RESOLUTION_POWER,
)

# The earth world's, so the flat sites read what the server's do.
CAPABILITIES = (
    Capability.POIS,
    Capability.WALKABILITY,
    Capability.LANDUSE,
    Capability.BUILDINGS,
)


def central_partitions(side: int) -> list[TileIndex]:
    """The `side` x `side` partitions around the landscape's center."""
    middle = 1 << (FLAT_PARTITION_LOD - 1)
    span = range(middle - side // 2, middle + (side + 1) // 2)
    return [
        TileIndex(0, FLAT_PARTITION_LOD, u, v, 0) for u in span for v in span
    ]


def manifest_path(storage: Path, tile: TileIndex) -> Path:
    return (
        storage
        / "surface0_manifest"
        / f"lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}.json"
    )


def bake(
    storage: Path,
    center: GlobalPosition,
    partitions: list[TileIndex],
    database_url: str,
    cook: Cook | None = None,
) -> None:
    domain = FlatDomain(FLAT_LENGTH_M, FLAT_LOD_NUM)
    store = PostgresTileStore(database_url)
    try:
        osm = FlatOsm.load(store, domain, center)
    finally:
        store.close()
    print(
        f"[osm] {len(osm.records)} features on the "
        f"{FLAT_LENGTH_M:.0f} m landscape"
    )
    world = World(
        world_id="pudong_flat",
        seed=1,
        real_world=True,
        domain=domain,
        partition_lod=FLAT_PARTITION_LOD,
        source=osm.source(CAPABILITIES),
        graphs=("sites",),
    )
    sites = load_sites(world, memo_dir=storage / "pcg_memo")
    tiles = FlatWorld(
        FLAT_LENGTH_M,
        FLAT_LOD_NUM,
        RESOLUTION_POWER,
        str(storage),
        projection=osm.projection,
    )
    config = placement_config()
    for tile in partitions:
        marker = manifest_path(storage, tile)
        if marker.exists():
            print(f"[pcg] {marker.stem} is baked")
            continue
        partition = partition_of(tile)
        sink = TileSink(
            tiles,
            domain,
            osm.features(partition),
            config=config,
            manifest_path=marker,
            context=osm.road_context(partition),
            cook=cook,
        )
        start = time.perf_counter()
        result = bake_partition(
            sites.runner,
            partition,
            sink,
            sites.realizers,
            engine_build=os.environ.get("VERNON_ENGINE_BUILD", ""),
        )
        print(
            f"[pcg] {marker.stem}: {len(sink.features)} features, "
            f"{len(result.sites.owned)} sites, {len(result.meshes)} meshes, "
            f"{time.perf_counter() - start:.1f} s"
        )


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--lat", type=float, default=BAKED_LATITUDE)
    parser.add_argument("--lon", type=float, default=BAKED_LONGITUDE)
    parser.add_argument("--storage", type=Path, default=FLAT_TERRAIN_DATA)
    parser.add_argument(
        "--side",
        type=int,
        default=2,
        help="partitions per side around the center to bake, 1 km each",
    )
    args = parser.parse_args()
    bake(
        args.storage,
        GlobalPosition(args.lat, args.lon, 0.0),
        central_partitions(args.side),
        os.environ.get("VERNON_OSM_DATABASE_URL", DEFAULT_OSM_DATABASE_URL),
    )


if __name__ == "__main__":
    main()
