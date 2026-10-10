"""Export the OSM tiles a partition context reads into a golden fixture.

    python -m engine.location.scripts.export_pcg_fixture \
        --out engine/location/tests/assets/pcg/earth_tiles \
        --partition s2_l13_u6561_v6978 --latlon 31.2397,121.4998

Writes one `<tile_key>.json.gz` per tile (deterministic bytes) and prints the
partition keys, for use with an `osm_fixture` world.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from engine.location.osm_source import (
    DEFAULT_TILE_LOD,
    PostgresTileStore,
    tile_key,
    tiles_for_cells,
    write_fixture_tile,
)
from engine.location.region_cache import (
    DEFAULT_OSM_DATABASE_URL,
    redact_database_url,
)
from engine.pcg.context.partition import ContextConfig, context_cells
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.sources.basic import EmptySource
from engine.pcg.world import World

DEFAULT_RADIUS_M = 6371000.0
DEFAULT_LOD_NUM = 17


def _parse_latlon(text: str) -> tuple[float, float]:
    lat, lon = (float(part) for part in text.split(","))
    return lat, lon


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, required=True)
    parser.add_argument("--partition", nargs="*", default=[])
    parser.add_argument(
        "--latlon",
        nargs="*",
        default=[],
        type=_parse_latlon,
        help="lat,lon points; each selects the partition containing it",
    )
    parser.add_argument("--partition-lod", type=int, default=DEFAULT_TILE_LOD)
    parser.add_argument(
        "--margin-m",
        type=float,
        default=ContextConfig().margin_m,
        help="context margin; graphs such as sites read further than the "
        "default (see engine.pcg.graphs.context_config)",
    )
    parser.add_argument("--radius-m", type=float, default=DEFAULT_RADIUS_M)
    parser.add_argument("--lod-num", type=int, default=DEFAULT_LOD_NUM)
    parser.add_argument("--database-url", default=DEFAULT_OSM_DATABASE_URL)
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    domain = PlanetDomain(args.radius_m, args.lod_num)
    partitions = {CellKey.parse(text) for text in args.partition}
    for lat, lon in args.latlon:
        q = domain.latlon_to_canonical(np.array([lat]), np.array([lon]))
        partitions.update(cells_of(q, args.partition_lod))
    if not partitions:
        raise SystemExit("give at least one --partition or --latlon")

    # Context loading only needs the domain, so a sourceless world suffices.
    world = World("export", 0, True, domain, args.partition_lod, EmptySource())
    config = ContextConfig(margin_m=args.margin_m)
    cells = sorted(
        {c for p in partitions for c in context_cells(world, p, config)}
    )
    keys = [tile_key(t) for t in tiles_for_cells(cells, DEFAULT_TILE_LOD)]
    store = PostgresTileStore(args.database_url)
    try:
        payloads = store.load(keys)
    finally:
        store.close()
    for key in keys:
        if key in payloads:
            write_fixture_tile(args.out, key, payloads[key])
    print(
        f"[export] {len(payloads)}/{len(keys)} tiles from "
        f"{redact_database_url(args.database_url)} -> {args.out}"
    )
    for partition in sorted(partitions):
        print(f"[partition] {partition}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
