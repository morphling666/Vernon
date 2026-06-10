from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.pbf_gis import LocalPbfGISClient
from engine.location.region_cache import (
    DEFAULT_OSM_DATABASE_URL,
    PostgresTileCacheStore,
    redact_database_url,
)

DEFAULT_LOD = 13
DEFAULT_FEATURE_KINDS = ("road", "water", "building", "landuse")
DEFAULT_FLUSH_INTERVAL = 1_000
DEFAULT_LOCATION_STORAGE = "flex_mem"
LOCATION_STORAGE_CHOICES = (
    "dense_file_array",
    "dense_mem_array",
    "flex_mem",
    "sparse_file_array",
    "sparse_mem_array",
    "sparse_mem_map",
)
FeatureBBox = tuple[float, float, float, float]


@dataclass(frozen=True)
class CacheTile:
    cache_key: str
    bbox: tuple[float, float, float, float]


@dataclass(frozen=True)
class StreamingCacheStats:
    features_seen: int
    cache_files_written: int
    flushes: int


def tile_cache_key(fid: int, lod: int, u_idx: int, v_idx: int) -> str:
    return f"face{fid}_lod{lod}_u{u_idx}_v{v_idx}"


def cache_tiles_for_feature_bboxes(
    feature_bboxes: list[FeatureBBox],
    lod: int,
) -> list[CacheTile]:
    tiles_by_index: dict[tuple[int, int, int], CacheTile] = {}
    for feature_bbox in feature_bboxes:
        tiles_by_index.update(_cache_tiles_for_feature_bbox(feature_bbox, lod))
    return [tiles_by_index[key] for key in sorted(tiles_by_index)]


def _cache_tiles_for_feature_bbox(
    feature_bbox: FeatureBBox,
    lod: int,
) -> dict[tuple[int, int, int], CacheTile]:
    from engine.scene.planet import Planet  # noqa: PLC0415

    # TODO: This bbox flood-fill is usable for normal city/country extracts,
    # but it is not identical to native layer rasterization. For exact coverage,
    # mirror Planet::rasterizeLayerPolygon: project actual feature geometry to
    # each cube face, clip to [-1, 1]^2, then derive covered tile ranges in
    # face-local coordinates.
    queue = deque(_seed_tiles_for_feature_bbox(feature_bbox, lod))
    visited: set[tuple[int, int, int]] = set()
    out: dict[tuple[int, int, int], CacheTile] = {}

    while queue:
        tile = queue.popleft()
        tile_index = (tile.fid, tile.u_idx, tile.v_idx)
        if tile_index in visited:
            continue
        visited.add(tile_index)

        tile_bbox = Planet.tile_latlon_bbox(tile)
        if not _tile_bbox_overlaps_feature_bbox(tile_bbox, feature_bbox):
            continue

        out[tile_index] = CacheTile(
            cache_key=tile_cache_key(
                tile.fid, tile.lod, tile.u_idx, tile.v_idx
            ),
            bbox=tile_bbox,
        )
        queue.extend(
            neighbor
            for neighbor in Planet.get_neighbor_tile_indices(tile)
            if (neighbor.fid, neighbor.u_idx, neighbor.v_idx) not in visited
        )
    return out


def _seed_tiles_for_feature_bbox(feature_bbox: FeatureBBox, lod: int):
    from engine.scene.planet import Planet, TileIndex  # noqa: PLC0415

    min_lat, min_lon, max_lat, max_lon = feature_bbox
    center_lat = (min_lat + max_lat) * 0.5
    center_lon = (min_lon + max_lon) * 0.5
    points = {
        (min_lat, min_lon),
        (min_lat, max_lon),
        (max_lat, min_lon),
        (max_lat, max_lon),
        (center_lat, center_lon),
    }

    seeds = []
    seen: set[tuple[int, int, int]] = set()
    for lat, lon in points:
        direction = GlobalPosition.gps_to_unit_from_degrees(lat, lon)
        fid, u_idx, v_idx = Planet.map_to_tile(direction, lod)
        tile_index = (int(fid), int(u_idx), int(v_idx))
        if tile_index not in seen:
            seen.add(tile_index)
            seeds.append(
                TileIndex(tile_index[0], lod, tile_index[1], tile_index[2], 0)
            )
    return seeds


def _tile_bbox_overlaps_feature_bbox(
    tile_bbox: tuple[float, float, float, float],
    feature_bbox: FeatureBBox,
) -> bool:
    min_lon, min_lat, max_lon, max_lat = tile_bbox
    feature_min_lat, feature_min_lon, feature_max_lat, feature_max_lon = (
        feature_bbox
    )
    return not (
        max_lon < feature_min_lon
        or min_lon > feature_max_lon
        or max_lat < feature_min_lat
        or min_lat > feature_max_lat
    )


def resolve_pbf_paths(
    pbf_paths: list[str | Path] | None,
    pbf_dir: str | Path | None,
    use_all: bool,
) -> list[str]:
    if use_all:
        root = Path(pbf_dir) if pbf_dir is not None else Path(".")
        paths = sorted(root.glob("*.osm.pbf"))
        if not paths:
            raise ValueError(f"no .osm.pbf files found in {root}")
        return [str(path) for path in paths]
    if not pbf_paths:
        raise ValueError("provide --pbf PATH [PATH ...] or --all")
    return [str(Path(path)) for path in pbf_paths]


class TileCacheStore(Protocol):
    def init_schema(self) -> None:
        pass

    def has_tile(self, cache_key: str) -> bool:
        pass

    def flush_pending(
        self, pending: dict[str, tuple[object, list[GISFeature]]]
    ) -> int:
        pass

    def close(self) -> None:
        pass


def _coerce_store(
    store_or_url: TileCacheStore | str,
) -> tuple[TileCacheStore, bool]:
    if isinstance(store_or_url, str):
        return PostgresTileCacheStore.connect(store_or_url), True
    return store_or_url, False


def generate_cache_files_from_pbf_quiet(
    client: LocalPbfGISClient,
    store_or_url: TileCacheStore | str,
    lod: int,
    feature_kinds: set[str] | None = None,
    flush_interval: int = DEFAULT_FLUSH_INTERVAL,
    skip_existing: bool = False,
) -> StreamingCacheStats:
    store, should_close = _coerce_store(store_or_url)
    pending = {}
    skipped = set()
    features_seen = 0
    cache_files_written = 0
    flushes = 0

    try:
        store.init_schema()
        print(
            "[index] pyosmium is building native indexes; large extracts can "
            "take minutes before the first feature",
            flush=True,
        )

        def handle_feature(feature, feature_bbox) -> None:
            nonlocal features_seen, cache_files_written, flushes
            features_seen += 1
            if features_seen == 1:
                print(
                    f"[stream] first feature: {feature.kind} "
                    f"{feature.osm_type}/{feature.osm_id}",
                    flush=True,
                )
            for tile in cache_tiles_for_feature_bboxes([feature_bbox], lod):
                if skip_existing and store.has_tile(tile.cache_key):
                    skipped.add(tile.cache_key)
                    continue
                _tile, features = pending.setdefault(tile.cache_key, (tile, []))
                features.append(feature)

            if features_seen % flush_interval == 0:
                cache_files_written += store.flush_pending(pending)
                pending.clear()
                flushes += 1
                print(
                    f"[progress] parsed {features_seen} features, "
                    f"updated {cache_files_written} cache rows",
                    flush=True,
                )

        client.process_features_with_bboxes(handle_feature, feature_kinds)

        if pending:
            cache_files_written += store.flush_pending(pending)
            flushes += 1

        if skipped:
            print(f"[skip] {len(skipped)} existing cache rows", flush=True)
        return StreamingCacheStats(features_seen, cache_files_written, flushes)
    finally:
        if should_close:
            store.close()


def build_parser():
    parser = argparse.ArgumentParser(
        description=(
            "Generate Vernon OSM region-cache rows in Postgres "
            "with quiet progress output."
        )
    )
    parser.add_argument(
        "--pbf",
        type=Path,
        nargs="+",
        help="One or more input .osm.pbf files.",
    )
    parser.add_argument(
        "--pbf-dir",
        type=Path,
        help="Directory scanned for *.osm.pbf when --all is set.",
    )
    parser.add_argument(
        "--all",
        action="store_true",
        help="Use all *.osm.pbf files under --pbf-dir, or current directory.",
    )
    parser.add_argument(
        "--database-url",
        default=DEFAULT_OSM_DATABASE_URL,
        help=(
            "Postgres database URL. Default: "
            f"{redact_database_url(DEFAULT_OSM_DATABASE_URL)}"
        ),
    )
    parser.add_argument(
        "--lod",
        type=int,
        default=DEFAULT_LOD,
        help=f"Terrain chunk LOD to generate. Default: {DEFAULT_LOD}.",
    )
    parser.add_argument(
        "--feature-kinds",
        nargs="+",
        choices=DEFAULT_FEATURE_KINDS,
        help="Feature kinds to cache. Default: all supported kinds.",
    )
    parser.add_argument(
        "--skip-existing",
        action="store_true",
        help="Do not regenerate rows that already exist.",
    )
    parser.add_argument(
        "--clear-db",
        action="store_true",
        help="Clear all existing terrain_osm_tiles rows before importing.",
    )
    parser.add_argument(
        "--flush-interval",
        type=int,
        default=DEFAULT_FLUSH_INTERVAL,
        help=(
            "Number of parsed features between cache flushes. "
            f"Default: {DEFAULT_FLUSH_INTERVAL}."
        ),
    )
    parser.add_argument(
        "--location-storage",
        choices=LOCATION_STORAGE_CHOICES,
        default=DEFAULT_LOCATION_STORAGE,
        help=(
            "pyosmium node-location storage backend. Disk-backed storage is "
            "safer for large country extracts. "
            f"Default: {DEFAULT_LOCATION_STORAGE}."
        ),
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    pbf_paths = resolve_pbf_paths(args.pbf, args.pbf_dir, args.all)

    feature_kinds = set(args.feature_kinds) if args.feature_kinds else None
    print(
        f"[start] quiet streaming {len(pbf_paths)} PBF file(s) "
        f"at lod {args.lod} to {redact_database_url(args.database_url)}",
        flush=True,
    )
    store = PostgresTileCacheStore.connect(args.database_url)
    try:
        if args.clear_db:
            print(
                "[clear] clearing existing Postgres OSM cache rows",
                flush=True,
            )
            store.clear()
        stats = StreamingCacheStats(0, 0, 0)
        for path in pbf_paths:
            size_mb = Path(path).stat().st_size / (1024 * 1024)
            print(f"[parse] {path} ({size_mb:.1f} MiB)", flush=True)
            print(
                f"[storage] node locations: {args.location_storage}",
                flush=True,
            )
            client = LocalPbfGISClient(
                path, location_storage=args.location_storage
            )
            current = generate_cache_files_from_pbf_quiet(
                client,
                store,
                args.lod,
                feature_kinds=feature_kinds,
                flush_interval=args.flush_interval,
                skip_existing=args.skip_existing,
            )
            stats = StreamingCacheStats(
                features_seen=stats.features_seen + current.features_seen,
                cache_files_written=(
                    stats.cache_files_written + current.cache_files_written
                ),
                flushes=stats.flushes + current.flushes,
            )
    finally:
        store.close()
    print(
        f"[done] parsed {stats.features_seen} features; "
        f"updated {stats.cache_files_written} cache rows "
        f"in {stats.flushes} flushes to "
        f"{redact_database_url(args.database_url)}",
        flush=True,
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
