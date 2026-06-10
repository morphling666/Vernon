import json
import tempfile
import unittest
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

from engine.location.osm_gis import GISFeature
from engine.location.region_cache import PostgresTileCacheStore
from engine.location.scripts.generate_osm_cache_quiet import (
    build_parser as build_quiet_parser,
)
from engine.location.scripts.generate_osm_cache_quiet import (
    cache_tiles_for_feature_bboxes,
    generate_cache_files_from_pbf_quiet,
    resolve_pbf_paths,
    tile_cache_key,
)


class CountingClient:
    def __init__(self, features=None):
        self._features = features

    def process_features_with_bboxes(self, callback, feature_kinds=None):
        for feature in self._features or []:
            callback(feature, (30.0, 120.0, 30.01, 120.01))


class FakeSyncTransaction:
    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        return None


class FakeCursor:
    def __init__(self, row):
        self._row = row

    def fetchone(self):
        return self._row


class FakePostgresConnection:
    def __init__(self):
        self.tiles = {}
        self.executed_sql = []
        self.closed = False

    def transaction(self):
        return FakeSyncTransaction()

    def execute(self, sql, args=()):
        self.executed_sql.append(sql)
        if sql.lstrip().startswith("TRUNCATE terrain_osm_tiles"):
            self.tiles.clear()
            return FakeCursor(None)
        if sql.lstrip().startswith("SELECT features_json"):
            face, lod, u_idx, v_idx = args
            row = self.tiles.get((face, lod, u_idx, v_idx))
            features_json = None if row is None else row["features_json"]
            return FakeCursor(None if row is None else (features_json,))
        if sql.lstrip().startswith("SELECT 1"):
            face, lod, u_idx, v_idx = args
            return FakeCursor(
                (1,) if (face, lod, u_idx, v_idx) in self.tiles else None
            )
        if sql.lstrip().startswith("INSERT INTO terrain_osm_tiles"):
            face, lod, u_idx, v_idx, cache_key, features_json = args
            self.tiles[(face, lod, u_idx, v_idx)] = {
                "cache_key": cache_key,
                "features_json": features_json,
            }
        return FakeCursor(None)

    def close(self):
        self.closed = True


class FakeQuietStore:
    def __init__(self):
        self.rows = {}
        self.cache_files_written = 0
        self.schema_initialized = False

    def init_schema(self):
        self.schema_initialized = True

    def has_tile(self, cache_key):
        return cache_key in self.rows

    def flush_pending(self, pending):
        for cache_key, (_tile, features) in pending.items():
            existing = self.rows.get(cache_key, [])
            seen = {
                (feature.kind, feature.osm_type, feature.osm_id)
                for feature in existing
            }
            merged = [*existing]
            for feature in features:
                key = (feature.kind, feature.osm_type, feature.osm_id)
                if key not in seen:
                    seen.add(key)
                    merged.append(feature)
            self.rows[cache_key] = merged
        self.cache_files_written += len(pending)
        return len(pending)

    def close(self):
        return None


def _feature(kind: str, osm_id: int) -> GISFeature:
    tags = {"highway": "residential"} if kind == "road" else {kind: "yes"}
    return GISFeature(
        kind=kind,
        osm_type="way",
        osm_id=osm_id,
        tags=tags,
        geometry_type="line",
        coordinates=[(30.0, 120.0), (30.01, 120.01)],
    )


class GenerateOsmCacheTest(unittest.TestCase):
    def test_tile_cache_key_matches_region_cache_naming(self):
        self.assertEqual(
            tile_cache_key(2, 13, 123, 456),
            "face2_lod13_u123_v456",
        )

    def test_quiet_generator_can_use_direct_pbf_callback_path(self):
        client = CountingClient([_feature("road", 1), _feature("water", 2)])
        out = StringIO()
        store = FakeQuietStore()

        with redirect_stdout(out):
            stats = generate_cache_files_from_pbf_quiet(
                client,
                store,
                lod=13,
                flush_interval=1,
            )

        self.assertEqual(stats.features_seen, 2)
        self.assertIn("[progress]", out.getvalue())
        self.assertNotIn("[write]", out.getvalue())

    def test_postgres_store_initializes_tile_cache_schema(self):
        connection = FakePostgresConnection()
        store = PostgresTileCacheStore(connection)

        try:
            store.init_schema()
        finally:
            store.close()

        self.assertTrue(
            any(
                "CREATE TABLE IF NOT EXISTS terrain_osm_tiles" in sql
                for sql in connection.executed_sql
            )
        )
        self.assertTrue(connection.closed)

    def test_postgres_store_merges_tile_features_by_osm_identity(self):
        connection = FakePostgresConnection()
        store = PostgresTileCacheStore(connection)

        try:
            first = store.flush_pending(
                {
                    "face2_lod13_u123_v456": (
                        None,
                        [_feature("road", 1)],
                    )
                }
            )
            second = store.flush_pending(
                {
                    "face2_lod13_u123_v456": (
                        None,
                        [_feature("water", 2), _feature("road", 1)],
                    )
                }
            )
        finally:
            store.close()

        payload = json.loads(
            connection.tiles[(2, 13, 123, 456)]["features_json"]
        )
        self.assertEqual(first, 1)
        self.assertEqual(second, 1)
        self.assertEqual(
            [(item["kind"], item["osm_id"]) for item in payload],
            [("road", 1), ("water", 2)],
        )

    def test_postgres_store_can_clear_tile_cache_table(self):
        connection = FakePostgresConnection()
        connection.tiles[(2, 13, 123, 456)] = {
            "cache_key": "face2_lod13_u123_v456",
            "features_json": "[]",
        }
        store = PostgresTileCacheStore(connection)

        try:
            store.clear()
        finally:
            store.close()

        self.assertEqual(connection.tiles, {})
        self.assertTrue(
            any(
                "TRUNCATE terrain_osm_tiles" in sql
                for sql in connection.executed_sql
            )
        )

    def test_quiet_parser_accepts_clear_db_flag(self):
        args = build_quiet_parser().parse_args(
            ["--pbf", "china.osm.pbf", "--clear-db"]
        )

        self.assertTrue(args.clear_db)

    def test_cache_tiles_for_feature_bboxes_discovers_overlapping_tiles(self):
        tiles = cache_tiles_for_feature_bboxes(
            [(31.0, 121.0, 31.3, 121.4)],
            lod=8,
        )

        self.assertGreater(len(tiles), 1)
        cache_keys = {tile.cache_key for tile in tiles}
        self.assertEqual(len(cache_keys), len(tiles))
        self.assertTrue(
            all(
                _bbox_overlap_latlon(tile.bbox, (31.0, 121.0, 31.3, 121.4))
                for tile in tiles
            )
        )

    def test_resolve_pbf_paths_accepts_explicit_paths_or_all_in_directory(self):
        with tempfile.TemporaryDirectory() as pbf_dir:
            first = f"{pbf_dir}/a.osm.pbf"
            second = f"{pbf_dir}/b.osm.pbf"
            ignored = f"{pbf_dir}/notes.txt"
            for path in (first, second, ignored):
                with open(path, "w", encoding="utf-8"):
                    pass

            self.assertEqual(
                resolve_pbf_paths([first], None, False),
                [str(Path(first))],
            )
            self.assertEqual(
                resolve_pbf_paths(None, pbf_dir, True),
                [str(Path(first)), str(Path(second))],
            )


def _bbox_overlap_latlon(
    tile_bbox: tuple[float, float, float, float],
    feature_bbox: tuple[float, float, float, float],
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


if __name__ == "__main__":
    unittest.main()
