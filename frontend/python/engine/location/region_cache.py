"""Postgres OSM region cache keyed by terrain chunk."""

from __future__ import annotations

import importlib
import json
import re
from dataclasses import dataclass

from engine.location.osm_gis import GISFeature

DEFAULT_OSM_DATABASE_URL = "postgres://xinyuy:123@localhost/robot_terrain_db"
_TILE_CACHE_KEY_RE = re.compile(
    r"^face(?P<face>\d+)_lod(?P<lod>\d+)_u(?P<u>\d+)_v(?P<v>\d+)$"
)


def redact_database_url(database_url: str) -> str:
    if "@" not in database_url or ":" not in database_url.partition("@")[0]:
        return database_url
    prefix, _at, suffix = database_url.partition("@")
    scheme_user, _colon, _password = prefix.rpartition(":")
    return f"{scheme_user}:***@{suffix}"


@dataclass
class RegionFetchResult:
    features: list[GISFeature]
    cache_key: str
    was_cached: bool


class OsmRegionDbService:
    def __init__(self, connection):
        self._connection = connection

    @classmethod
    def connect(
        cls, database_url: str = DEFAULT_OSM_DATABASE_URL
    ) -> "OsmRegionDbService":
        psycopg = importlib.import_module("psycopg")
        return cls(psycopg.connect(database_url))

    def features_for_tile(self, cache_key: str) -> RegionFetchResult:
        """Return precomputed tile features by deterministic terrain key."""
        cursor = self._connection.execute(
            """
            SELECT features_json
            FROM terrain_osm_tiles
            WHERE cache_key = %s
            """,
            (cache_key,),
        )
        row = cursor.fetchone()
        if row is None:
            return RegionFetchResult([], cache_key, False)
        return RegionFetchResult(
            [_feature_from_dict(item) for item in _row_features_json(row)],
            cache_key,
            True,
        )

    def road_context_for_tile(self, cache_key: str) -> list[GISFeature]:
        """The highways of the eight tiles around `cache_key`'s on its face,
        which a road network needs to meet its neighbours' at the seams."""
        match = _TILE_CACHE_KEY_RE.match(cache_key)
        if match is None:
            return []
        face, lod = int(match["face"]), int(match["lod"])
        u, v = int(match["u"]), int(match["v"])
        seen: set[int] = set()
        context: list[GISFeature] = []
        for du in (-1, 0, 1):
            for dv in (-1, 0, 1):
                if (du, dv) == (0, 0) or u + du < 0 or v + dv < 0:
                    continue
                key = f"face{face}_lod{lod}_u{u + du}_v{v + dv}"
                for feature in self.features_for_tile(key).features:
                    if "highway" in feature.tags and feature.osm_id not in seen:
                        seen.add(feature.osm_id)
                        context.append(feature)
        return context

    def is_cached(self, cache_key: str) -> bool:
        cursor = self._connection.execute(
            """
            SELECT 1
            FROM terrain_osm_tiles
            WHERE cache_key = %s
            """,
            (cache_key,),
        )
        return cursor.fetchone() is not None

    def close(self) -> None:
        self._connection.close()


class PostgresTileCacheStore:
    def __init__(self, connection):
        self._connection = connection
        self._closed = False

    @classmethod
    def connect(
        cls, database_url: str = DEFAULT_OSM_DATABASE_URL
    ) -> "PostgresTileCacheStore":
        psycopg = importlib.import_module("psycopg")
        return cls(psycopg.connect(database_url))

    def init_schema(self) -> None:
        self._ensure_open()
        with self._connection.transaction():
            self._connection.execute(
                """
                CREATE TABLE IF NOT EXISTS terrain_osm_tiles (
                    face INTEGER NOT NULL,
                    lod INTEGER NOT NULL,
                    u INTEGER NOT NULL,
                    v INTEGER NOT NULL,
                    cache_key TEXT NOT NULL,
                    features_json JSONB NOT NULL,
                    updated_at TIMESTAMPTZ NOT NULL DEFAULT now(),
                    PRIMARY KEY (face, lod, u, v)
                )
                """
            )
            self._connection.execute(
                """
                CREATE UNIQUE INDEX IF NOT EXISTS
                    terrain_osm_tiles_cache_key_idx
                ON terrain_osm_tiles (cache_key)
                """
            )
            # Readers hash tile content on every bake; a stored digest keeps
            # that an index lookup instead of re-serializing the JSONB.
            self._connection.execute(
                """
                ALTER TABLE terrain_osm_tiles
                ADD COLUMN IF NOT EXISTS features_md5 TEXT
                GENERATED ALWAYS AS (md5(features_json::text)) STORED
                """
            )

    def has_tile(self, cache_key: str) -> bool:
        self._ensure_open()
        face, lod, u_idx, v_idx = parse_tile_cache_key(cache_key)
        cursor = self._connection.execute(
            """
            SELECT 1
            FROM terrain_osm_tiles
            WHERE face = %s AND lod = %s AND u = %s AND v = %s
            """,
            (face, lod, u_idx, v_idx),
        )
        return cursor.fetchone() is not None

    def flush_pending(
        self, pending: dict[str, tuple[object, list[GISFeature]]]
    ) -> int:
        if not pending:
            return 0
        self._ensure_open()
        written = 0
        with self._connection.transaction():
            for cache_key, (_tile, fetched) in pending.items():
                face, lod, u_idx, v_idx = parse_tile_cache_key(cache_key)
                self._connection.execute(
                    "SELECT pg_advisory_xact_lock(hashtext(%s))",
                    (cache_key,),
                )
                cursor = self._connection.execute(
                    """
                    SELECT features_json
                    FROM terrain_osm_tiles
                    WHERE face = %s AND lod = %s AND u = %s AND v = %s
                    FOR UPDATE
                    """,
                    (face, lod, u_idx, v_idx),
                )
                row = cursor.fetchone()
                existing = (
                    features_from_json(_row_features_json(row))
                    if row is not None
                    else []
                )
                features = merge_gis_features(existing, fetched)
                self._connection.execute(
                    """
                    INSERT INTO terrain_osm_tiles (
                        face, lod, u, v, cache_key, features_json
                    )
                    VALUES (%s, %s, %s, %s, %s, %s::jsonb)
                    ON CONFLICT (face, lod, u, v) DO UPDATE
                    SET cache_key = EXCLUDED.cache_key,
                        features_json = EXCLUDED.features_json,
                        updated_at = now()
                    """,
                    (
                        face,
                        lod,
                        u_idx,
                        v_idx,
                        cache_key,
                        json.dumps([feature.to_dict() for feature in features]),
                    ),
                )
                written += 1
        return written

    def clear(self) -> None:
        self._ensure_open()
        self.init_schema()
        with self._connection.transaction():
            self._connection.execute("TRUNCATE terrain_osm_tiles")

    def close(self) -> None:
        if self._closed:
            return
        self._connection.close()
        self._closed = True

    def _ensure_open(self) -> None:
        if self._closed:
            raise RuntimeError("PostgresTileCacheStore is closed")


def parse_tile_cache_key(cache_key: str) -> tuple[int, int, int, int]:
    match = _TILE_CACHE_KEY_RE.fullmatch(cache_key)
    if match is None:
        raise ValueError(f"invalid tile cache key: {cache_key}")
    return (
        int(match.group("face")),
        int(match.group("lod")),
        int(match.group("u")),
        int(match.group("v")),
    )


def merge_gis_features(
    existing: list[GISFeature], fetched: list[GISFeature]
) -> list[GISFeature]:
    features: list[GISFeature] = []
    seen: set[tuple[str, str, int]] = set()
    for feature in [*existing, *fetched]:
        key = (feature.kind, feature.osm_type, feature.osm_id)
        if key in seen:
            continue
        seen.add(key)
        features.append(feature)
    return features


def features_from_json(value) -> list[GISFeature]:
    if isinstance(value, bytes):
        items = json.loads(value.decode("utf-8"))
    elif isinstance(value, str):
        items = json.loads(value)
    else:
        items = value
    return [_feature_from_dict(item) for item in items]


def _row_features_json(row):
    if isinstance(row, dict):
        return row["features_json"]
    return row[0]


def _feature_from_dict(item) -> GISFeature:
    return GISFeature.from_dict(item)
