"""OSM-backed `FeatureSource`s for `engine.pcg` worlds.

`engine.pcg` never imports this module; worlds reach it through
`register_osm_sources`, which adds the YAML source types:

- `osm_postgres`: planet tiles from `terrain_osm_tiles` (the server DB);
- `osm_fixture`: the same tiles exported to `*.json.gz` (golden tests);
- `osm_file`: one `.osm`/`.osm.pbf` mapped onto a flat landscape.
"""

from __future__ import annotations

import gzip
import hashlib
import importlib
import json
from collections import OrderedDict
from collections.abc import Callable, Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Protocol

import numpy as np

from engine.location.local_frame import EARTH_RADIUS_M
from engine.location.osm_gis import GISFeature
from engine.location.region_cache import DEFAULT_OSM_DATABASE_URL
from engine.pcg.domains.flat import FlatDomain
from engine.pcg.domains.planet import PlanetDomain
from engine.pcg.feature import Capability, Feature, GeomType
from engine.pcg.grid import CellKey
from engine.pcg.keys import stable_hash_hex
from engine.pcg.sources.basic import MemorySource, features_touching
from engine.pcg.world import SourceContext, WorldConfigError, WorldFactories

DEFAULT_TILE_LOD = 13
# Above this a coarse cell would fan out into too many tiles to load at once.
_MAX_TILES_PER_QUERY = 4096

# (N,) lat, (N,) lon in degrees -> (N, 3) canonical.
LatLonToCanonical = Callable[[np.ndarray, np.ndarray], np.ndarray]


def tile_key(cell: CellKey) -> str:
    """`terrain_osm_tiles.cache_key`; faces are canonical spaces."""
    return f"face{cell.space}_lod{cell.lod}_u{cell.u}_v{cell.v}"


def tiles_for_cells(cells: Sequence[CellKey], tile_lod: int) -> list[CellKey]:
    tiles: set[CellKey] = set()
    for cell in cells:
        if cell.lod >= tile_lod:
            tiles.add(cell.parent(tile_lod))
            continue
        shift = tile_lod - cell.lod
        side = 1 << shift
        if side * side > _MAX_TILES_PER_QUERY:
            raise ValueError(
                f"cell {cell} spans {side * side} tiles at lod {tile_lod}"
            )
        for du in range(side):
            for dv in range(side):
                tiles.add(
                    CellKey(
                        cell.space,
                        tile_lod,
                        (cell.u << shift) + du,
                        (cell.v << shift) + dv,
                    )
                )
    return sorted(tiles)


def _geom_type(gis_type: str, n_points: int) -> GeomType:
    if gis_type == "line" and n_points == 1:
        return GeomType.POINT
    return GeomType(gis_type)


def convert_features(
    records: Iterable[GISFeature],
    to_canonical: LatLonToCanonical,
    id_prefix: str = "osm",
) -> list[Feature]:
    """GIS records -> pcg features with one batched projection call.

    Records whose geometry is degenerate after parsing (too few vertices) are
    skipped, matching what the legacy placement path tolerates.
    """
    rows: list[tuple[GISFeature, list[np.ndarray]]] = []
    for record in records:
        if record.geometry_type == "multipolygon":
            parts = [
                np.asarray(r, dtype=np.float64) for r in record.coordinates
            ]
        else:
            parts = [np.asarray(record.coordinates, dtype=np.float64)]
        parts = [p.reshape(-1, 2) for p in parts if len(p)]
        if parts:
            rows.append((record, parts))
    if not rows:
        return []
    latlon = np.concatenate([p for _, parts in rows for p in parts])
    q_all = to_canonical(latlon[:, 0], latlon[:, 1])
    out: list[Feature] = []
    cursor = 0
    for record, parts in rows:
        counts = [p.shape[0] for p in parts]
        total = sum(counts)
        q = q_all[cursor : cursor + total]
        cursor += total
        geom = _geom_type(record.geometry_type, total)
        offsets = None
        if geom == GeomType.MULTIPOLYGON:
            offsets = np.concatenate([[0], np.cumsum(counts)[:-1]])
        try:
            out.append(
                Feature(
                    source_id=f"{id_prefix}:{record.osm_type}/{record.osm_id}",
                    kind=record.kind,
                    geom_type=geom,
                    q=q,
                    tags={str(k): str(v) for k, v in record.tags.items()},
                    ring_offsets=offsets,
                )
            )
        except ValueError:
            continue
    return out


def _dedupe(features: Iterable[Feature]) -> list[Feature]:
    # A feature crossing tile borders is stored whole in every tile; the
    # first copy wins, and callers feed tiles in sorted key order.
    unique: dict[str, Feature] = {}
    for feature in features:
        unique.setdefault(feature.source_id, feature)
    return [unique[key] for key in sorted(unique)]


class TileStore(Protocol):
    """Raw OSM tiles keyed by `tile_key`; absent tiles are simply missing."""

    @property
    def store_id(self) -> str: ...

    def digests(self, keys: Sequence[str]) -> dict[str, str]: ...

    def load(self, keys: Sequence[str]) -> dict[str, list[dict[str, Any]]]: ...


class PostgresTileStore:
    """`terrain_osm_tiles` reader; connects lazily on first use."""

    def __init__(self, database_url: str = DEFAULT_OSM_DATABASE_URL):
        self._url = database_url
        self._connection = None
        self._digest_sql: str | None = None

    def __getstate__(self) -> dict:
        # A copy in another process opens its own connection.
        return {**self.__dict__, "_connection": None}

    @property
    def store_id(self) -> str:
        return "postgres:terrain_osm_tiles"

    def _conn(self):
        if self._connection is None:
            psycopg = importlib.import_module("psycopg")
            self._connection = psycopg.connect(self._url)
        return self._connection

    def digests(self, keys: Sequence[str]) -> dict[str, str]:
        if self._digest_sql is None:
            # Tables created before `features_md5` existed hash on the fly;
            # both forms yield the same digest.
            stored = self._conn().execute(
                "SELECT 1 FROM information_schema.columns WHERE table_name = "
                "'terrain_osm_tiles' AND column_name = 'features_md5'"
            )
            column = (
                "features_md5"
                if stored.fetchone() is not None
                else "md5(features_json::text)"
            )
            self._digest_sql = (
                f"SELECT cache_key, {column} FROM terrain_osm_tiles "
                "WHERE cache_key = ANY(%s)"
            )
        rows = self._conn().execute(self._digest_sql, (list(keys),))
        return {key: digest for key, digest in rows.fetchall()}

    def load(self, keys: Sequence[str]) -> dict[str, list[dict[str, Any]]]:
        rows = self._conn().execute(
            "SELECT cache_key, features_json FROM terrain_osm_tiles "
            "WHERE cache_key = ANY(%s)",
            (list(keys),),
        )
        out = {}
        for key, payload in rows.fetchall():
            out[key] = (
                json.loads(payload) if isinstance(payload, str) else payload
            )
        return out

    def close(self) -> None:
        if self._connection is not None:
            self._connection.close()
            self._connection = None


def write_fixture_tile(
    root: Path, key: str, records: Sequence[Mapping[str, Any]]
) -> Path:
    """Deterministic bytes (sorted keys, gzip mtime 0) so fixtures diff."""
    root.mkdir(parents=True, exist_ok=True)
    path = root / f"{key}.json.gz"
    text = json.dumps(list(records), sort_keys=True, ensure_ascii=False)
    with (
        path.open("wb") as raw,
        gzip.GzipFile(fileobj=raw, mode="wb", mtime=0) as handle,
    ):
        handle.write(text.encode("utf-8"))
    return path


class FixtureTileStore:
    """Directory of `<tile_key>.json.gz` exported by `export_pcg_fixture`."""

    def __init__(self, root: str | Path):
        self.root = Path(root)
        if not self.root.is_dir():
            raise FileNotFoundError(f"fixture directory not found: {self.root}")
        self._digests: dict[str, tuple[int, int, str]] = {}

    @property
    def store_id(self) -> str:
        return f"fixture:{self.root.name}"

    def _read(self, key: str) -> bytes | None:
        path = self.root / f"{key}.json.gz"
        if not path.is_file():
            return None
        return gzip.decompress(path.read_bytes())

    def digests(self, keys: Sequence[str]) -> dict[str, str]:
        # Fixture bytes are deterministic (gzip mtime 0), so the compressed
        # file is hashed directly; the stat check keeps repeat calls cheap.
        out = {}
        for key in keys:
            path = self.root / f"{key}.json.gz"
            try:
                stat = path.stat()
            except FileNotFoundError:
                continue
            cached = self._digests.get(key)
            if cached is None or cached[:2] != (stat.st_mtime_ns, stat.st_size):
                digest = hashlib.blake2b(
                    path.read_bytes(), digest_size=16
                ).hexdigest()
                cached = (stat.st_mtime_ns, stat.st_size, digest)
                self._digests[key] = cached
            out[key] = cached[2]
        return out

    def load(self, keys: Sequence[str]) -> dict[str, list[dict[str, Any]]]:
        out = {}
        for key in keys:
            data = self._read(key)
            if data is not None:
                out[key] = json.loads(data)
        return out


@dataclass
class OsmTileSource:
    """Planet features from LOD-`tile_lod` OSM tiles.

    `inputs_hash` covers the digests of every tile a query reads, so it is
    conservative: any edit to those tiles changes it even if the touched
    feature subset is unchanged. Converted tiles are memoized by digest.
    """

    store: TileStore
    domain: PlanetDomain
    tile_lod: int = DEFAULT_TILE_LOD
    source_id: str = "osm"
    capabilities: frozenset[Capability] = frozenset(Capability)
    cache_tiles: int = 256
    _tiles: OrderedDict[tuple[str, str], list[Feature]] = field(
        default_factory=OrderedDict, init=False, repr=False
    )

    def __getstate__(self) -> dict:
        # The converted-tile cache is derived and large; a copy refills its own.
        return {**self.__dict__, "_tiles": OrderedDict()}

    def _keys(self, cells: Sequence[CellKey]) -> list[str]:
        return [tile_key(t) for t in tiles_for_cells(cells, self.tile_lod)]

    def inputs_hash(self, cells: Sequence[CellKey]) -> str:
        return self.inputs_hashes([cells])[0]

    def inputs_hashes(self, groups: Sequence[Sequence[CellKey]]) -> list[str]:
        """`inputs_hash` per cell group with one store round trip."""
        keys = [self._keys(cells) for cells in groups]
        digests = self.store.digests(sorted({k for g in keys for k in g}))
        return [
            stable_hash_hex(
                self.source_id,
                self.store.store_id,
                self.tile_lod,
                [(key, digests.get(key, "")) for key in group],
            )
            for group in keys
        ]

    def features(self, cells: Sequence[CellKey]) -> list[Feature]:
        keys = self._keys(cells)
        digests = self.store.digests(keys)
        present = [k for k in keys if k in digests]
        tiles: dict[str, list[Feature]] = {}
        for key in present:
            entry = (key, digests[key])
            if entry in self._tiles:
                self._tiles.move_to_end(entry)
                tiles[key] = self._tiles[entry]
        missing = [k for k in present if k not in tiles]
        if missing:
            payloads = self.store.load(missing)
            for key in missing:
                records = [
                    GISFeature.from_dict(d) for d in payloads.get(key, [])
                ]
                tiles[key] = convert_features(
                    records, self.domain.latlon_to_canonical, self.source_id
                )
                self._tiles[(key, digests[key])] = tiles[key]
            while len(self._tiles) > self.cache_tiles:
                self._tiles.popitem(last=False)
        merged = [f for key in present for f in tiles[key]]
        return features_touching(_dedupe(merged), cells)


@dataclass(frozen=True)
class FlatGeoReference:
    """Equirectangular mapping of lat/lon onto a flat landscape.

    `center` (lat, lon) lands on the landscape center; +x is east, +y north.
    Good to well under 0.1% for city-sized maps, which is all a flat world
    is for. Vertices outside the landscape are an authoring error.
    """

    domain: FlatDomain
    center: tuple[float, float]

    def to_canonical(self, lat: np.ndarray, lon: np.ndarray) -> np.ndarray:
        lat0, lon0 = self.center
        half = 0.5 * self.domain.length_m
        x = (
            np.radians(np.asarray(lon) - lon0)
            * np.cos(np.radians(lat0))
            * EARTH_RADIUS_M
            + half
        )
        y = np.radians(np.asarray(lat) - lat0) * EARTH_RADIUS_M + half
        xy = np.column_stack([x, y])
        if np.any(xy < 0.0) or np.any(xy >= self.domain.length_m):
            raise WorldConfigError(
                f"OSM data extends beyond the {self.domain.length_m} m "
                f"landscape centered at {self.center}"
            )
        return self.domain.to_canonical(xy)


def load_osm_file(
    path: str | Path,
    domain: FlatDomain,
    center: tuple[float, float] | None = None,
    map_id: str | None = None,
    capabilities: Iterable[Capability] | None = None,
) -> MemorySource:
    """Parse one OSM file into a `MemorySource` on a flat landscape.

    Without `center`, the data bounding-box center is used.
    """
    from engine.location.pbf_gis import LocalPbfGISClient  # noqa: PLC0415

    path = Path(path)
    records: list[GISFeature] = []
    lat_lo, lon_lo = np.inf, np.inf
    lat_hi, lon_hi = -np.inf, -np.inf

    def collect(feature: GISFeature, bbox) -> None:
        nonlocal lat_lo, lon_lo, lat_hi, lon_hi
        records.append(feature)
        lat_lo, lon_lo = min(lat_lo, bbox[0]), min(lon_lo, bbox[1])
        lat_hi, lon_hi = max(lat_hi, bbox[2]), max(lon_hi, bbox[3])

    LocalPbfGISClient(str(path)).process_features_with_bboxes(collect)
    if center is None:
        if not records:
            raise WorldConfigError(f"{path} has no usable features")
        center = (0.5 * (lat_lo + lat_hi), 0.5 * (lon_lo + lon_hi))
    name = map_id or path.name.split(".")[0]
    reference = FlatGeoReference(domain, (float(center[0]), float(center[1])))
    features = convert_features(records, reference.to_canonical, f"file:{name}")
    return MemorySource.of(
        _dedupe(features),
        source_id=f"osm_file:{name}",
        capabilities=capabilities,
    )


def _capabilities(params: Mapping[str, Any]) -> frozenset[Capability]:
    names = params.get("capabilities")
    if names is None:
        return frozenset(Capability)
    return frozenset(Capability(str(name)) for name in names)


def _check_keys(
    params: Mapping[str, Any], allowed: set[str], kind: str
) -> None:
    unknown = set(params) - allowed
    if unknown:
        raise WorldConfigError(f"{kind} source: unknown keys {sorted(unknown)}")


def _require_planet(ctx: SourceContext, kind: str) -> PlanetDomain:
    if not isinstance(ctx.domain, PlanetDomain):
        raise WorldConfigError(f"{kind} source needs a planet domain")
    return ctx.domain


def _postgres(params: Mapping[str, Any], ctx: SourceContext) -> OsmTileSource:
    _check_keys(
        params, {"database_url", "tile_lod", "capabilities"}, "osm_postgres"
    )
    return OsmTileSource(
        PostgresTileStore(
            str(params.get("database_url", DEFAULT_OSM_DATABASE_URL))
        ),
        _require_planet(ctx, "osm_postgres"),
        tile_lod=int(params.get("tile_lod", DEFAULT_TILE_LOD)),
        capabilities=_capabilities(params),
    )


def _fixture(params: Mapping[str, Any], ctx: SourceContext) -> OsmTileSource:
    _check_keys(params, {"path", "tile_lod", "capabilities"}, "osm_fixture")
    return OsmTileSource(
        FixtureTileStore(ctx.root / str(params["path"])),
        _require_planet(ctx, "osm_fixture"),
        tile_lod=int(params.get("tile_lod", DEFAULT_TILE_LOD)),
        capabilities=_capabilities(params),
    )


def _file(params: Mapping[str, Any], ctx: SourceContext) -> MemorySource:
    _check_keys(params, {"path", "center", "capabilities"}, "osm_file")
    if not isinstance(ctx.domain, FlatDomain):
        raise WorldConfigError("osm_file source needs a flat domain")
    center = params.get("center")
    return load_osm_file(
        ctx.root / str(params["path"]),
        ctx.domain,
        center=None if center is None else (float(center[0]), float(center[1])),
        capabilities=_capabilities(params),
    )


def register_osm_sources(factories: WorldFactories) -> WorldFactories:
    factories.register_source("osm_postgres", _postgres)
    factories.register_source("osm_fixture", _fixture)
    factories.register_source("osm_file", _file)
    return factories
