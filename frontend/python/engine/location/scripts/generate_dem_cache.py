from __future__ import annotations

import argparse
import importlib
import math
import time
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Protocol

import numpy as np
import requests

from engine.location.region_cache import DEFAULT_OSM_DATABASE_URL
from engine.scene.planet import Planet, TileIndex

COPERNICUS_DEM_BASE_URL = "https://copernicus-dem-30m.s3.amazonaws.com"
DEFAULT_DEM_DIR = Path("frontend/python/examples/robot/dem_data")
DEFAULT_OUTPUT_DIR = Path("frontend/python/examples/robot/dem_heightmaps")
DEFAULT_SOURCE_LOD = 13
DEFAULT_TARGET_LOD = 16
DEFAULT_RESOLUTION = 256
REQUEST_HEADERS = {"User-Agent": "VernonEngine/0.1 DEM cache generator"}


class DemSampler(Protocol):
    def sample_many(
        self, lon_lat_points: list[tuple[float, float]]
    ) -> list[float]:
        pass


@dataclass(frozen=True)
class DemCacheStats:
    source_tiles_seen: int
    heightmaps_written: int
    heightmaps_skipped: int


def copernicus_dem_tile_id(lat: float, lon: float) -> str:
    lat0 = math.floor(lat)
    lon0 = math.floor(lon)
    ns = "N" if lat0 >= 0 else "S"
    ew = "E" if lon0 >= 0 else "W"
    return (
        "Copernicus_DSM_COG_10_"
        f"{ns}{abs(lat0):02d}_00_"
        f"{ew}{abs(lon0):03d}_00_DEM"
    )


def copernicus_dem_tile_url(tile_id: str) -> str:
    return f"{COPERNICUS_DEM_BASE_URL}/{tile_id}/{tile_id}.tif"


def dem_heightmap_path(output_dir: Path, tile: TileIndex) -> Path:
    return (
        output_dir
        / f"face{tile.fid}"
        / (f"lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}.npy")
    )


def tile_cache_key(tile: TileIndex) -> str:
    return f"face{tile.fid}_lod{tile.lod}_u{tile.u_idx}_v{tile.v_idx}"


def expand_tile_to_lod(tile: TileIndex, target_lod: int) -> list[TileIndex]:
    if target_lod < tile.lod:
        raise ValueError(
            f"target_lod {target_lod} is coarser than source lod {tile.lod}"
        )
    scale = 1 << (target_lod - tile.lod)
    base_u = tile.u_idx * scale
    base_v = tile.v_idx * scale
    return [
        TileIndex(tile.fid, target_lod, base_u + du, base_v + dv, tile.k_idx)
        for du in range(scale)
        for dv in range(scale)
    ]


def tile_sample_points(
    tile: TileIndex, resolution: int
) -> list[tuple[float, float]]:
    if resolution <= 0:
        raise ValueError("resolution must be positive")
    tiles_per_face = 1 << tile.lod
    points = []
    for row in range(resolution):
        v_norm = (tile.v_idx + ((row + 0.5) / resolution)) / tiles_per_face
        b = (2.0 * v_norm) - 1.0
        for col in range(resolution):
            u_norm = (tile.u_idx + ((col + 0.5) / resolution)) / tiles_per_face
            a = (2.0 * u_norm) - 1.0
            direction = Planet.cube_face_to_xyz(tile.fid, a, b)
            direction = direction / np.linalg.norm(direction)
            lat = float(np.degrees(np.arcsin(np.clip(direction[2], -1.0, 1.0))))
            lon = float(np.degrees(np.arctan2(direction[1], direction[0])))
            points.append((lon, lat))
    return points


def sample_heightmap_from_points(
    lon_lat_points: list[tuple[float, float]],
    resolution: int,
    sampler: DemSampler,
) -> np.ndarray:
    expected = resolution * resolution
    if len(lon_lat_points) != expected:
        raise ValueError(
            f"expected {expected} sample points, got {len(lon_lat_points)}"
        )
    heights = np.asarray(sampler.sample_many(lon_lat_points), dtype=np.float32)
    if heights.size != expected:
        raise ValueError(f"expected {expected} heights, got {heights.size}")
    return heights.reshape((resolution, resolution))


class CopernicusDemSampler:
    def __init__(
        self,
        dem_dir: Path,
        allow_download: bool = True,
        retries: int = 3,
    ) -> None:
        self._dem_dir = dem_dir
        self._allow_download = allow_download
        self._retries = retries
        self._datasets = {}

    def close(self) -> None:
        for dataset in self._datasets.values():
            dataset.close()
        self._datasets.clear()

    def sample_many(
        self, lon_lat_points: list[tuple[float, float]]
    ) -> list[float]:
        grouped: dict[str, list[tuple[int, tuple[float, float]]]] = defaultdict(
            list
        )
        for idx, (lon, lat) in enumerate(lon_lat_points):
            grouped[copernicus_dem_tile_id(lat, lon)].append((idx, (lon, lat)))

        heights = [0.0] * len(lon_lat_points)
        for tile_id, indexed_points in grouped.items():
            dataset = self._open_dataset(tile_id)
            values = dataset.sample([point for _idx, point in indexed_points])
            for (idx, _point), value in zip(
                indexed_points, values, strict=True
            ):
                height = float(value[0])
                heights[idx] = height if math.isfinite(height) else 0.0
        return heights

    def _open_dataset(self, tile_id: str):
        dataset = self._datasets.get(tile_id)
        if dataset is not None:
            return dataset

        path = self._ensure_dem_file(tile_id)
        rasterio = importlib.import_module("rasterio")
        dataset = rasterio.open(path)
        self._datasets[tile_id] = dataset
        return dataset

    def _ensure_dem_file(self, tile_id: str) -> Path:
        path = self._dem_dir / f"{tile_id}.tif"
        if path.exists():
            return path
        if not self._allow_download:
            raise FileNotFoundError(f"DEM file not found: {path}")
        download_file(copernicus_dem_tile_url(tile_id), path, self._retries)
        return path


def download_file(url: str, out_path: Path, retries: int = 3) -> None:
    out_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = out_path.with_suffix(out_path.suffix + ".tmp")
    attempts = max(1, retries + 1)
    for attempt in range(1, attempts + 1):
        try:
            if tmp_path.exists():
                tmp_path.unlink()
            with requests.get(
                url,
                headers=REQUEST_HEADERS,
                stream=True,
                timeout=(30.0, 120.0),
            ) as response:
                response.raise_for_status()
                with tmp_path.open("wb") as file:
                    for chunk in response.iter_content(chunk_size=1024 * 1024):
                        if chunk:
                            file.write(chunk)
            tmp_path.replace(out_path)
            return
        except (OSError, requests.RequestException):
            if attempt == attempts:
                if tmp_path.exists():
                    tmp_path.unlink()
                raise
            time.sleep(min(30.0, 2.0**attempt))


def iter_source_tiles(
    connection,
    source_lod: int,
    limit: int | None = None,
) -> list[TileIndex]:
    sql = """
        SELECT face, lod, u, v
        FROM terrain_osm_tiles
        WHERE lod = %s
        ORDER BY face, u, v
    """
    args: tuple[object, ...]
    if limit is None:
        args = (source_lod,)
    else:
        sql += " LIMIT %s"
        args = (source_lod, limit)
    cursor = connection.execute(sql, args)
    return [
        TileIndex(int(face), int(lod), int(u_idx), int(v_idx), 0)
        for face, lod, u_idx, v_idx in cursor.fetchall()
    ]


def generate_dem_heightmaps(
    connection,
    sampler: DemSampler,
    output_dir: Path,
    source_lod: int = DEFAULT_SOURCE_LOD,
    target_lod: int = DEFAULT_TARGET_LOD,
    resolution: int = DEFAULT_RESOLUTION,
    limit: int | None = None,
    overwrite: bool = False,
) -> DemCacheStats:
    source_tiles = iter_source_tiles(connection, source_lod, limit)
    written = 0
    skipped = 0
    for source_tile in source_tiles:
        for tile in expand_tile_to_lod(source_tile, target_lod):
            out_path = dem_heightmap_path(output_dir, tile)
            if out_path.exists() and not overwrite:
                skipped += 1
                continue
            points = tile_sample_points(tile, resolution)
            heights = sample_heightmap_from_points(points, resolution, sampler)
            out_path.parent.mkdir(parents=True, exist_ok=True)
            np.save(out_path, heights)
            written += 1
            print(f"[dem] wrote {tile_cache_key(tile)} -> {out_path}")
    return DemCacheStats(len(source_tiles), written, skipped)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Generate local DEM .npy heightmap files from existing OSM tile "
            "cache rows."
        )
    )
    parser.add_argument(
        "--database-url",
        default=DEFAULT_OSM_DATABASE_URL,
        help="Postgres database URL containing terrain_osm_tiles.",
    )
    parser.add_argument("--source-lod", type=int, default=DEFAULT_SOURCE_LOD)
    parser.add_argument("--target-lod", type=int, default=DEFAULT_TARGET_LOD)
    parser.add_argument("--resolution", type=int, default=DEFAULT_RESOLUTION)
    parser.add_argument("--dem-dir", type=Path, default=DEFAULT_DEM_DIR)
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--limit", type=int, help="Limit source OSM rows.")
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Regenerate .npy heightmaps that already exist.",
    )
    parser.add_argument(
        "--no-download",
        action="store_true",
        help="Fail if a required Copernicus GeoTIFF is missing locally.",
    )
    parser.add_argument(
        "--retries",
        type=int,
        default=3,
        help="Retry count for each DEM file download after a network failure.",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    psycopg = importlib.import_module("psycopg")
    connection = psycopg.connect(args.database_url)
    sampler = CopernicusDemSampler(
        args.dem_dir,
        allow_download=not args.no_download,
        retries=args.retries,
    )
    try:
        stats = generate_dem_heightmaps(
            connection,
            sampler,
            args.output_dir,
            source_lod=args.source_lod,
            target_lod=args.target_lod,
            resolution=args.resolution,
            limit=args.limit,
            overwrite=args.overwrite,
        )
    finally:
        sampler.close()
        connection.close()

    print(
        f"[done] source tiles={stats.source_tiles_seen}, "
        f"written={stats.heightmaps_written}, "
        f"skipped={stats.heightmaps_skipped}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
