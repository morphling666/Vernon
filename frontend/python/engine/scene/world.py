"""A world baked a partition tile at a time, a planet's (planet.py) or a
flat landscape's (flat_world.py).

A bake dresses the tile in its local frame (engine.location.local_frame)
and hands the result to the native world, which maps the frame's local
meters onto its surface. The worlds differ only in their frames, tiles and
that commit; what a bake placed on a tile, which runtime placement reads and
extends, is kept here the same way for both.
"""

from collections import OrderedDict
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from engine.location.local_frame import Frame
from engine.location.osm_gis import GISFeature
from engine.location.placement import (
    Dressing,
    MeshFootprint,
    Occupancy,
    PlacedMesh,
    PlacementConfig,
    PlacementResult,
    RegionMap,
    Tile,
    empty_occupancy,
)
from engine.pcg.grid import CellKey
from engine.pcg.module import Cook
from engine.utils.serialization import Serialization


@dataclass(frozen=True)
class TileIndex:
    """
    fid is the chart: a planet's cube face, 0 on a flat landscape.
    u_idx and v_idx are 2d landscape indices.
    k_idx is reserved for different altitude.
    """

    fid: int
    lod: int
    u_idx: int
    v_idx: int
    k_idx: int


@dataclass
class TileRegion:
    """A baked tile's semantics and occupancy. Runtime placement on the tile
    opens the occupancy and stores back the one its claims close into."""

    region: RegionMap
    occupancy: Occupancy


class TileWorld:
    """The shared half of `Planet` and `FlatWorld`. `_impl` is the native
    world (`libvcore.PyPlanet` or `PyLandscape`), which buffers a bake's
    records until `_commit`."""

    _impl: Any
    _lod_num: int
    _resolution_power: int
    _storage_path: Path
    region_cache: "OrderedDict[TileIndex, TileRegion]"
    _max_region_cache_entries: int

    def _init_world(
        self,
        impl: Any,
        lod_num: int,
        resolution_power: int,
        storage_path: str,
    ) -> None:
        self._impl = impl
        self._lod_num = lod_num
        self._resolution_power = resolution_power
        self._storage_path = Path(storage_path)
        self.region_cache = OrderedDict()
        self._max_region_cache_entries = 64

    def local_frame(self, tile_index: TileIndex) -> Frame:
        """The frame every local coordinate of the tile's bake is in: its
        meshes, footprint caches, cached region maps and pcg structures."""
        raise NotImplementedError

    def tile(self, tile_index: TileIndex) -> Tile:
        raise NotImplementedError

    def _commit(
        self, frame: Frame, tile_index: TileIndex
    ) -> list[tuple[int, int, int, int]]:
        """Maps the buffered records, in `frame`, onto the world; the
        (fid, lod, u, v) of the tiles they touched."""
        raise NotImplementedError

    def _chart_folder(self, fid: int) -> str:
        """The native storage folder of chart `fid`'s tiles."""
        raise NotImplementedError

    def check_domain(self, domain) -> None:
        """Raises ValueError unless pcg `domain` partitions this world."""
        raise NotImplementedError

    def canonical_to_local(self, frame: Frame, q: np.ndarray) -> np.ndarray:
        """Canonical points of the world's pcg domain in `frame`."""
        raise NotImplementedError

    def chart_yaw(self, domain, partition: CellKey, frame: Frame) -> float:
        """Angle from `frame`'s east to the east of `partition`'s pcg chart,
        which pcg headings are measured from."""
        raise NotImplementedError

    def add_mesh_with_payload(
        self,
        label: str,
        archetype: str,
        center: np.ndarray,
        size_scale: float,
        yaw: float,
        payload: bytes,
    ) -> None:
        self._impl.addMeshWithPayload(
            label,
            archetype,
            center,
            size_scale,
            yaw,
            payload,
        )

    @staticmethod
    def _serialize_payload(archetype: str, payload: Any) -> bytes:
        if payload is None:
            return b""
        if isinstance(payload, bytes):
            return payload
        return Serialization.serialize(payload)

    def place_osm_region(
        self,
        features: list[GISFeature],
        tile_index: TileIndex,
        config: PlacementConfig | None = None,
        *,
        structures: Sequence[PlacedMesh] = (),
        reserved: Sequence[MeshFootprint] = (),
        context: Sequence[GISFeature] = (),
        dressing: Dressing | None = None,
        cook: Cook | None = None,
    ) -> list[TileIndex]:
        """Scatter OSM-derived meshes + layers and bake the touched tiles.

        This is the OSM counterpart to `generate_tiles`: instead of deriving
        objects from the camera image, it scatters trees/bushes/flowers into
        OSM plantable polygons (off roads/buildings/water), places buildings,
        emits spawn-field metadata, and paints coarse terrain layers
        (road -> pavement, water -> water, vegetation -> grass).

        Local coordinates are in `local_frame(tile_index)`. `structures` (pcg
        sites, already placed) are committed as-is, and dressing keeps clear
        of `reserved`; see `TileSink`. `context` are features of the
        neighbouring partitions, whose highways the road network sees.
        `dressing` defaults to `Dressing(config)`. `cook` collects its
        timings, digests and captures (engine.pcg.module); its scope is set
        to the partition's, which seeds the dressing.
        """
        frame = self.local_frame(tile_index)
        tile = self.tile(tile_index)
        if dressing is None:
            dressing = Dressing(config)
        cook = cook or Cook()
        cook.scope = (
            tile_index.fid,
            tile_index.lod,
            tile_index.u_idx,
            tile_index.v_idx,
        )
        with cook.active():
            result: PlacementResult = dressing(
                features,
                frame,
                tile,
                structures=structures,
                reserved=reserved,
                context=context,
            )
        if result.region_map is not None:
            self._remember_tile_region(
                tile_index, TileRegion(result.region_map, result.occupancy)
            )
        self._submit(result)
        print(
            f"place_osm_region: {len(result.meshes)} meshes, "
            f"{len(result.spawn_fields)} spawn fields, "
            f"{len(result.tile_data)} tile data"
        )
        return [
            TileIndex(fid, lod, u_idx, v_idx, 0)
            for fid, lod, u_idx, v_idx in self._commit(frame, tile_index)
        ]

    def _submit(self, result: PlacementResult) -> None:
        result.meshes += [m for tile in result.tile_data for m in tile.meshes]
        for tile in result.tile_data:
            height = (
                np.zeros((0, 0), dtype=np.float32)
                if tile.height is None
                else tile.height
            )
            water = (
                np.zeros((0, 0), dtype=np.uint8)
                if tile.water is None
                else tile.water
            )
            self._impl.assignTileData(
                tile.fid,
                tile.lod,
                tile.u_idx,
                tile.v_idx,
                tile.weights,
                height,
                water,
            )

        for mesh in result.meshes:
            if mesh.archetype or mesh.payload is not None:
                self._impl.addMeshWithPayload(
                    mesh.label,
                    mesh.archetype,
                    mesh.center,
                    mesh.size_scale,
                    mesh.yaw,
                    self._serialize_payload(mesh.archetype, mesh.payload),
                )
            else:
                self._impl.addMesh(
                    mesh.label,
                    mesh.center,
                    mesh.size_scale,
                    mesh.yaw,
                )

        for field in result.spawn_fields:
            spawn_types = []
            for spawn_type in field.config.spawn_types:
                scale_min, scale_max = spawn_type.scale_range or (1.0, 1.0)
                spawn_types.append(
                    (
                        spawn_type.label,
                        float(spawn_type.weight),
                        float(scale_min),
                        float(scale_max),
                        spawn_type.archetype,
                        self._serialize_payload(
                            spawn_type.archetype,
                            spawn_type.payload,
                        ),
                    )
                )
            self._impl.addSpawnField(
                field.category,
                field.region_kind,
                field.config.shape.points,
                float(field.config.radius),
                int(field.config.seed),
                float(field.config.density),
                (
                    -1
                    if field.config.max_count is None
                    else int(field.config.max_count)
                ),
                float(field.config.min_spacing),
                spawn_types,
            )

    def load_tile_region(
        self,
        features: list[GISFeature],
        tile_index: TileIndex,
        config: PlacementConfig | None = None,
    ) -> TileRegion:
        """The tile's region map in `local_frame(tile_index)` and what its
        bake placed there."""
        cached = self.region_cache.get(tile_index)
        if cached is not None:
            self.region_cache.move_to_end(tile_index)
            return cached
        frame = self.local_frame(tile_index)
        region = RegionMap(
            features,
            frame,
            self.tile(tile_index).generic_region(frame),
            config,
        )
        footprint_path = self._footprint_cache_path(tile_index)
        if (
            self._footprint_commit_path(tile_index).exists()
            and footprint_path.exists()
        ):
            occupancy = Occupancy.load(footprint_path)
        else:
            occupancy = empty_occupancy(region)
        loaded = TileRegion(region, occupancy)
        self._remember_tile_region(tile_index, loaded)
        return loaded

    def _remember_tile_region(
        self, tile_index: TileIndex, tile_region: TileRegion
    ) -> None:
        self.region_cache[tile_index] = tile_region
        self.region_cache.move_to_end(tile_index)
        while len(self.region_cache) > self._max_region_cache_entries:
            evicted_tile, evicted = self.region_cache.popitem(last=False)
            self._flush_tile_region(evicted_tile, evicted)

    def _flush_tile_region(
        self, tile_index: TileIndex, tile_region: TileRegion
    ) -> None:
        path = self._footprint_cache_path(tile_index)
        path.parent.mkdir(parents=True, exist_ok=True)
        tile_region.occupancy.save(path)
        self._footprint_commit_path(tile_index).write_text("", encoding="utf-8")

    def _footprint_cache_path(self, tile_index: TileIndex) -> Path:
        return self._footprint_cache_dir(tile_index) / (
            f"lod{tile_index.lod}_u{tile_index.u_idx}_v{tile_index.v_idx}.npz"
        )

    def _footprint_commit_path(self, tile_index: TileIndex) -> Path:
        return self._footprint_cache_dir(tile_index) / (
            f"lod{tile_index.lod}_u{tile_index.u_idx}_v{tile_index.v_idx}.commit"
        )

    def _footprint_cache_dir(self, tile_index: TileIndex) -> Path:
        return self._storage_path / (
            f"{self._chart_folder(tile_index.fid)}_footprint"
        )

    def bake_ancestors(
        self, visible: list[tuple[int, int, int, int]]
    ) -> list[TileIndex]:
        """
        Demand-driven ancestor LOD bake. `visible` is a list of
        (fid, lod, u_idx, v_idx) tuples — typically the union of every
        active client's visibility set. Leaf entries are ignored; for each
        non-leaf entry the C++ side walks down to the leaves and rebakes
        every ancestor whose source children versions have changed since
        the last bake. Synchronous: returns once all stale ancestors are
        flushed to disk and visible to /get_tiles. The returned list
        names the ancestors that were actually rewritten this call.
        """
        if not visible:
            return []
        baked = self._impl.bakeAncestors(visible)
        return [
            TileIndex(fid, lod, u_idx, v_idx, 0)
            for fid, lod, u_idx, v_idx in baked
        ]
