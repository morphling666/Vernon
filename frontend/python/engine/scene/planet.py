from collections import OrderedDict
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np
from engine.lib_loader import libvcore
from engine.location.local_frame import LocalFrame
from engine.location.osm_gis import GISFeature, GlobalPosition
from engine.location.placement import (
    GENERIC_REGION,
    MeshFootprint,
    PlacedMesh,
    PlacementConfig,
    PlacementResult,
    RegionMap,
    SemanticRegion,
    build_tile_data,
    scatter_region,
    tile_local_polygon,
)
from engine.pcg.domains.planet import directions_to_latlon
from engine.scene.landscape import PointsCloud
from engine.scene.scene import SceneSystem
from engine.utils.serialization import Serialization


@dataclass(frozen=True)
class TileIndex:
    """
    u_idx and v_idx are 2d landscape indices.
    k_idx is reserved for different altitude.
    """

    fid: int
    lod: int
    u_idx: int
    v_idx: int
    k_idx: int


class Planet:
    """
    Cube-Sphere convention:
    Face    Id	 Normal	   u direction	v direction
    +X      0   (1,0,0)	        +Y	        +Z
    -X      1   (-1,0,0)	    -Y	        +Z
    +Y	    2   (0,1,0)	        -X	        +Z
    -Y	    3   (0,-1,0)	    +X	        +Z
    +Z	    4   (0,0,1)	        +Y	        -X
    -Z	    5   (0,0,-1)	    +Y	        +X
    """

    # Cube-face basis used by `cube_face_to_xyz`: a point at cube coords
    # (a, b) in [-1,1]^2 on `face` maps to `a*u_dir + b*v_dir + normal`. This is
    # the exact (un-warped) gnomonic mapping the C++ engine uses for tiling
    # (Planet::mapToTile / cubeFaceToXYZ); it is NOT the tangent-warp variant.
    # Order matches the cube-sphere face table (see Planet docstring). Each row
    # is (u_dir, v_dir, normal) for faces +X, -X, +Y, -Y, +Z, -Z.
    _CUBE_FACE_BASIS = np.array(
        [
            [[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]],  # +X
            [[0.0, -1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]],  # -X
            [[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]],  # +Y
            [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]],  # -Y
            [[0.0, 1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],  # +Z
            [[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]],  # -Z
        ]
    )

    def __init__(
        self,
        radius: float,
        lod_num: int = 17,
        resolution_power: int = 8,
        storage_path: str = "./",
    ):
        self._radius = radius
        self._lod_num = lod_num
        self._resolution_power = resolution_power
        self._diameter = 2 * radius
        self._storage_path = Path(storage_path)
        self.region_cache: OrderedDict[TileIndex, RegionMap] = OrderedDict()
        self._max_region_cache_entries = 64
        # each tile stores a height map, max_lod is leaf node
        self._impl = libvcore.PyPlanet(
            radius, lod_num, resolution_power, storage_path
        )

    @property
    def radius(self) -> float:
        return self._radius

    def get_leaf_tile_index(self, anchor: GlobalPosition) -> TileIndex:
        return self.get_tile_index(anchor, self._lod_num - 1)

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

    def generate_tiles(self, points_cloud: PointsCloud, anchor: GlobalPosition):
        """
        Parse the terrain point cloud into the depth-derived heightmap.

        Object meshes are no longer reconstructed from the camera image; they
        come from OSM placement (see `place_osm_region`). This path only feeds
        the per-frame terrain points that build the heightmap and ground
        layers.
        """
        tiles = []
        for label, points in points_cloud.terrain.items():
            self._impl.addPointsCloud(
                label, points.world_pos, points.confidence
            )

        data = self._impl.commit(
            anchor.latitude, anchor.longitude, anchor.altitude
        )
        for tile in data:
            fid, lod, u_idx, v_idx = tile
            print(
                f"generate tile fid={fid}, lod={lod}, "
                f"u_idx={u_idx}, v_idx={v_idx}"
            )
            tiles.append(TileIndex(fid, lod, u_idx, v_idx, 0))
        return tiles

    @staticmethod
    def tile_origin(tile_index: TileIndex) -> GlobalPosition:
        """Origin of the tile's local frame: its center on the sphere.

        Every local coordinate of an OSM bake (meshes, footprint caches,
        cached region maps, pcg structures) is relative to this origin, so the
        output does not depend on which GPS fix triggered the bake.
        """
        tiles = float(1 << tile_index.lod)
        a = (tile_index.u_idx + 0.5) / tiles * 2.0 - 1.0
        b = (tile_index.v_idx + 0.5) / tiles * 2.0 - 1.0
        direction = Planet.cube_face_to_xyz(tile_index.fid, a, b)
        direction /= np.linalg.norm(direction)
        lat, lon = directions_to_latlon(direction)[0]
        return GlobalPosition(float(lat), float(lon), 0.0)

    def local_frame(self, tile_index: TileIndex) -> LocalFrame:
        return LocalFrame(self.tile_origin(tile_index), self._radius)

    @staticmethod
    def _tile_region(
        tile_index: TileIndex, frame: LocalFrame
    ) -> SemanticRegion:
        clip_polygon = tile_local_polygon(
            frame,
            tile_index.fid,
            tile_index.lod,
            tile_index.u_idx,
            tile_index.v_idx,
            Planet._CUBE_FACE_BASIS,
        )
        return SemanticRegion(
            GENERIC_REGION,
            GISFeature(GENERIC_REGION, "synthetic", 0, {}, "polygon", []),
            ring=clip_polygon,
        )

    def place_osm_region(
        self,
        features: list[GISFeature],
        tile_index: TileIndex,
        config: PlacementConfig | None = None,
        *,
        structures: Sequence[PlacedMesh] = (),
        reserved: Sequence[MeshFootprint] = (),
    ) -> list[TileIndex]:
        """Scatter OSM-derived meshes + layers and bake the touched tiles.

        This is the OSM counterpart to `generate_tiles`: instead of deriving
        objects from the camera image, it scatters trees/bushes/flowers into
        OSM plantable polygons (off roads/buildings/water), places buildings,
        emits spawn-field metadata, and paints coarse terrain layers
        (road -> pavement, water -> water, vegetation -> grass).

        Local coordinates are in `local_frame(tile_index)`. `structures` (pcg
        sites, already placed) are committed as-is, and dressing keeps clear
        of `reserved`; see `PlanetSink`.
        """
        frame = self.local_frame(tile_index)
        result: PlacementResult = scatter_region(
            features,
            frame,
            config,
            generic_region=self._tile_region(tile_index, frame),
            reserved=reserved,
        )
        result.meshes = [*structures, *result.meshes]
        if result.region_map is not None:
            self._remember_region_map(tile_index, result.region_map)

        result.tile_data = build_tile_data(
            features,
            frame,
            config or PlacementConfig(),
            result.meshes,
            fid=tile_index.fid,
            lod=tile_index.lod,
            u_idx=tile_index.u_idx,
            v_idx=tile_index.v_idx,
            lod_num=self._lod_num,
            resolution_power=self._resolution_power,
            cube_face_basis=Planet._CUBE_FACE_BASIS,
        )
        for tile in result.tile_data:
            height = (
                np.zeros((0, 0), dtype=np.float32)
                if tile.height is None
                else tile.height
            )
            self._impl.assignTileData(
                tile.fid,
                tile.lod,
                tile.u_idx,
                tile.v_idx,
                tile.weights,
                height,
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

        print(
            f"place_osm_region: {len(result.meshes)} meshes, "
            f"{len(result.spawn_fields)} spawn fields, "
            f"{len(result.tile_data)} tile data"
        )
        tiles = []
        # Native maps `origin_ecef + enu @ center` back onto its sphere, so
        # it must receive the same origin the meshes were placed in.
        origin = frame.origin
        data = self._impl.commitTile(
            origin.latitude,
            origin.longitude,
            origin.altitude,
            tile_index.fid,
            tile_index.lod,
            tile_index.u_idx,
            tile_index.v_idx,
        )
        for tile in data:
            fid, lod, u_idx, v_idx = tile
            tiles.append(TileIndex(fid, lod, u_idx, v_idx, 0))
        return tiles

    def load_region_map(
        self,
        features: list[GISFeature],
        tile_index: TileIndex,
        config: PlacementConfig | None = None,
    ) -> RegionMap:
        """The tile's region map in `local_frame(tile_index)`."""
        cached = self.region_cache.get(tile_index)
        if cached is not None:
            self.region_cache.move_to_end(tile_index)
            return cached
        frame = self.local_frame(tile_index)
        region = RegionMap(
            features, frame, self._tile_region(tile_index, frame), config
        )
        footprint_path = self._footprint_cache_path(tile_index)
        if (
            self._footprint_commit_path(tile_index).exists()
            and footprint_path.exists()
        ):
            region.load_footprints(footprint_path)
        self._remember_region_map(tile_index, region)
        return region

    def _remember_region_map(
        self, tile_index: TileIndex, region: RegionMap
    ) -> None:
        self.region_cache[tile_index] = region
        self.region_cache.move_to_end(tile_index)
        while len(self.region_cache) > self._max_region_cache_entries:
            evicted_tile, evicted_region = self.region_cache.popitem(last=False)
            self._flush_region_map(evicted_tile, evicted_region)

    def _flush_region_map(
        self, tile_index: TileIndex, region: RegionMap
    ) -> None:
        path = self._footprint_cache_path(tile_index)
        path.parent.mkdir(parents=True, exist_ok=True)
        region.serialize_footprints(path)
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
        return self._storage_path / f"face{tile_index.fid}_footprint"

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

    @staticmethod
    def cube_face_to_xyz(face: int, a: float, b: float) -> np.ndarray:
        """Cube coords (a, b) in [-1,1] on `face` -> an (un-normalized) ECEF
        direction. Inverse of the gnomonic `map_to_tile` projection."""
        u_dir, v_dir, normal = Planet._CUBE_FACE_BASIS[face]
        return (a * u_dir) + (b * v_dir) + normal

    @staticmethod
    def get_tile_index(anchor: GlobalPosition, lod: int) -> TileIndex:
        """
        Load tile index of anchor.
        """
        fid, i, j = Planet.map_to_tile(anchor.gps_to_unit(), lod)
        return TileIndex(fid, lod, i, j, 0)

    @staticmethod
    def tile_latlon_bbox(
        tile_index: TileIndex, samples: int = 5
    ) -> tuple[float, float, float, float]:
        """Lat/lon bbox (min_lon, min_lat, max_lon, max_lat) of a tile.

        The gnomonic cube projection is nonlinear, so the lat/lon extent is
        not given by the 4 corners alone; we sample a small `samples`x`samples`
        grid over the tile's cube-coord rectangle and take the min/max. For a
        coarse tile (~1-2 km) a 5x5 grid is plenty.

        NOTE: returns a naive min/max longitude. A tile straddling the
        antimeridian (lon ~ +/-180) would need wrap handling; that is out of
        scope here (no inhabited test region hits it).
        """
        fid = tile_index.fid
        lod = tile_index.lod
        u_idx = tile_index.u_idx
        v_idx = tile_index.v_idx
        tiles = 1 << lod
        u_norms = np.linspace(u_idx, u_idx + 1, samples) / tiles
        v_norms = np.linspace(v_idx, v_idx + 1, samples) / tiles
        lats = []
        lons = []
        for u_norm in u_norms:
            a = 2.0 * u_norm - 1.0
            for v_norm in v_norms:
                b = 2.0 * v_norm - 1.0
                direction = Planet.cube_face_to_xyz(fid, a, b)
                direction = direction / np.linalg.norm(direction)
                lats.append(
                    np.degrees(np.arcsin(np.clip(direction[2], -1.0, 1.0)))
                )
                lons.append(np.degrees(np.arctan2(direction[1], direction[0])))
        return (min(lons), min(lats), max(lons), max(lats))

    @staticmethod
    def get_neighbor_tile_indices(tile_index: TileIndex) -> list[TileIndex]:
        """The tiles adjacent to the one `tile_index` is in (up to 8).

        Handles cube-face edges and corners without a face-adjacency table.
        For each of the 8 directions we take the neighbour cell's *center* in
        this face's cube coords, `(u_idx + d_u + 0.5)/tiles` -> `a = 2u-1`, and
        likewise for v. Stepping in tile-INDEX space (not degrees) keeps
        interior neighbours exact — `map_to_tile` is the exact inverse of
        `cube_face_to_xyz`, so the probe lands dead-center in the intended
        cell (no gnomonic overshoot). For an edge/corner cell the neighbour's
        `a`/`b` runs outside `[-1,1]`; `cube_face_to_xyz` still yields a valid
        direction, but it now points onto the ADJACENT face, and
        `map_to_tile` re-derives that face + its (u, v). So a tile on a face
        seam correctly gets neighbours on the next face, and a corner tile
        gets whichever face the diagonal direction points to (de-duplicated).
        Used to warm the OSM cache for tiles the user may walk into.
        """
        fid = tile_index.fid
        lod = tile_index.lod
        u_idx = tile_index.u_idx
        v_idx = tile_index.v_idx
        tiles = 1 << lod
        seen = {tile_index}
        neighbors = []
        for d_u in (-1, 0, 1):
            for d_v in (-1, 0, 1):
                if d_u == 0 and d_v == 0:
                    continue
                a = 2.0 * (u_idx + d_u + 0.5) / tiles - 1.0
                b = 2.0 * (v_idx + d_v + 0.5) / tiles - 1.0
                direction = Planet.cube_face_to_xyz(fid, a, b)
                direction = direction / np.linalg.norm(direction)
                n_fid, n_u, n_v = Planet.map_to_tile(direction, lod)
                tile = TileIndex(n_fid, lod, int(n_u), int(n_v), 0)
                if tile not in seen:
                    seen.add(tile)
                    neighbors.append(tile)
        return neighbors

    @staticmethod
    def direction_to_face(direction: np.array) -> int:
        """
        Get a unit sphere direction to cube-face id.

        Args:
            direction: np.ndarray, shape (3,), normalized

        Returns:
            face: int in [0, 5]
        """
        ax, ay, az = np.abs(direction)
        if ax >= ay and ax >= az:
            return 0 if direction[0] > 0 else 1
        elif ay >= ax and ay >= az:
            return 2 if direction[1] > 0 else 3
        else:
            return 4 if direction[2] > 0 else 5

    @staticmethod
    def map_to_tile(direction: np.ndarray, lod: int):
        """
        Map a unit sphere direction to cube-face tile coordinates.

        Args:
            direction: np.ndarray, shape (3,), normalized
            lod: subdivision level (tiles per face = 2**lod)

        Returns:
            face: int in [0, 5]
            u: int tile index
            v: int tile index
        """
        face = Planet.direction_to_face(direction)
        x, y, z = direction
        # get face (u,v) in cube param space
        if face == 0:
            u, v = y / x, z / x
        elif face == 1:
            u, v = -y / -x, z / -x
        elif face == 2:
            u, v = -x / y, z / y
        elif face == 3:
            u, v = x / -y, z / -y
        elif face == 4:
            u, v = y / z, -x / z
        else:
            u, v = y / -z, x / -z

        # normalize [-1,1] to [0,1]
        u_norm = (u + 1) / 2
        v_norm = (v + 1) / 2
        tiles = 1 << lod
        i = int(np.clip(u_norm * tiles, 0, tiles - 1))
        j = int(np.clip(v_norm * tiles, 0, tiles - 1))
        return (face, i, j)


class PlanetActor:
    """Draws the tiles of a planet selected for a scene's camera
    into the scene, each with the site meshes standing on it.

    The scene is in meters in the east-north-up frame of the anchor last
    passed to `update`. Selecting tiles bakes their stale ancestors into the
    planet's storage, as the server does.
    """

    def __init__(self, planet: Planet, scene: SceneSystem):
        self._impl = libvcore.PyPlanetActor(
            planet._impl, scene.world, scene.viewport, scene.camera
        )

    def update(self, anchor: GlobalPosition) -> None:
        self._impl.update(anchor.latitude, anchor.longitude, anchor.altitude)

    def select(self, tiles: Sequence[TileIndex]) -> None:
        """Draws `tiles` instead of those selected for the camera; no tiles
        select for the camera again."""
        self._impl.setTileSelection(
            [(tile.fid, tile.lod, tile.u_idx, tile.v_idx) for tile in tiles]
        )

    def ground_height(self, east: float, north: float) -> float:
        """The height where the vertical line through scene point (east,
        north) meets the terrain; raises before the first `update`."""
        return self._impl.groundHeight(east, north)

    @property
    def tile_count(self) -> int:
        return self._impl.tileCount()
