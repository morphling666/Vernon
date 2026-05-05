from dataclasses import dataclass

import numpy as np
from engine.lib_loader import libvcore
from engine.scene.landscape import (
    PointsCloud,
    estimate_yaw,
    obb_center_world,
    obb_extent_2d,
)


@dataclass
class GlobalPosition:
    """
    Express with degree of latitude, longitude
    """

    @staticmethod
    def gps_to_unit_from_degrees(
        latitude: float, longitude: float
    ) -> np.ndarray:
        """
        Compute ECEF(Earth-centered Earth-fixed)
        """
        lat = np.radians(latitude)
        lon = np.radians(longitude)
        x = np.cos(lat) * np.cos(lon)
        y = np.cos(lat) * np.sin(lon)
        z = np.sin(lat)
        return np.array([x, y, z])

    def gps_to_unit(self) -> np.ndarray:
        return GlobalPosition.gps_to_unit_from_degrees(
            self.latitude, self.longitude
        )

    def getENUBasis(self) -> np.ndarray:
        """
        ENU(East-North-Up (local tangent))
        """
        up = self.gps_to_unit()
        longitude = np.radians(self.longitude)

        # East
        east = np.array([-np.sin(longitude), np.cos(longitude), 0.0])
        east /= np.linalg.norm(east)

        # North
        north = np.cross(up, east)
        north /= np.linalg.norm(north)
        # basis [east, north, up]
        return np.stack([east, north, up], axis=1)

    latitude: float
    longitude: float
    altitude: float


@dataclass
class Anchor:
    """
    gps locates the planet frame, imu is the relative orient
    """

    gps: GlobalPosition
    imu: np.ndarray


@dataclass
class TerrainIndex:
    """
    u_idx and v_idx are 2d landscape indices.
    k_idx is reserved for different altitude.
    """

    fid: int
    lod: int
    u_idx: int
    v_idx: int
    k_idx: int


@dataclass
class ObjectMetaData:
    obj_cls: str
    m_idx: int
    n_idx: int
    m_size: float
    n_size: float
    height: float
    yaw: float


@dataclass
class TerrainMetaData:
    index: TerrainIndex
    height_map: dict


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

    def __init__(
        self,
        radius: float,
        lod_num: int = 17,
        resolution_power: int = 8,
        storage_path: str = "./",
    ):
        self._radius = radius
        self._lod_num = lod_num
        self._diameter = 2 * radius
        # each chunk stores a height map, max_lod is leaf node
        self._impl = libvcore.PyPlanet(
            radius, lod_num, resolution_power, storage_path
        )

    def load_chunks(self, anchor: Anchor) -> TerrainIndex:
        """
        Load chunks around anchor, generating one if needed.
        """
        leaf_lod = self._lod_num - 1
        fid, i, j = Planet.map_to_tile(anchor.gps.gps_to_unit(), leaf_lod)
        return TerrainIndex(fid, leaf_lod, i, j, 0)

    def generate_chunk(
        self, points_cloud: PointsCloud, anchor: GlobalPosition, camera
    ):
        """
        Parser point cloud, map to terrain and mesh info
        """
        chunks = []
        for label, points in points_cloud.terrain.items():
            print(f"add points cloud={label}")
            self._impl.addPointsCloud(
                label, points.world_pos, points.confidence
            )

        # generate mesh info
        for label, obj in points_cloud.objects.items():
            points = obj.world_pos.T
            if points.shape[0] == 0:
                continue
            yaw = estimate_yaw(points[:, :2], obj.confidence)
            length, width, center_local = obb_extent_2d(points[:, :2], yaw)
            center_xy = obb_center_world(center_local, yaw)
            z_min = points[:, 2].min()
            z_max = points[:, 2].max()
            center = np.array(
                [center_xy[0], center_xy[1], (z_min + z_max) * 0.5],
                dtype=np.float64,
            )
            height = z_max - z_min
            # print(
            #     f"add mesh {label},length={length},width={width},"
            #     f"height={height},yaw={yaw},center={center}"
            # )
            # prevent dup mesh
            self._impl.addMesh(label, center, length, width, height, yaw)
        # generate chunks
        data = self._impl.commit(
            anchor.latitude,
            anchor.longitude,
            anchor.altitude,
            camera.transform.translate,
            camera.transform.rotation,
        )
        for chunk in data:
            fid, lod, u_idx, v_idx = chunk
            print(
                f"generate chunk fid={fid}, lod={lod}, "
                f"u_idx={u_idx}, v_idx={v_idx}"
            )
            chunks.append(TerrainIndex(fid, lod, u_idx, v_idx, 0))
        return chunks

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
    def map_to_tile(direction: np.ndarray, level: int):
        """
        Map a unit sphere direction to cube-face tile coordinates.

        Args:
            direction: np.ndarray, shape (3,), normalized
            level: subdivision level (tiles per face = 2**level)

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
        tiles = 1 << level
        i = int(np.clip(u_norm * tiles, 0, tiles - 1))
        j = int(np.clip(v_norm * tiles, 0, tiles - 1))
        return (face, i, j)
