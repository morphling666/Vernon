from dataclasses import dataclass
import numpy as np
from engine.lib_loader import libvcore
from engine.scene.landscape import (
    obb_extent_2d,
    pca_2d_weighted,
    estimate_yaw,
    PointsCloud,
)


@dataclass
class GlobalPosition:
    """
    Express with degree of latitude, longitude
    """

    latitude: float
    longitude: float
    altitude: float


@dataclass
class Anchor:
    """
    gps used to get the global position in planet frame, imu is the relative orient
    """

    gps: GlobalPosition
    imu: np.ndarray


@dataclass
class TerrainIndex:
    """
    m_idx, n_idx is 2d index of landscape, k_idx is reserved for different altitude
    """

    landscape_id: int
    lod: int
    m_idx: int
    n_idx: int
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
    Cube-Sphere. This is the most common right-handed convention (used by Cesium-like systems):
    Face    Id	 Normal	   u direction	v direction
    +X      0   (1,0,0)	        +Y	        +Z
    -X      1   (-1,0,0)	    -Y	        +Z
    +Y	    2   (0,1,0)	        -X	        +Z
    -Y	    3   (0,-1,0)	    +X	        +Z
    +Z	    4   (0,0,1)	        +Y	        -X
    -Z	    5   (0,0,-1)	    +Y	        +X
    """

    def __init__(
        self, radius: float, lod_num: int = 16, resolution_power: int = 8
    ):
        self._radius = radius
        self._lod_num = lod_num
        self._diameter = 2 * radius
        # each chunk stores a height map, max_lod is leaf node
        self._impl = libvcore.PyPlanet(radius, lod_num, resolution_power)

    def load_chunks(self, anchor: Anchor) -> TerrainIndex:
        """
        Load chunks around anchor, if not exist, generate one chunk where anchor reside
        """
        fid, i, j = Planet.map_to_tile(
            Planet.gps_to_unit(anchor.gps.latitude, anchor.gps.longitude),
            self._lod_num,
        )
        return TerrainIndex(fid, self._lod_num, i, j, 0)

    def generate_chunk(self, points_cloud: PointsCloud, anchor: Anchor):
        """
        Parser point cloud, map to terrain and mesh info
        """
        index = self.load_chunks(anchor)
        # generate terrain
        terrain_metadata = [] * 6
        for label, points in points_cloud.terrain.items():
            # print(f"add points cloud={label}")
            self._impl.addPointsCloud(
                label, points.world_pos, points.confidence
            )

        # generate mesh info
        objects_metadata = []
        for label, obj in points_cloud.objects.items():
            points = obj.world_pos.T
            yaw = estimate_yaw(points[:, :2], obj.confidence)
            length, width, center = obb_extent_2d(points[:, :2], yaw)
            height = points[:, 2].max()
            # print(
            #     f"add mesh {label},length={length},width={width},height={height},yaw={yaw},center={center}"
            # )
            # prevent dup mesh
            self._impl.addMesh(label, center, length, width, height, yaw)
        self._impl.commit()
        return terrain_metadata, objects_metadata

    @staticmethod
    def gps_to_unit(latitude: float, longitude: float) -> np.ndarray:
        """
        Compute 3d position on unit sphere.
        """
        lat = np.radians(latitude)
        lon = np.radians(longitude)
        x = np.cos(lat) * np.cos(lon)
        y = np.cos(lat) * np.sin(lon)
        z = np.sin(lat)
        return np.array([x, y, z])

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
