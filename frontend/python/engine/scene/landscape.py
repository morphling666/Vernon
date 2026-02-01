from engine.lib_loader import libvcore
from dataclasses import dataclass, field
from typing import Dict
import numpy as np


@dataclass
class Points:
    world_pos: np.ndarray
    confidence: np.ndarray
    label: str


@dataclass
class PointsCloud:
    terrain: Dict[str, "Points"] = field(default_factory=dict)
    objects: Dict[str, "Points"] = field(default_factory=dict)


def pca_2d_weighted(points: np.ndarray, weights: np.ndarray):
    """
    Weighted PCA on 2D points.
    Args:
        points:  (N,2)
        weights: (N,) confidence per point
    Returns:
        mean: (2,)
        eigenvalues: (2,) descending
        eigenvectors: (2,2) columns = principal axes
    """
    assert points.ndim == 2 and points.shape[1] == 2
    assert weights.ndim == 1 and len(weights) == len(points)

    # Normalize weights (numerical stability)
    w = weights.astype(np.float64)
    w = w / (w.sum() + 1e-8)

    # 1. Weighted mean
    mean = np.sum(points * w[:, None], axis=0)

    # 2. Weighted covariance
    centered = points - mean
    cov = (centered * w[:, None]).T @ centered

    # 3. Eigen decomposition
    eigenvalues, eigenvectors = np.linalg.eigh(cov)

    # 4. Sort descending
    order = eigenvalues.argsort()[::-1]
    return mean, eigenvalues[order], eigenvectors[:, order]


def stable_yaw_from_pca(points, confs, ratio_thresh=1.2):
    mean, eigenvalues, eigenvectors = pca_2d_weighted(points, confs)

    # Nearly isotropic → unstable orientation
    if eigenvalues[0] / (eigenvalues[1] + 1e-8) < ratio_thresh:
        return None

    direction = eigenvectors[:, 0]
    yaw = np.arctan2(direction[1], direction[0])
    return yaw


def estimate_yaw(points, confs, ratio_thresh=1.2):
    def snap_yaw(yaw, snap_angle=np.pi / 2):
        return round(yaw / snap_angle) * snap_angle

    yaw = stable_yaw_from_pca(points, confs, ratio_thresh)
    if yaw is None:
        # no rotation
        yaw = 0
        # yaw = np.random.uniform(0, 2 * np.pi)
    else:
        yaw = snap_yaw(yaw)

    return yaw


def obb_axes_from_yaw(yaw):
    ux = np.array([np.cos(yaw), np.sin(yaw)])  # forward
    uy = np.array([-np.sin(yaw), np.cos(yaw)])  # right (90°)
    return ux, uy


def project_to_obb_frame(points, yaw):
    ux, uy = obb_axes_from_yaw(yaw)
    x_proj = points @ ux
    y_proj = points @ uy
    return x_proj, y_proj


def obb_extent_2d(points, yaw):
    x_proj, y_proj = project_to_obb_frame(points, yaw)

    x_min, x_max = x_proj.min(), x_proj.max()
    y_min, y_max = y_proj.min(), y_proj.max()

    width = x_max - x_min
    height = y_max - y_min

    center_local = np.array([(x_min + x_max) * 0.5, (y_min + y_max) * 0.5])

    return width, height, center_local


def obb_center_world(center_local, yaw):
    ux, uy = obb_axes_from_yaw(yaw)
    return center_local[0] * ux + center_local[1] * uy


class Landscape:
    def __init__(
        self, length: float, lod_num: int = 16, resolution_power: int = 8
    ):
        self._impl = libvcore.PyLandscape(length, lod_num, resolution_power)

    def generate(self, points_cloud: PointsCloud):
        self._impl.generateTerrain(
            points_cloud.terrain.world_pos, points_cloud.terrain.confidence
        )

        points_2d = points_cloud.object.world_pos[[0, 2], :].T
        height_min = points_cloud.object.world_pos[1, :].min()
        height_max = points_cloud.object.world_pos[1, :].max()
        yaw = estimate_yaw(points_2d, points_cloud.object.confidence)
        x_extent, y_extent, center_local = obb_extent_2d(points_2d, yaw)
        world_pos = obb_center_world(center_local, yaw)
