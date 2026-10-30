from dataclasses import dataclass

import numpy as np
from engine.utils.transform import Transform3D


@dataclass
class CVCamera:
    fx: float
    fy: float
    cx: float
    cy: float
    transform: Transform3D

    # [u]   [fx  0 cx]   [X/Z]
    # [v] = [0  fy cy] * [Y/Z]
    # [1]   [0  0  1 ]   [ 1 ]
    def ndc_to_camera(self, u, v, depth):
        """
        Convert pixel (u, v, depth) to camera-space XYZ
        """
        z = depth
        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy
        return np.vstack([x, y, z])

    def ndc_to_world(self, u, v, depth):
        """
        u,v: pixel coordinates
        depth: depth value at pixel (along camera z)
        fx, fy, cx, cy: intrinsics
        R: 3x3 rotation (camera->world)
        t: 3x1 translation (camera->world)
        """
        # Step 1: pixel -> camera
        camera_pos = self.ndc_to_camera(u, v, depth)

        # Step 2: camera -> world
        X_w = (
            self.transform.rotation @ camera_pos
            + self.transform.translate[:, np.newaxis]
        )
        return X_w


@dataclass
class GraphicsCamera:
    z_near: float
    z_far: float
    transform: Transform3D


@dataclass
class OrthgonalCamera(GraphicsCamera):
    left: float
    right: float
    bottom: float
    top: float


@dataclass
class PerspectiveCamera(GraphicsCamera):
    fov: float
    width: float
    height: float
