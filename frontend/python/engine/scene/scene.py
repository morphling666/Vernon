import numpy as np
from engine.lib_loader import libvcore
from engine.system import System


class SceneSystem(System):
    def __init__(self, attach_gui):
        """A world drawn into a viewer window from its camera, under a sun."""
        super().__init__()
        self._impl = libvcore.PyScene(attach_gui._impl)

    def set_camera(
        self,
        eye: np.ndarray,
        focus: np.ndarray,
        up: np.ndarray,
        fov: float = np.pi / 4,
        near: float = 0.1,
        far: float = 1000.0,
    ) -> None:
        """Places the camera at eye looking at focus, up toward its top."""
        self._impl.setCamera(eye, focus, up, fov, near, far)

    def update(self):
        self._impl.render()
