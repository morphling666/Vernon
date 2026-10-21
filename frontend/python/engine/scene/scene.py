import numpy as np
from engine.lib_loader import libvcore
from engine.system import System


class SceneSystem(System):
    def __init__(self, attach_gui, name=""):
        """Scene name and default scene"""
        super().__init__()
        self._impl = libvcore.PyScene(name, attach_gui._impl)

    def add_object(self, obj):
        self._impl.addObject(obj._impl)

    def add_camera(
        self,
        eye: np.ndarray,
        focus: np.ndarray,
        up: np.ndarray,
        fov: float = np.pi / 4,
        near: float = 0.1,
        far: float = 1000.0,
    ) -> None:
        """Adds a perspective camera and makes it the active one."""
        self._impl.addCamera(
            libvcore.PyPerspectiveCamera(eye, focus, fov, near, far, up)
        )

    def update(self):
        self._impl.render()
