import numpy as np
from engine import api
from engine.lib_loader import libvcore
from engine.system import Clock, Phase, System

# The viewport's size until its window reports one.
_INITIAL_EXTENT = api.Extent(width=1280, height=720)


class SceneSystem(System):
    """A world drawn into a viewer window from its camera, under a sun, once
    the frame's other systems have moved it."""

    phase = Phase.Present

    def __init__(self, attach_gui):
        super().__init__(api.world_create())
        sun = api.spawn_part(
            self.world,
            "sun",
            api.Entity(),
            api.look_at([0, 0, 0], [0, 1, -1], [0, 0, 1]),
        )
        api.sunlight_set(
            self.world, sun, api.Sunlight(radiance=[0.5, 0.5, 0.5])
        )
        self.camera = api.entity_create(self.world)
        api.name_set_value(self.world, self.camera, "camera")
        self.set_camera([0, -2, 0], [0, 0, 0], [0, 0, 1])
        self.viewport = api.viewport_create(
            self.world, _INITIAL_EXTENT, "cubemaps/skybox"
        )
        self._window = libvcore.PyViewportWindow(
            "Visualizer", attach_gui._impl, self.viewport
        )

    @property
    def window(self):
        """The viewer window, whose handlers get input while it has focus."""
        return self._window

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
        api.parent_from_local_set(
            self.world,
            self.camera,
            api.ParentFromLocal(
                parent=api.Entity(), transform=api.look_at(eye, focus, up)
            ),
        )
        api.camera_lens_set(
            self.world,
            self.camera,
            api.CameraLens(vertical_fov=fov, z_near=near, z_far=far),
        )

    def run(self, clock: Clock) -> None:
        api.viewport_render(self.viewport, self.camera)
