import numpy as np
from engine import api
from engine.lib_loader import libvcore
from engine.view import View, ViewportInput

# The viewport's size until its window reports one.
_INITIAL_EXTENT = api.Extent(width=1280, height=720)


class SceneSystem(View):
    """A world, `world`, drawn from its camera, under a sun, into the viewport
    window `name`, once the frame's other systems have moved it; it is added
    on that world. The window's `ViewportInput`s, keyed by `name`, go to its
    world. `set_sun` and `set_camera` edit the world, so they are called
    outside the schedule's run or from a structural system's."""

    reads = (ViewportInput,)

    def __init__(
        self,
        gui: libvcore.PyGUI,
        name: str = "Visualizer",
        sky: str = "cubemaps/skybox",
    ):
        super().__init__(gui)
        self.world = api.World.create()
        self.name = name
        self._sun = api.spawn_part(
            self.world,
            "sun",
            api.Entity(),
            api.look_at([0, 0, 0], [0, 1, -1], [0, 0, 1]),
        )
        self.set_sun(np.array([0.0, -1.0, 1.0]), np.array([0.5, 0.5, 0.5]))
        self.camera = api.entity_create(self.world)
        api.name_set_value(self.world.access(), self.camera, "camera")
        self.set_camera([0, -2, 0], [0, 0, 0], [0, 0, 1])
        self.viewport = api.Viewport.create(self.world, _INITIAL_EXTENT, sky)

    def set_sun(self, toward: np.ndarray, radiance: np.ndarray) -> None:
        """Lights the world from the direction `toward`, from surfaces to the
        sun, with `radiance`, linear RGB; toward must not be vertical."""
        access = self.world.access()
        access.set(
            self._sun,
            api.ParentFromLocal(
                parent=api.Entity(),
                transform=api.look_at(
                    np.zeros(3), -np.asarray(toward), np.array([0.0, 0.0, 1.0])
                ),
            ),
        )
        access.set(self._sun, api.Sunlight(radiance=list(radiance)))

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
        access = self.world.access()
        access.set(
            self.camera,
            api.ParentFromLocal(
                parent=api.Entity(), transform=api.look_at(eye, focus, up)
            ),
        )
        access.set(
            self.camera,
            api.CameraLens(vertical_fov=fov, z_near=near, z_far=far),
        )

    def view(self, access, ui) -> None:
        for viewed in self.events(ViewportInput):
            width, height = viewed.extent()
            extent = self.viewport.extent()
            if viewed.key == self.name and (
                (width, height) != (extent.width, extent.height)
            ):
                self.viewport.resize(api.Extent(width=width, height=height))
        self.viewport.render(self.camera)
        with ui.window(self.name, tab_bar=False, dock=True):
            ui.viewport(self.name, self.viewport, f"fps: {ui.fps():.0f}")
