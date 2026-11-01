import numpy as np
from engine import api
from engine.application import GUI
from engine.view import View, ViewportInput

# The viewport's size until its window reports one.
_INITIAL_EXTENT = api.Extent(width=1280, height=720)


class SceneSystem(View):
    """A world drawn from its camera, under a sun, into the viewport window
    `name`, once the frame's other systems have moved it. The window's
    `ViewportInput`s, keyed by `name`, go to its world."""

    reads = (ViewportInput,)

    def __init__(
        self, gui: GUI, name: str = "Visualizer", sky: str = "cubemaps/skybox"
    ):
        super().__init__(api.world_create(), gui)
        self.name = name
        self._sun = api.spawn_part(
            self.world,
            "sun",
            api.Entity(),
            api.look_at([0, 0, 0], [0, 1, -1], [0, 0, 1]),
        )
        self.set_sun(np.array([0.0, -1.0, 1.0]), np.array([0.5, 0.5, 0.5]))
        self.camera = api.entity_create(self.world)
        api.name_set_value(self.world, self.camera, "camera")
        self.set_camera([0, -2, 0], [0, 0, 0], [0, 0, 1])
        self.viewport = api.viewport_create(self.world, _INITIAL_EXTENT, sky)
        gui._impl.outlive(self.viewport)

    def set_sun(self, toward: np.ndarray, radiance: np.ndarray) -> None:
        """Lights the world from the direction `toward`, from surfaces to the
        sun, with `radiance`, linear RGB; toward must not be vertical."""
        api.component_set(
            self.world,
            self._sun,
            api.ParentFromLocal(
                parent=api.Entity(),
                transform=api.look_at(
                    np.zeros(3), -np.asarray(toward), np.array([0.0, 0.0, 1.0])
                ),
            ),
        )
        api.component_set(
            self.world,
            self._sun,
            api.Sunlight(radiance=list(radiance)),
        )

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
        api.component_set(
            self.world,
            self.camera,
            api.ParentFromLocal(
                parent=api.Entity(), transform=api.look_at(eye, focus, up)
            ),
        )
        api.component_set(
            self.world,
            self.camera,
            api.CameraLens(vertical_fov=fov, z_near=near, z_far=far),
        )

    def view(self, ui) -> None:
        for viewed in self.events(ViewportInput):
            width, height = viewed.extent()
            extent = api.viewport_extent(self.viewport)
            if viewed.key == self.name and (
                (width, height) != (extent.width, extent.height)
            ):
                api.viewport_resize(
                    self.viewport, api.Extent(width=width, height=height)
                )
        api.viewport_render(self.viewport, self.camera)
        with ui.window(self.name, tab_bar=False, dock=True):
            ui.viewport(self.name, self.viewport, f"fps: {ui.fps():.0f}")
