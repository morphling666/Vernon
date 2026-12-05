import numpy as np
from engine import api, application
from engine.scene.scene import SceneSystem
from engine.serializer import Inspector
from engine.view import View

from simple_system import EventPrinter, SimpleRobot, SimpleSystem

little_dog_asset_id = "robots/littledog"


def start(app: application.Application) -> None:
    """Opens the window on a little dog, with a viewer of its fields."""
    app.open_window("gui", 1280, 720, True)
    gui = application.gui(app)
    scene = SceneSystem(gui)
    scene.set_camera(
        eye=np.array([1.0, -1.0, 0.6]),
        focus=np.zeros(3),
        up=np.array([0.0, 0.0, 1.0]),
    )
    world = scene.world
    system = SimpleSystem(robot=SimpleRobot(little_dog_asset_id, scene))
    application.add_system(app, world, system)
    application.add_system(app, world, EventPrinter())
    application.add_system(app, world, scene)
    application.add_system(app, world, RobotViewer(gui, system))


class RobotViewer(View):
    """A window showing the robot's fields."""

    def __init__(self, gui, system):
        super().__init__(gui)
        self.system = system

    def view(self, access, ui) -> None:
        with ui.window("Robot Viewer"):
            Inspector.view(self.system._robot, ui)


app = api.Application.create()
try:
    start(app)
    app.run()
finally:
    app.destroy()
