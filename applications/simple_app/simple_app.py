from pathlib import Path

import numpy as np
from engine import api, application
from engine.scene.scene import SceneSystem
from engine.serializer import Inspector
from engine.view import View

from simple_system import EventPrinter, SimpleRobot, SimpleSystem

repository_root = Path(__file__).resolve().parents[2]
riolu_urdf_path = str(
    repository_root / "applications/robot/riolu/assets/urdf/riolu_merge.urdf"
)
little_dog_urdf_path = str(
    repository_root / "assets/builtin/robotics/urdf/littledog/LittleDog.urdf"
)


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
    system = SimpleSystem(
        robot=SimpleRobot(little_dog_urdf_path, scene), world=world
    )
    application.add_system(app, system)
    application.add_system(app, EventPrinter(world))
    application.add_system(app, scene)
    application.add_system(app, RobotViewer(world, gui, system))


class RobotViewer(View):
    """A window showing the robot's fields."""

    def __init__(self, world, gui, system):
        super().__init__(world, gui)
        self.system = system

    def view(self, ui) -> None:
        with ui.window("Robot Viewer"):
            Inspector.view(self.system._robot, ui)


app = api.Application.create()
try:
    start(app)
    app.run()
finally:
    app.destroy()
