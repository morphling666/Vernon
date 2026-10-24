from pathlib import Path

import numpy as np
from engine.application import Application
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


class SimpleApp(Application):
    def __init__(self):
        super().__init__()
        self.add_ui()
        self.scene_system = SceneSystem(self._ui)
        self.scene_system.set_camera(
            eye=np.array([1.0, -1.0, 0.6]),
            focus=np.zeros(3),
            up=np.array([0.0, 0.0, 1.0]),
        )
        self.robot = SimpleRobot(little_dog_urdf_path, self.scene_system)
        world = self.scene_system.world
        self.system = SimpleSystem(robot=self.robot, world=world)
        self.add_system(self.system)
        self.add_system(EventPrinter(world))
        self.add_system(self.scene_system)
        self.add_system(RobotViewer(world, self._ui, self.system))


class RobotViewer(View):
    """A window showing the robot's fields."""

    def __init__(self, world, gui, system):
        super().__init__(world, gui)
        self.system = system

    def view(self, ui) -> None:
        with ui.window("Robot Viewer"):
            Inspector.view(self.system._robot, ui)


with SimpleApp() as app:
    app.run()
