from pathlib import Path

import engine.ui_element  # noqa: F401  (registers gui.Window)
import numpy as np
from engine.application import Application
from engine.lib_loader import libvcore
from engine.scene.scene import SceneSystem
from engine.serializer import Inspector

from simple_system import SimpleRobot, SimpleSystem, TestEvent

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
        self.system = SimpleSystem(robot=self.robot)
        id = self.add_system(system=self.system)
        print(f"system id={id}")
        self.add_system(self.scene_system, id)
        self.add_plugin(SimplePlugin(self.system))


class SimplePlugin:
    def __init__(self, system):
        self.system = system

    def create_ui(self, gui):
        window = gui.Window(name="Robot Viewer")

        def mouse_track(event: libvcore.MouseEvent):
            print(f"x={event.x()}, y={event.y()}")

        window.set_mouse_event_handler(mouse_track)

        def handle_event(event: TestEvent):
            print(f"event value={event.value}")

        window.subscribe(TestEvent, handle_event, self.system)

        Inspector.create_ui(self.system._robot, gui, window)


with SimpleApp() as app:
    app.run()
