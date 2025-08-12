from engine.application import Application
from engine.scene.scene import SceneSystem
from engine.serializer import Inspector
from simple_system import SimpleSystem, SimpleRobot
from engine.ui_element.text import Text
from engine.ui_element.widget import Widget
from engine.ui_element.window import Window
import os

urdf_path = os.path.join(os.path.abspath(os.path.dirname(__file__)),
                         "../riolu/assets/urdf/riolu_merge.urdf")


class SimpleApp(Application):

    def __init__(self):
        super().__init__()
        self.add_ui()
        self.robot = SimpleRobot(
            "/Users/yuanxinyu/Vernon/Vernon/robotics/models/littledog/LittleDog.urdf"
        )
        self.system = SimpleSystem(robot=self.robot)
        id = self.add_system(system=self.system)
        print(f"system id={id}")
        self.scene_system = SceneSystem(self._ui)
        self.scene_system.add_object(self.robot)
        self.add_system(self.scene_system, id)
        self.add_plugin(SimplePlugin(self.robot))


class SimplePlugin:

    def __init__(self, robot):
        self._robot = robot

    def create_ui(self, gui):
        window = gui.Window(name="Robot Viewer")
        print(f"plugin create ui")
        Inspector.create_ui(self._robot, gui, window)


with SimpleApp() as app:
    app.run()
