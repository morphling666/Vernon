from engine.application import Application
from engine.robotics.robot import SimRobot
from engine.scene.scene import SceneSystem
from engine.ui_element.window import Window
from engine.ui_element.text import Text
from simple_system import SimpleSystem
import os

urdf_path = os.path.join(os.path.abspath(os.path.dirname(__file__)),
                         "../riolu/assets/urdf/riolu_merge.urdf")


class SimpleApp(Application):

    def __init__(self):
        super().__init__()
        self.system = SimpleSystem()
        id = self.add_system(system=self.system)
        print(f"system id={id}")
        self.add_ui()
        self.robot = SimRobot()
        self.robot.import_from_urdf(urdf_path)
        self.scene_system = SceneSystem(self._ui)
        self.scene_system.add_object(self.robot)
        id = self.add_system(system=self.scene_system)

    def create_ui(self):
        window = self._ui.Window()
        print(f"window id={window._handle}")
        text = self._ui.Text()
        print(f"text id={text._handle}")
        window.add_child(text)


with SimpleApp() as app:
    app.run()
