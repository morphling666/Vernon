from engine.application import Application
from engine.scene.scene import SceneSystem
from engine.serializer import Inspector
from simple_system import SimpleSystem, SimpleRobot, TestEvent
from engine.ui_element.text import Text
from engine.ui_element.widget import Widget
from engine.ui_element.window import Window
from engine.lib_loader import libvcore
import os

riolu_urdf_path = os.path.join(os.path.abspath(os.path.dirname(__file__)),
                               "../robot/riolu/assets/urdf/riolu_merge.urdf")
little_dog_urdf_path = os.path.join(
    os.path.abspath(os.path.dirname(__file__)),
    "../../../../Vernon/robotics/models/littledog/LittleDog.urdf")


class SimpleApp(Application):

    def __init__(self):
        super().__init__()
        self.add_ui()
        self.robot = SimpleRobot(riolu_urdf_path)
        self.system = SimpleSystem(robot=self.robot)
        id = self.add_system(system=self.system)
        print(f"system id={id}")
        self.scene_system = SceneSystem(self._ui)
        self.scene_system.add_object(self.robot)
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
