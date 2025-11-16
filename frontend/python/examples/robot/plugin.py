from engine.serializer import Inspector
from engine.ui_element.window import Window
from engine.ui_element.text import Text
from engine.ui_element.widget import Widget


class RobotPlugin:

    def __init__(self, robot):
        self._robot = robot

    def create_ui(self, gui):
        window = gui.Window(name="Robot")
        Inspector.create_ui(self._robot, gui, window)
