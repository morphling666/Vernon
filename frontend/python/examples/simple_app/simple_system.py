from engine.system import System
from engine.robotics.robot import Robot, ArticulationSimBody
from engine.hot_reload import HotReload
from engine.serializer import Serializer, ParamField


class TestEvent:

    def __init__(self, value):
        self.value = value


class Skeleton:
    dof = ParamField(default=12, ui="Text")


class SimpleRobot(Robot):
    path = ParamField(default="", ui="Text")
    skeleton = ParamField(default=Skeleton(), ui="Widget")

    def __init__(self, path):
        super().__init__(ArticulationSimBody("Simple Robot"))
        self.path = path
        self.import_from_urdf(path=path)


# @HotReload.register
class SimpleSystem(System):

    def __init__(self, robot):
        super().__init__()
        self._num = 0
        self._robot = robot
        self._name = self._robot.name

    def update(self):
        self._num += 1

    def fixed_update(self):
        self.publish(TestEvent(self._num))
        self._robot.name = f"{self._name}_{self._num}"
