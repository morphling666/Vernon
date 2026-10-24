from engine.robotics.robot import ArticulationSimBody, Robot
from engine.serializer import ParamField
from engine.system import Clock, Phase, System


class TestEvent:
    def __init__(self, value):
        self.value = value


class Skeleton:
    dof = ParamField(default=12, ui="Text")


class SimpleRobot(Robot):
    path = ParamField(default="", ui="Text")
    skeleton = ParamField(default=Skeleton(), ui="Widget")

    def __init__(self, path, scene=None):
        super().__init__(ArticulationSimBody("Simple Robot", scene))
        self.path = path
        self.import_from_urdf(path=path)


# @HotReload.register
class SimpleSystem(System):
    phase = Phase.Fixed

    def __init__(self, robot):
        super().__init__()
        self._num = 0
        self._robot = robot
        self._name = self._robot.name

    def run(self, clock: Clock) -> None:
        self._num += 1
        self.publish(TestEvent(self._num))
        self._robot.name = f"{self._name}_{self._num}"
