from engine.robotics.robot import ArticulationSimBody, Robot
from engine.serializer import ParamField
from engine.system import Clock, Event, Phase, System


class TestEvent(Event):
    def __init__(self, value):
        self.value = value


class Skeleton:
    dof = ParamField(default=12, ui="Text")


class SimpleRobot(Robot):
    asset_id = ParamField(default="", ui="Text")
    skeleton = ParamField(default=Skeleton(), ui="Widget")

    def __init__(self, asset_id, scene=None):
        super().__init__(ArticulationSimBody("Simple Robot", scene))
        self.asset_id = asset_id
        self.load_prefab(asset_id=asset_id)


class SimpleSystem(System):
    phase = Phase.Fixed
    publishes = (TestEvent,)

    def __init__(self, robot):
        super().__init__()
        self._num = 0
        self._robot = robot
        self._name = self._robot.name

    def run(self, access, clock: Clock) -> None:
        self._num += 1
        self.publish(TestEvent(self._num))
        self._robot.name = f"{self._name}_{self._num}"


class EventPrinter(System):
    """Prints the events the simple system publishes, once per frame."""

    phase = Phase.Present
    reads = (TestEvent,)

    def run(self, access, clock: Clock) -> None:
        for event in self.events(TestEvent):
            print(f"event value={event.value}")
