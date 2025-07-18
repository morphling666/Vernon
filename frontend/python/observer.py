class Observer:

    def __init__(self, name, robot) -> None:
        self._name = name
        self._robot = robot

    def get_status(self):
        return self._robot.get_status()
