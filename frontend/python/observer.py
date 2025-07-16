class Observer:

    def __init__(self, name, env, manager) -> None:
        self._name = name
        self._env = env
        self._manager = manager

    def get_status(self):
        return self._manager.get_status()
