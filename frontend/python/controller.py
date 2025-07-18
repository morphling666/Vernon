class Controller:

    def __init__(self, name, manager) -> None:
        self._name = name
        self._manager = manager
        self._model = None

    def step(self, status):
        cmd = self._model.inference(status)
        self._manager.set_cmd(cmd)
