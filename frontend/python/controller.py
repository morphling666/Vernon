class Controller:

    def __init__(self, name) -> None:
        self._name = name
        self._model = None

    def step(self, status):
        return self._model.inference(status)
