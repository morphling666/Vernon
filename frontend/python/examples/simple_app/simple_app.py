from system import System
from application import Application


class SimpleSystem(System):

    def __init__(self):
        super().__init__()
        self._num = 0

    def update(self):
        self._num += 1

    def fixed_update(self):
        print(f"python fixed update, num={self._num}")


class SimpleApp(Application):

    def __init__(self):
        super().__init__()
        self._count = 0
        system = SimpleSystem()
        id = self.sys_graph.addSystem(system=system)
        print(f"system id={id}")

    def is_terminate(self):
        self._count += 1
        return self._count > 100000


app = SimpleApp()
app.run()
