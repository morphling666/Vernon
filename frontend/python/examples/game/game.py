from engine.application import Application
from logic import PlaySystem


class Game(Application):

    def __init__(self):
        super().__init__()
        self._count = 0
        system = PlaySystem()
        id = self.add_system(system=system)
        print(f"system id={id}")

    def is_terminate(self):
        self._count += 1
        return False
        # return self._count > 100000


app = Game()
app.run()
