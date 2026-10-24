import os

import numpy as np
from engine import api
from engine.application import Application
from engine.system import Clock
from engine.view import View

BACKGROUND = np.array([87 / 255, 178 / 255, 222 / 255, 1.0])


class Animation(View):
    """Shows the next pair of eyes in the window each second."""

    def __init__(self, world, gui, path):
        super().__init__(world, gui)
        self.eyes = [
            path + f"googly-{letter}.png"
            for letter in ("a", "b", "c", "d", "e")
        ]
        self._time = 0.0

    def run(self, clock: Clock) -> None:
        self._time = clock.time
        super().run(clock)

    def view(self, ui) -> None:
        eye = self.eyes[int(self._time) % len(self.eyes)]
        with ui.window("Robot"):
            ui.fill(BACKGROUND)
            ui.image(eye, np.array([0.0, 0.1]), np.array([0.3, 0.9]))
            ui.image(eye, np.array([0.7, 0.1]), np.array([1.0, 0.9]))


class TestApp(Application):
    def __init__(self, name) -> None:
        super().__init__()
        self.name = name
        gui = self.add_ui(name, 800, 480)
        self.world = api.world_create()
        self.add_system(
            Animation(
                self.world,
                gui,
                os.path.join(os.path.dirname(__file__), "eyes/PNG/"),
            )
        )


if __name__ == "__main__":
    app = TestApp("Anime")
    app.run()
