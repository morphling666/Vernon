import os

import numpy as np
from engine import api, application
from engine.system import Clock
from engine.view import View

BACKGROUND = np.array([87 / 255, 178 / 255, 222 / 255, 1.0])


class Animation(View):
    """Shows the next pair of eyes in the window each second."""

    def __init__(self, gui, path):
        super().__init__(gui)
        self.eyes = [
            path + f"googly-{letter}.png"
            for letter in ("a", "b", "c", "d", "e")
        ]
        self._time = 0.0

    def run(self, access, clock: Clock) -> None:
        self._time = clock.time
        super().run(access, clock)

    def view(self, access, ui) -> None:
        eye = self.eyes[int(self._time) % len(self.eyes)]
        with ui.window("Robot"):
            ui.fill(BACKGROUND)
            ui.image(eye, np.array([0.0, 0.1]), np.array([0.3, 0.9]))
            ui.image(eye, np.array([0.7, 0.1]), np.array([1.0, 0.9]))


if __name__ == "__main__":
    app = api.Application.create()
    try:
        app.open_window("Anime", 800, 480, True)
        application.add_system(
            app,
            api.World.create(),
            Animation(
                application.gui(app),
                os.path.join(os.path.dirname(__file__), "eyes/PNG/"),
            ),
        )
        app.run()
    finally:
        app.destroy()
