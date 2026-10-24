import os

import engine.ui_element  # noqa: F401  (registers gui.Window)
import numpy as np
from engine.application import Application
from engine.system import Clock, Phase, System


class Animation(System):
    """Shows the next pair of eyes in the window each second."""

    phase = Phase.Present

    def __init__(self, window, path):
        super().__init__()
        self.eyes = []
        self.eyes.append(path + "googly-a.png")
        self.eyes.append(path + "googly-b.png")
        self.eyes.append(path + "googly-c.png")
        self.eyes.append(path + "googly-d.png")
        self.eyes.append(path + "googly-e.png")
        self._shown = None
        self._window = window
        # self._window.add_color(np.array([87 / 255, 178 / 255, 222 / 255]))
        # self._window.add_image(self.eyes[0], np.array([0.0, 0.0]),
        #                        np.array([1.0, 1.0]))

    def run(self, clock: Clock) -> None:
        idx = int(clock.time) % len(self.eyes)
        if idx == self._shown:
            return
        self._shown = idx
        self._window.clear_visual()
        self._window.add_color(np.array([87 / 255, 178 / 255, 222 / 255]))
        self._window.add_image(
            self.eyes[idx], np.array([0.0, 0.1]), np.array([0.3, 0.9])
        )
        self._window.add_image(
            self.eyes[idx], np.array([0.7, 0.1]), np.array([1.0, 0.9])
        )


class TestApp(Application):
    def __init__(self, name) -> None:
        super().__init__()
        self.name = name
        self.add_ui(800, 480)
        self.window = self._ui.Window(name="Robot")
        anime = Animation(
            self.window, os.path.join(os.path.dirname(__file__), "eyes/PNG/")
        )
        self.add_system(anime)

    def is_terminate(self):
        return self.web_sys.is_closed()


if __name__ == "__main__":
    app = TestApp("Anime")
    app.run()
