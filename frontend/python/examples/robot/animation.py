from engine.system import System
from engine.application import Application
import os
from engine.ui_element.window import Window
from engine.ui_element.text import Text
from engine.ui_element.widget import Widget
import numpy as np


class Animation(System):

    def __init__(self, window, path):
        super().__init__(1)
        self.eyes = []
        self.eyes.append(path + "googly-a.png")
        self.eyes.append(path + "googly-b.png")
        self.eyes.append(path + "googly-c.png")
        self.eyes.append(path + "googly-d.png")
        self.eyes.append(path + "googly-e.png")
        self._time_stamp = 0
        self._window = window
        # self._window.add_color(np.array([87 / 255, 178 / 255, 222 / 255]))
        # self._window.add_image(self.eyes[0], np.array([0.0, 0.0]),
        #                        np.array([1.0, 1.0]))

    def fixed_update(self):
        idx = self._time_stamp % len(self.eyes)
        self._window.clear_visual()
        self._window.add_color(np.array([87 / 255, 178 / 255, 222 / 255]))
        self._window.add_image(self.eyes[idx], np.array([0.0, 0.1]),
                               np.array([0.3, 0.9]))
        self._window.add_image(self.eyes[idx], np.array([0.7, 0.1]),
                               np.array([1.0, 0.9]))

        self._time_stamp += 1


class TestApp(Application):

    def __init__(self, name) -> None:
        super().__init__()
        self.name = name
        self.add_ui(800, 480)
        self.window = self._ui.Window(name="Robot")
        anime = Animation(self.window,
                          os.path.join(os.path.dirname(__file__), "eyes/PNG/"))
        self.add_system(anime)

    def is_terminate(self):
        return self.web_sys.is_closed()


if __name__ == '__main__':
    app = TestApp("Anime")
    app.run()
