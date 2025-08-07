from engine.application import Application
from engine.ui_element.window import Window
from engine.ui_element.text import Text
from simple_system import SimpleSystem
from engine.hot_reload import HotReload
import time


class SimpleApp(Application):

    def __init__(self):
        super().__init__()
        self.system = SimpleSystem()
        id = self.add_system(system=self.system)
        print(f"system id={id}")
        self.add_ui()

    def create_ui(self):
        window = self._ui.Window()
        print(f"window id={window._handle}")
        text = self._ui.Text()
        print(f"text id={text._handle}")
        window.add_child(text)


with SimpleApp() as app:
    app.run()
    # app.loop()
