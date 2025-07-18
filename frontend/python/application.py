from lib_loader import libvcore
from system import SystemGraph


class GUI:

    def __init__(self, width, height):
        self.width = width
        self.height = height
        self.impl = libvcore.PyGUI(width, height)

    def update(self):
        self.impl.update()

    def post_update(self):
        self.impl.postUpdate()

    def is_closed(self):
        return self.impl.shouldClose()


class Application:

    def __init__(self):
        self.sys_graph = SystemGraph()
        self._ui = None

    def add_ui(self, width=1280, height=720) -> GUI:
        self._ui = GUI(width, height)
        return self._ui

    def is_terminate(self) -> bool:
        if self._ui is not None:
            return self._ui.is_closed()
        return False

    def run(self):
        while not self.is_terminate():
            # ui update
            if self._ui is not None:
                self._ui.update()
            self.sys_graph.run()
            # ui post_update
            if self._ui is not None:
                self._ui.post_update()
