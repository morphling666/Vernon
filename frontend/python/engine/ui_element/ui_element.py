class UIElement:

    def __init__(self, **kwargs):
        self._impl = None
        self._gui = None

    def load_style_sheet(self, path):
        if self._gui is not None:
            self._gui.load_style_sheet(self, path)

    def handle(self):
        if self._impl is None:
            return -1
        return self._impl.handle()

    def add_child(self, elem):
        if self._gui is not None:
            self._gui.add_child(self, elem)
