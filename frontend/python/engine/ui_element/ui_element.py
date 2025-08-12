class UIElement:

    def __init__(self, **kwargs):
        self._handle = -1
        self._impl = None
        self._gui = None

    def load_style_sheet(self, path):
        if self._gui is not None:
            self._gui.load_style_sheet(self, path)

    def add_child(self, elem):
        if self._gui is not None:
            self._gui.add_child(self, elem)
