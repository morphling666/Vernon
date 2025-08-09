class UIElement:

    def __init__(self, **kwargs):
        self._handle = -1
        self._gui = None

    def add_child(self, elem):
        if self._gui is not None:
            self._gui.add_child(self, elem)
