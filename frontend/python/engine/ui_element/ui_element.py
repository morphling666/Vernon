from engine.utils.event import EventBundle


class UIElement(EventBundle):

    def __init__(self, **kwargs):
        super().__init__()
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

    def set_mouse_event_handler(self, handler):
        self._impl.setMouseEventHandler(handler)

    def set_keyboard_event_handler(self, handler):
        self._impl.setKeyboardEventHandler(handler)

    def set_wheel_event_handler(self, handler):
        self._impl.setWheelEventHandler(handler)
