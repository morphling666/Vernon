from engine.utils.event import EventBundle
import numpy as np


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

    def add_image(self,
                  image,
                  p_min=np.array([0.0, 0.0]),
                  p_max=np.array([1.0, 1.0])):
        self._impl.addImage(image, p_min, p_max)

    def add_color(self, color):
        self._impl.addColor(color)

    def clear_visual(self):
        self._impl.clearVisual()

    def add_child(self, elem):
        if self._gui is not None:
            self._gui.add_child(self, elem)

    def set_mouse_event_handler(self, handler):
        self._impl.setMouseEventHandler(handler)

    def set_keyboard_event_handler(self, handler):
        self._impl.setKeyboardEventHandler(handler)

    def set_wheel_event_handler(self, handler):
        self._impl.setWheelEventHandler(handler)
