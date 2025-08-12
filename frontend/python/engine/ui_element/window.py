from engine.ui_element.ui_element import UIElement
from engine.application import GUI
from engine.lib_loader import libvcore


@GUI.register
class Window(UIElement):

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._name = kwargs.get("name", "Window")

    @staticmethod
    def build_element(gui, elem, **kwargs):
        elem._handle = gui._impl.buildWindow(elem._name)
        elem._impl = libvcore.PyWindow(elem._handle, gui._impl)
        elem._gui = gui
        return elem
