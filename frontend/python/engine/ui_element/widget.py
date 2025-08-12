from engine.ui_element.ui_element import UIElement
from engine.application import GUI
from engine.lib_loader import libvcore


@GUI.register
class Widget(UIElement):

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._name = kwargs.get("name", "Widget")

    @staticmethod
    def build_element(gui, elem, **kwargs):
        elem._handle = gui._impl.buildWidget(elem._name)
        elem._impl = libvcore.PyWidget(elem._handle, gui._impl)
        elem._gui = gui
        return elem
