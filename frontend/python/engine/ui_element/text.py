from engine.ui_element.ui_element import UIElement
from engine.application import GUI
from engine.lib_loader import libvcore


@GUI.register
class Text(UIElement):

    def __init__(self, **kwargs):
        super().__init__(**kwargs)
        self._content = kwargs.get("content", "")

    @staticmethod
    def build_element(gui, elem, **kwargs):
        elem._handle = gui._impl.buildText(elem._content)
        elem._impl = libvcore.PyText(elem._handle, gui._impl)
        elem._gui = gui
        return elem

    def set_content(self, content):
        self._impl.setContent(content)
