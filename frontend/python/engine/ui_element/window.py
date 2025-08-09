from engine.ui_element.ui_element import UIElement
from engine.application import GUI


@GUI.register
class Window(UIElement):

    def __init__(self, **kwargs):
        super().__init__(**kwargs)

    @staticmethod
    def build_element(gui, elem, **kwargs):
        elem._handle = gui._impl.buildWindow("window")
        elem._gui = gui
        return elem
