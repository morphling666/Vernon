from engine.system import System
from engine.ui_element.ui_element import ui_attr, create_ui
from engine.hot_reload import HotReload
from engine.serializer import Serializer


class SimpleObject:

    def __init__(self, name):
        self._name = name

    def name(self):
        return self._name


class SimpleObjectEditor:

    def __init__(self, obj):
        self._obj = obj

    def createGUI(self, gui):
        elem = create_ui(gui, self._obj)
        return elem


@HotReload.register
class SimpleSystem(System):

    def __init__(self):
        super().__init__()
        self._num = 0
        # self._obj = SimpleObject("simple_obj")
        # print(f"system name={self._obj.name()}")

    def update(self):
        self._num += 1

    def fixed_update(self):
        a = 1
        print(f"python fixed update, num={self._num}")
        #print(f"reload")
