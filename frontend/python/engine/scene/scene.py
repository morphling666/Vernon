from engine.lib_loader import libvcore
from engine.system import System


class SceneSystem(System):

    def __init__(self, attach_gui, name=""):
        '''Scene name and default scene'''
        super().__init__()
        self._impl = libvcore.PyScene(name, attach_gui._impl)

    def add_object(self, obj):
        self._impl.addObject(obj._impl)

    def update(self):
        self._impl.render()
