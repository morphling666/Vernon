import sys
import os

from engine.lib_loader import libvcore


class System:

    def __init__(self, tick=0.02):
        self.tick_interval = tick

    def update(self):
        pass

    def fixed_update(self):
        pass


class SystemGraph:

    def __init__(self):
        self.impl = libvcore.PySystemGraph()
        self._systems = {}

    def addSystem(self, system) -> int:
        handle = self.impl.addSystem([], system.tick_interval)
        self._systems[handle] = system
        self.impl.setUpdateCallback(handle, system.update)
        self.impl.setFixedUpdateCallback(handle, system.fixed_update)
        return handle

    def removeSystem(self, id):
        self.impl.removeSystem(id)

    def reloadSystem(self, id, system):
        self._systems[id] = system
        self.impl.setUpdateCallback(id, system.update)
        self.impl.setFixedUpdateCallback(id, system.fixed_update)

    def run(self):
        self.impl.run()
