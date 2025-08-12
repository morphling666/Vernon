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
