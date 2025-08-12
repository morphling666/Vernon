import sys
import os

from engine.utils.event import EventBundle


class System(EventBundle):

    def __init__(self, tick=0.02):
        super().__init__()
        self.tick_interval = tick

    def update(self):
        pass

    def fixed_update(self):
        pass
