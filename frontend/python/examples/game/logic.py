from engine.system import System
from engine.hot_reload import HotReload
from engine.serializer import Serializer


@HotReload.register
@Serializer.register
class PlaySystem(System):

    def __init__(self):
        super().__init__()
        self._num = 0

    def update(self):
        self._num += 1

    def fixed_update(self):
        a = self.set_num()
        # print(f"python fixed update, num={self._num}")
        print(f"python hot reload, a={a}")

    def set_num(self):
        return self._num
