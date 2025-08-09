from engine.lib_loader import libvcore
from engine.system import SystemGraph
from engine.hot_reload import HotReload
from engine.serializer import Serializer


class GUI:
    _ui_lib = set()

    def __init__(self, width, height):
        self.width = width
        self.height = height
        self._impl = libvcore.PyGUI(width, height)

    def add_child(self, parent, child):
        self._impl.addChild(parent._handle, child._handle)

    def update(self):
        self._impl.update()

    def post_update(self):
        self._impl.postUpdate()

    def is_closed(self):
        return self._impl.shouldClose()

    @classmethod
    def register(cls, elem_cls):

        def build_element(gui, **kwargs):
            elem = elem_cls(**kwargs)
            return elem_cls.build_element(gui, elem, **kwargs)

        class_name = elem_cls.__name__
        print(f"register={class_name}")
        setattr(cls, class_name, build_element)

        if class_name not in cls._ui_lib:
            cls._ui_lib.add(class_name)

        return elem_cls


class Application:

    def __init__(self):
        self.sys_graph = SystemGraph()
        self.hot_reload_sys = {}
        self._ui = None

    def add_ui(self, width=1280, height=720) -> GUI:
        self._ui = GUI(width, height)
        return self._ui

    def is_terminate(self) -> bool:
        if self._ui is not None:
            return self._ui.is_closed()
        return False

    def create_ui(self):
        pass

    def add_system(self, system):
        handle = self.sys_graph.addSystem(system)
        if hasattr(system, "_unique_uuid"):
            self.hot_reload_sys[handle] = system
        return handle

    def remove_system(self, handle):
        self.sys_graph.removeSystem(handle)

    def reload_system(self, handle, system):
        self.sys_graph.reloadSystem(handle, system)

    def hot_reload(self):
        if not HotReload._reloading:
            for handle in self.hot_reload_sys.keys():
                system = self.hot_reload_sys[handle]
                self.hot_reload_sys[handle] = HotReload.getLatest(system)
                self.reload_system(handle, self.hot_reload_sys[handle])

    def run(self):
        # create ui before loop
        self.create_ui()
        while not self.is_terminate():
            self.hot_reload()
            # ui update
            if self._ui is not None:
                self._ui.update()
            self.sys_graph.run()
            # ui post_update
            if self._ui is not None:
                self._ui.post_update()

    def shutdown(self):
        self.sys_graph = None
        self._ui = None
        print("app shutdown")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.shutdown()
