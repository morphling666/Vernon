from engine.hot_reload import HotReload
from engine.lib_loader import libvcore
from engine.system import Clock, System


def _runner(system: System):
    return lambda time, step: system.run(Clock(time, step))


def _named(target) -> str:
    """A set's name, or a system class's."""
    return target if isinstance(target, str) else target.__qualname__


def _declaration(reads=(), writes=()):
    declaration = libvcore.PySystemDeclaration()
    declaration.reads = [component.__name__ for component in reads]
    declaration.writes = [component.__name__ for component in writes]
    return declaration


class GUI:
    _ui_lib = set()

    def __init__(self):
        self._impl = libvcore.PyGUI()

    def add_child(self, parent, child):
        self._impl.addChild(parent.handle(), child.handle())

    def load_style_sheet(self, elem, path):
        """local css for each elem"""
        self._impl.loadStyleSheet(elem._handle, path)

    def load_style_sheet(self, path):
        """global css"""
        self._impl.loadStyleSheet(path)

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
        self._systems = {}
        self._plugin = []
        self._ui = None
        self._impl = libvcore.PyApplication()

    def add_ui(self, name: str = "gui", width=1280, height=720) -> GUI:
        self._ui = GUI()
        self._impl.addGUI(name, width, height, self._ui._impl)
        return self._ui

    def is_terminate(self) -> bool:
        if self._ui is not None:
            return self._ui.is_closed()
        return False

    def add_plugin(self, plugin):
        if self._ui is None:
            self.add_ui()
        self._plugin.append(plugin)

    def add_system(self, system: System) -> int:
        """Adds the system to the schedule by its declaration; raises when it
        conflicts with the systems added before it."""
        declaration = _declaration(system.reads, system.writes)
        declaration.name = type(system).__qualname__
        declaration.phase = system.phase
        declaration.fixed_step = system.fixed_step
        declaration.structural = system.structural
        declaration.sets = list(system.sets)
        declaration.after = [_named(other) for other in system.after]
        declaration.before = [_named(other) for other in system.before]
        handle = self._impl.addSystem(
            declaration, system.world, _runner(system)
        )
        self._systems[handle] = system
        return handle

    def remove_system(self, handle):
        self._impl.removeSystem(handle)
        self._systems.pop(handle, None)

    def order_sets(self, *sets: str) -> None:
        """Orders the sets one after another, each system of a set before
        each of the next; raises when that closes a cycle."""
        self._impl.orderSets(list(sets))

    def run_if(self, target, condition, world=None, reads=()) -> None:
        """Runs the system class or set `target` only while `condition()`
        returns true. The condition reads only the `reads` components of
        `world`, and runs after the systems writing them."""
        self._impl.runIf(_named(target), _declaration(reads), world, condition)

    def set_fixed_step(self, handle, step: float) -> None:
        """Changes a fixed system's step, in seconds, from its last step on."""
        self._impl.setFixedStep(handle, step)

    def reload_system(self, handle, system):
        self._systems[handle] = system
        self._impl.setRun(handle, _runner(system))

    def hot_reload(self):
        if not HotReload._reloading:
            for handle in self.hot_reload_sys.keys():
                system = self.hot_reload_sys[handle]
                self.hot_reload_sys[handle] = HotReload.getLatest(system)
                self.reload_system(handle, self.hot_reload_sys[handle])

    def update(self) -> None:
        """Runs one frame; raises when a system fails, naming it."""
        self._impl.update()

    def run(self):
        # create ui before loop
        for plugin in self._plugin:
            plugin.create_ui(self._ui)
        self._impl.run()

    def shutdown(self):
        self._impl.shutdown()
        self._systems.clear()
        self._ui = None
        self._impl = None
        print("app shutdown")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.shutdown()
