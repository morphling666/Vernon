from engine.hot_reload import HotReload
from engine.lib_loader import libvcore
from engine.system import Clock, System, event_name, is_event, open_cursor


def _runner(system: System):
    return lambda time, step, real_time, real_step: system.run(
        Clock(time, step, real_time, real_step)
    )


def _named(target) -> str:
    """A set's name, or a system class's."""
    return target if isinstance(target, str) else target.__qualname__


def _declaration(reads=(), writes=()):
    declaration = libvcore.PySystemDeclaration()
    declaration.reads = [read.__name__ for read in reads if not is_event(read)]
    declaration.event_reads = [
        event_name(read) for read in reads if is_event(read)
    ]
    declaration.writes = [component.__name__ for component in writes]
    return declaration


class GUI:
    """The application's main window, which views build into."""

    def __init__(self):
        self._impl = libvcore.PyGUI()

    def is_closed(self):
        return self._impl.shouldClose()


class Application:
    def __init__(self):
        self._systems = {}
        self._ui = None
        self._impl = libvcore.PyApplication()

    def add_ui(
        self, name: str = "gui", width=1280, height=720, vsync=True
    ) -> GUI:
        self._ui = GUI()
        self._impl.addGUI(name, width, height, self._ui._impl, vsync)
        return self._ui

    def is_terminate(self) -> bool:
        if self._ui is not None:
            return self._ui.is_closed()
        return False

    def add_system(self, system: System) -> int:
        """Adds the system to the schedule by its declaration; raises when it
        conflicts with the systems added before it."""
        declaration = _declaration(system.reads, system.writes)
        declaration.name = type(system).__qualname__
        declaration.phase = system.phase
        declaration.fixed_step = system.fixed_step
        declaration.publishes = [
            event_name(event) for event in system.publishes
        ]
        declaration.structural = system.structural
        declaration.sets = list(system.sets)
        declaration.after = [_named(other) for other in system.after]
        declaration.before = [_named(other) for other in system.before]
        handle = self._impl.addSystem(
            declaration, system.world, _runner(system)
        )
        # addSystem refuses a system reading events on no world.
        system._cursors = {
            read: open_cursor(system.world, read)
            for read in system.reads
            if is_event(read)
        }
        self._systems[handle] = system
        return handle

    def remove_system(self, handle):
        self._impl.removeSystem(handle)
        removed = self._systems.pop(handle, None)
        if removed is not None:
            # A cursor left open would keep its events for ever.
            removed._cursors = {}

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

    def set_time_control(self, world, entity) -> None:
        """Makes the game clock follow the `api.TimeControl` of `entity`,
        read at the start of each frame, so writing it pauses or scales the
        game from the next frame; raises when the entity is not alive."""
        self._impl.setTimeControl(world, entity)

    def reload_system(self, handle, system):
        system._cursors = self._systems[handle]._cursors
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
        self._impl.run()

    def shutdown(self):
        self._impl.shutdown()
        for system in self._systems.values():
            system._cursors = {}
        self._systems.clear()
        self._ui = None
        self._impl = None
        print("app shutdown")

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.shutdown()
