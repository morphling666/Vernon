"""What plain Python adds to an Engine API application.

The application is the Engine API `Application`, the same from Python, Host
code in Python mode and AOT Host code: `api.Application.create()` makes one,
`app.open_window` gives it its window, `app.run` or `app.update` runs it, and
`app.destroy` destroys it, with its systems and every API object. Host code
adds its systems with `app.add_system(world, system)`; this adds Python ones,
which run only in Python mode, as `add_system(app, world, system)`.
"""

from engine import api
from engine.lib_loader import libvcore
from engine.system import Clock, System, event_name, is_event, open_cursor

Application = api.Application


def _runner(system: System, world):
    def run(access, time, step, real_time, real_step):
        clock = Clock(time, step, real_time, real_step)
        if system.structural:
            system.run(world, clock)
        else:
            system.run(api.Access(access) if access else None, clock)

    return run


def _named(target) -> str:
    """A set's name, or a system class's."""
    return target if isinstance(target, str) else target.__qualname__


def gui(app: Application) -> libvcore.PyGUI:
    """The application's window, which Python views build into; raises once
    the application is destroyed, or while it has no window."""
    return libvcore.PyGUI(app)


def add_system(app: Application, world, system: System) -> int:
    """Adds the system to the application's schedule to run on `world`, None
    for a system reaching no world, by its declaration; raises when it
    conflicts with the systems added before it. Returns its handle."""
    declaration = libvcore.PySystemDeclaration()
    declaration.name = type(system).__qualname__
    declaration.phase = system.phase
    declaration.fixed_step = system.fixed_step
    declaration.reads = [
        read.__name__ for read in system.reads if not is_event(read)
    ]
    declaration.event_reads = [
        event_name(read) for read in system.reads if is_event(read)
    ]
    declaration.writes = [component.__name__ for component in system.writes]
    declaration.publishes = [event_name(event) for event in system.publishes]
    declaration.structural = system.structural
    declaration.sets = list(system.sets)
    declaration.after = [_named(other) for other in system.after]
    declaration.before = [_named(other) for other in system.before]
    handle = libvcore.add_python_system(
        app, declaration, world, _runner(system, world)
    )
    # The schedule refuses a system reading events on no world. The cursors
    # live as long as the system, which the schedule holds while it runs it.
    system._world = world
    system._cursors = {
        read: open_cursor(world, read)
        for read in system.reads
        if is_event(read)
    }
    return handle


def remove_system(app: Application, handle: int) -> None:
    """Removes the system `add_system` returned `handle` for; nothing for one
    removed already."""
    libvcore.remove_python_system(app, handle)


def order_sets(app: Application, *sets: str) -> None:
    """Orders the sets one after another, each system of a set before each of
    the next; raises when that closes a cycle."""
    libvcore.order_sets(app, list(sets))


def set_fixed_step(app: Application, handle: int, step: float) -> None:
    """Changes a fixed Python system's step, in seconds, from its last step
    on."""
    libvcore.set_python_system_step(app, handle, step)


def set_time_control(app: Application, world, entity) -> None:
    """Makes the game clock follow the `api.TimeControl` of `entity`, read at
    the start of each frame, so writing it pauses or scales the game from the
    next frame; raises when the entity is not alive."""
    libvcore.set_time_control(app, world, entity)
