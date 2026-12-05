from dataclasses import dataclass

from engine.lib_loader import libvcore

Phase = libvcore.Phase


@dataclass(frozen=True)
class Clock:
    """A schedule's time as a system sees it, in seconds: `time` is the game
    time the current step brings the world to, and `step` its length, which
    gameplay reads; `real_time` and `real_step` are on the real clock, which
    pausing and the time scale leave alone, for what follows the person, as
    a camera does."""

    time: float
    step: float
    real_time: float
    real_step: float


class Event:
    """Base of the events systems publish and read: things that happen, as a
    swing hitting, rather than facts, which are components. An event lives in
    its system's world until every system reading it has read it, and is
    named by its class's `__qualname__`."""


# The events the engine publishes, kept as native values, with the cursor
# class reading each.
_ENGINE_EVENTS = {libvcore.ViewportInput: libvcore.ViewportInputCursor}


def is_event(read) -> bool:
    """Whether a system's read is of events rather than of a component."""
    return read in _ENGINE_EVENTS or (
        isinstance(read, type) and issubclass(read, Event)
    )


def event_name(event_type: type) -> str:
    """The name systems declare reading and publishing `event_type` by."""
    if event_type in _ENGINE_EVENTS:
        return event_type.event_name
    return event_type.__qualname__


def open_cursor(world, event_type: type):
    """A cursor over the events of `event_type` published on `world` from
    now on."""
    if event_type in _ENGINE_EVENTS:
        return _ENGINE_EVENTS[event_type](world)
    return libvcore.EventCursor(world, event_type.__qualname__)


class System:
    """What the application's schedule runs on the world it is added on
    (`application.add_system`): `run(access, clock)` once per fixed step for
    a `Phase.Fixed` system, once per frame for `Phase.Frame` and
    `Phase.Present` ones. `access` is the system's `api.Access`, valid only
    during that run, which reaches the components and events it declares;
    None for a system on no world. A `structural` system runs `run(world,
    clock)` with the whole `api.World` instead, as only it creates and
    destroys entities.

    A subclass declares, as class attributes, its `phase`, the components of
    its world it `reads` and `writes`, as `engine.api` component classes,
    the `Event` classes it reads (in `reads`) and `publishes`, whether it is
    `structural` (it reaches every component and event of its world, or of
    every world without one, and lists none), the `sets` it is in, by name,
    and the system classes or set names it runs `after` and `before`. A
    fixed system may set its `fixed_step` in seconds, also per instance
    before it is added; None takes the application's, and
    `application.set_fixed_step` changes it later. The schedule orders
    systems by these declarations, publishers before the readers of their
    events, and the engine raises when a running system reaches past them,
    as when it uses the whole world without being structural."""

    phase = Phase.Frame
    fixed_step = None
    reads = ()
    writes = ()
    publishes = ()
    structural = False
    sets = ()
    after = ()
    before = ()

    def __init__(self):
        # The world it is added on, and the cursors over the events it reads,
        # opened then.
        self._world = None
        self._cursors = {}

    def run(self, access, clock: Clock) -> None:
        pass

    def publish(self, event: Event) -> None:
        """Publishes the event, one of those it declares, on its world."""
        libvcore.publishEvent(self._world, type(event).__qualname__, event)

    def events(self, event_type: type) -> list:
        """The events of `event_type` published since this system last read
        them, in the order published."""
        return self._cursors[event_type].read()
