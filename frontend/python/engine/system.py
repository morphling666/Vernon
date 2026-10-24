from dataclasses import dataclass

from engine.lib_loader import libvcore
from engine.utils.event import EventBundle

Phase = libvcore.Phase


@dataclass(frozen=True)
class Clock:
    """A schedule's time as a system sees it, in seconds: `time` is what the
    current step brings the world to, and `step` its length."""

    time: float
    step: float


class System(EventBundle):
    """What the application's schedule runs: `run(clock)` once per fixed step
    for a `Phase.Fixed` system, once per frame for `Phase.Frame` and
    `Phase.Present` ones.

    A subclass declares, as class attributes, its `phase`, the components of
    its `world` it `reads` and `writes`, as `engine.api` component classes,
    whether it is `structural` (it creates or destroys entities, so it reaches
    every component of its world, or of every world without one, and lists
    none), the `sets` it is in, by name, and the system classes or set names
    it runs `after` and `before`. A fixed system may set its
    `fixed_step` in seconds, also per instance before it is added; None takes
    the application's, and `Application.set_fixed_step` changes it later.
    The schedule orders systems by these declarations, and the engine raises
    when a running system reaches past them."""

    phase = Phase.Frame
    fixed_step = None
    reads = ()
    writes = ()
    structural = False
    sets = ()
    after = ()
    before = ()

    def __init__(self, world=None):
        super().__init__()
        self.world = world

    def run(self, clock: Clock) -> None:
        pass
