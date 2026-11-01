"""A Host system calling an extern only Python implements, as a desktop
build binds a learned policy (world/design.md, "Platform-specific parts are
externs"); the test's binding raises."""

import vernon_dsl as vd
from vernon_dsl import f64

from Vernon.api.schema.vernon import (
    Access,
    Application,
    Clock,
    World,
)


@vd.extern(symbol="faulty_policy", effects="pure")
def policy(observation: f64) -> f64: ...


@vd.host(meta=vd.meta(vernon_system="frame"))
class Faulty:
    action: f64 = 0.0

    def run(self, access: Access, clock: Clock) -> None:
        self.action = policy(clock.time)


@vd.host
def start(app: Application) -> World:
    world = World.create()
    app.add_system(world, Faulty())
    return world
