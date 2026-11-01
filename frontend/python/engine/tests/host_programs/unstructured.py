"""Host systems reaching the whole world without being declared structural:
Builder through a world it keeps, Grabber by taking the world in its run."""

import vernon_dsl as vd

from Vernon.api.schema.vernon import (
    Access,
    Application,
    Clock,
    World,
    entity_create,
)


@vd.host(meta=vd.meta(vernon_system="frame"))
class Builder:
    world: World

    def run(self, access: Access, clock: Clock) -> None:
        entity_create(self.world)


@vd.host(meta=vd.meta(vernon_system="frame"))
class Grabber:
    def run(self, world: World, clock: Clock) -> None:
        pass


@vd.host
def start(app: Application) -> World:
    world = World.create()
    app.add_system(world, Builder(world=world))
    return world


@vd.host
def grab(app: Application) -> World:
    world = World.create()
    app.add_system(world, Grabber())
    return world
