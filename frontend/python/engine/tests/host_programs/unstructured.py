"""A Host system creating entities without being declared structural."""

import vernon_dsl as vd

from Vernon.api.schema.vernon import (
    Application,
    Clock,
    World,
    entity_create,
)


@vd.host(meta=vd.meta(vernon_system="frame"))
class Builder:
    def run(self, world: World, clock: Clock) -> None:
        entity_create(world)


@vd.host
def start(app: Application) -> World:
    world = World.create()
    app.add_system(world, Builder())
    return world
