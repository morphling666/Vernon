"""A Host app: test_host_app.py runs its world in Python mode beside a Python
system, and Vernon/api/tests builds its main into the HostPatrolApp
executable."""

import vernon_dsl as vd
from vernon_dsl import Matrix, Vector, f64, i32

from Vernon.api.schema.vernon import (
    Application,
    Clock,
    Entity,
    ParentFromLocal,
    Transform,
    TransformKind,
    World,
    WorldFromLocal,
    component_entities,
    component_get,
    component_set,
    entity_create,
    name_set_value,
    option_f64,
    option_i32,
    option_str,
    scene_save,
)


@vd.host(meta=vd.meta(vernon_system="frame", sets=("Motion",)))
class Patrol:
    """Drives every placed entity east at speed, turning back past reach."""

    speed: f64 = 2.0
    reach: f64 = 1.0

    def run(self, world: World, clock: Clock) -> None:
        rovers = component_entities(world, ParentFromLocal)
        for rover in rovers:
            placed = component_get(world, rover, ParentFromLocal)
            position = placed.transform.translation
            east = position[0] + self.speed * clock.step
            if east > self.reach or east < -self.reach:
                self.speed = -self.speed
            moved = vd.replace(
                placed.transform, translation=position.at[0].set(east)
            )
            component_set(world, rover, vd.replace(placed, transform=moved))


@vd.host(meta=vd.meta(vernon_system="frame", after=("Motion",)))
class Odometer:
    """Counts the frames each entity moved in, and names it by the count."""

    last: dict[Entity, f64]
    moves: dict[Entity, i32]

    def run(self, world: World, clock: Clock) -> None:
        rovers = component_entities(world, WorldFromLocal)
        for rover in rovers:
            placed = component_get(world, rover, WorldFromLocal)
            east = placed.transform.translation[0]
            if rover not in self.moves:
                self.moves[rover] = 0
            elif east != self.last[rover]:
                self.moves[rover] += 1
            self.last[rover] = east
            name_set_value(world, rover, f"rover {self.moves[rover]}")


@vd.host
def patrol_world(app: Application, speed: f64) -> World:
    """A new world of one rover, patrolling at speed, with its odometer."""
    world = World.create()
    rover = entity_create(world)
    identity = Matrix([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
    zero = Vector([0.0, 0.0, 0.0])
    placed = Transform(
        kind=TransformKind.rigid,
        rotation=identity,
        uniform_scale=0.0,
        scale=zero,
        linear=identity * 0.0,
        translation=zero,
    )
    component_set(world, rover, ParentFromLocal(Entity(), placed))
    name_set_value(world, rover, "rover")
    app.add_system(world, Patrol(speed=speed))
    app.add_system(world, Odometer())
    return world


@vd.host
def main() -> None:
    """Patrols for --frames frames of --step seconds at --speed, then saves
    the world to the scene --save names, if any."""
    app = Application.create()
    app.set_frame_step(option_f64("step", 0.0))
    world = patrol_world(app, option_f64("speed", 2.0))
    for _ in range(option_i32("frames", 0)):
        app.update()
    path = option_str("save", "")
    if len(path) > 0:
        scene_save(world, path)
    app.destroy()


if __name__ == "__main__":
    main()
