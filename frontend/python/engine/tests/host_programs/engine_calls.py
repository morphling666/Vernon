"""Host code over the Engine C API, run in Python mode through libvcore."""

import vernon_dsl as vd
from vernon_dsl import f64, i32

from Vernon.api.schema.vernon import (
    CameraLens,
    World,
    entity_create,
    name_get_value,
    name_set_value,
)


@vd.host(effects="io")
def lens(fov: f64) -> f64:
    world = World.create()
    access = world.access()
    entity = entity_create(world)
    access.set(entity, CameraLens(fov, 0.25, 100.0))
    had = access.has(entity, CameraLens)
    read = access.get(entity, CameraLens)
    access.remove(entity, CameraLens)
    has = access.has(entity, CameraLens)
    world.destroy()
    flags = (100.0 if had else 0.0) + (1000.0 if has else 0.0)
    return flags + read.vertical_fov * read.z_far


@vd.host(effects="io")
def named() -> i32:
    world = World.create()
    access = world.access()
    entity = entity_create(world)
    name_set_value(access, entity, "camera")
    read = name_get_value(access, entity)
    world.destroy()
    return len(read)


@vd.host(effects="io")
def lensless() -> f64:
    world = World.create()
    entity = entity_create(world)
    read = world.access().get(entity, CameraLens)
    return read.z_far
