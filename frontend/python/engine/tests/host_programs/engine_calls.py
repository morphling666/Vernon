"""Host code over the Engine C API, run in Python mode through libvcore."""

import vernon_dsl as vd
from vernon_dsl import f64, i32

from Vernon.api.schema.vernon import (
    CameraLens,
    component_get,
    component_has,
    component_remove,
    component_set,
    entity_create,
    name_get_value,
    name_set_value,
    world_create,
    world_destroy,
)


@vd.host(effects="io")
def lens(fov: f64) -> f64:
    world = world_create()
    entity = entity_create(world)
    component_set(world, entity, CameraLens(fov, 0.25, 100.0))
    had = component_has(world, entity, CameraLens)
    read = component_get(world, entity, CameraLens)
    component_remove(world, entity, CameraLens)
    has = component_has(world, entity, CameraLens)
    world_destroy(world)
    flags = (100.0 if had else 0.0) + (1000.0 if has else 0.0)
    return flags + read.vertical_fov * read.z_far


@vd.host(effects="io")
def named() -> i32:
    world = world_create()
    entity = entity_create(world)
    name_set_value(world, entity, "camera")
    read = name_get_value(world, entity)
    world_destroy(world)
    return len(read)


@vd.host(effects="io")
def lensless() -> f64:
    world = world_create()
    entity = entity_create(world)
    read = component_get(world, entity, CameraLens)
    return read.z_far
