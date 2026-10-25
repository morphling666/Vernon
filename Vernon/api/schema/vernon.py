"""The Engine C API: worlds, entities, their core components, viewports."""

from engine.api_gen.declarations import (
    Mat3d,
    Str,
    Vec3d,
    Vec3f,
    api,
    component,
    enum,
    f64,
    function,
    handle,
    struct,
    u32,
    u64,
)

api("vernon", version=0)

World = handle(
    "World",
    owned=True,
    cpp="vernon::world::World",
    header="world/world.h",
)
"""Entities and their components, deriving world transforms and what
renderers draw."""

Entity = handle(
    "Entity",
    within=World,
    cpp="vernon::world::Entity",
    header="world/entity.h",
)
"""A generational reference to an entity of a World; always passed with its
world."""

Viewport = handle(
    "Viewport",
    owned=True,
    depends_on=World,
    cpp="vernon::SceneViewport",
    header="scene/scene_viewport.h",
)
"""Renders a world from one of its cameras, lit by its sun, into a display
image, and picks the entity drawn at a pixel."""


@enum
class TransformKind:
    """The kind of a Transform: the narrowest one representing it."""

    rigid = 0
    similarity = 1
    vector_scale = 2
    affine = 3


@struct(
    cpp="vernon::SpaceTransform",
    header="scene/transform_hierarchy.h",
    convert="api/transform_abi.h",
)
class Transform:
    """A transform between two spaces, mapping p to linear * p +
    translation. Fields its kind does not use are zero when read and
    ignored when written."""

    kind: TransformKind
    rotation: Mat3d
    """Of rigid, similarity and vector-scale transforms."""
    uniform_scale: f64
    """Of similarity transforms."""
    scale: Vec3d
    """Of vector-scale transforms, applied before the rotation."""
    linear: Mat3d
    """Of affine transforms."""
    translation: Vec3d


@struct
class Extent:
    """A size in pixels."""

    width: u32
    height: u32


@component("vernon:Name", cpp="vernon::world::Name", header="world/name.h")
class Name:
    """What a person calls the entity; not unique."""

    value: Str


@component(
    "vernon:OwnedBy", cpp="vernon::world::OwnedBy", header="world/owned_by.h"
)
class OwnedBy:
    """The entity is a part of owner and is destroyed with it."""

    owner: Entity


@component(
    "vernon:ParentFromLocal",
    cpp="vernon::ParentFromLocal",
    header="scene/transform_hierarchy.h",
)
class ParentFromLocal:
    """Maps the entity's local space to its spatial parent's, or to world
    space without a parent. Destroying the parent leaves the entity in world
    space, where its parent last placed it."""

    parent: Entity
    transform: Transform


@component(
    cpp="vernon::WorldFromLocal",
    header="scene/transform_hierarchy.h",
    derived=True,
)
class WorldFromLocal:
    """Maps the entity's local space to world space; an entity has one when
    it and its spatial parents have a ParentFromLocal."""

    transform: Transform


@component(
    "vernon:CameraLens",
    cpp="vernon::CameraLens",
    header="scene/render_components.h",
)
class CameraLens:
    """A perspective camera looking down local -Z with local +Y up."""

    vertical_fov: f64
    """In radians."""
    z_near: f64
    z_far: f64


@component(
    "vernon:Sunlight",
    cpp="vernon::Sunlight",
    header="scene/render_components.h",
)
class Sunlight:
    """Light of radiance from infinitely far away along the entity's local
    -Z. A frame draws one sun."""

    radiance: Vec3f


@component(
    "vernon:TimeControl",
    cpp="vernon::world::TimeControl",
    header="world/schedule.h",
)
class TimeControl:
    """How the game clock of the schedule pointed at the entity follows the
    real clock: by scale times the real step, or not at all while paused.
    The schedule reads it at the start of each run."""

    scale: f64
    """Not negative."""
    paused: bool


@function(effects="io")
def world_create() -> World:
    """An empty world."""


@function(effects="write")
def entity_create(world: World) -> Entity:
    """A new entity without components."""


@function(effects="write")
def entity_destroy(world: World, entity: Entity) -> None:
    """Destroys the entity, the entities it owns, recursively, and detaches
    the entities placed in its space."""


@function(effects="read")
def entity_alive(world: World, entity: Entity) -> bool:
    """Whether the entity is alive in the world."""


@function(effects="read")
def entity_id(world: World, entity: Entity) -> u64:
    """The id the entity keeps across saves and loads; never 0."""


@function(effects="read")
def entity_find(world: World, id: u64) -> Entity:
    """The living entity keeping id; none without one."""


@function(effects="write")
def spawn_part(
    world: World, name: Str, parent: Entity, parent_from_local: Transform
) -> Entity:
    """An entity named name placed in parent's space and owned by it; in
    world space and unowned for none."""


@function(effects="write")
def import_model(world: World, path: Str, parent: Entity) -> Entity:
    """Places the model file's nodes, each an entity owned by its parent
    node, with their meshes and materials; the roots sit in parent's space
    and are owned by it. Returns the first root. Animations are not
    played."""


@function(effects="pure")
def look_at(eye: Vec3d, focus: Vec3d, up: Vec3d) -> Transform:
    """The rigid transform placing a camera at eye looking at focus, with up
    toward the image's top row."""


@function(effects="io")
def viewport_create(world: World, extent: Extent, sky: Str) -> Viewport:
    """A viewport of the world displaying extent pixels in front of the cube
    map asset sky. Needs the graphics runtime an application starts."""


@function(effects="io")
def viewport_resize(viewport: Viewport, extent: Extent) -> None:
    """Resizes the display."""


@function(effects="read")
def viewport_extent(viewport: Viewport) -> Extent:
    """The display's size."""


@function(effects="io")
def viewport_render(viewport: Viewport, camera: Entity) -> None:
    """Renders a frame of camera, a placed entity with a CameraLens."""


@function(effects="io")
def viewport_pick(viewport: Viewport, column: u32, row: u32) -> Entity:
    """The entity drawn at the pixel in the last rendered frame; none
    outside the display or where nothing was drawn."""
