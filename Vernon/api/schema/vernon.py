"""The Engine C API: worlds, entities, their core components, viewports."""

from __future__ import annotations

from enum import IntEnum
from typing import TypeVar

import vernon_dsl as vd
from vernon_dsl import Matrix, Vector, f32, f64, u32, u64

T = TypeVar("T")

# Every non-pure function asks vernon::api::impl::allow whether the running
# system may make the call (api/impl/effects_impl.cpp). A component
# accessor names its component's Struct with `accesses`; the registry checks
# it against the system's declared reads and writes.
vd.library(
    "vernon_engine",
    version=0,
    meta=vd.meta(cpp_namespace="vernon::api::impl", effect_check="allow"),
)


@vd.handle(
    c_type="VernonEngineWorld",
    meta=vd.meta(cpp="vernon::world::World", header="world/world.h"),
)
class World:
    """Entities and their components, deriving world transforms and what
    renderers draw."""


@vd.handle(
    c_type="VernonEngineEntity",
    meta=vd.meta(
        cpp="vernon::world::Entity",
        header="world/entity.h",
        convert="convert",
    ),
)
class Entity:
    """A generational reference to an entity of a World; always passed with its
    world."""


@vd.handle(
    c_type="VernonEngineViewport",
    meta=vd.meta(
        depends_on="World",
        cpp="vernon::SceneViewport",
        header="scene/scene_viewport.h",
    ),
)
class Viewport:
    """Renders a world from one of its cameras, lit by its sun, into a display
    image, and picks the entity drawn at a pixel."""


@vd.handle(
    c_type="VernonEngineTerrain",
    meta=vd.meta(
        depends_on="World",
        cpp="vernon::Terrain",
        header="terrain/terrain.h",
    ),
)
class Terrain:
    """Draws an entity's PlanetTerrain or Landscape with the tiles a camera
    selects, as entities owned by it that scene files do not save. Destroying
    it destroys the tiles."""


@vd.handle(
    c_type="VernonEngineAnimator",
    meta=vd.meta(
        depends_on="World",
        cpp="vernon::api::Animator",
        header="api/animator.h",
    ),
)
class Animator:
    """Plays the clips of a prefab instance's model on the skeletons of its
    parts, on a clock of its own. Once the parts are spawned again, as loading
    a scene does, it poses nothing."""


@vd.enum(c_type="VernonEngineTransformKind")
class TransformKind(IntEnum):
    """The kind of a Transform: the narrowest one representing it."""

    rigid = 0
    similarity = 1
    vector_scale = 2
    affine = 3


@vd.struct(shared=True, c_type="VernonEngineTransform")
class Transform:
    """A transform between two spaces, mapping p to linear * p +
    translation. Fields its kind does not use are zero when read and
    ignored when written."""

    kind: TransformKind
    rotation: Matrix[f64, 3, 3]
    """Of rigid, similarity and vector-scale transforms."""
    uniform_scale: f64
    """Of similarity transforms."""
    scale: Vector[f64, 3]
    """Of vector-scale transforms, applied before the rotation."""
    linear: Matrix[f64, 3, 3]
    """Of affine transforms."""
    translation: Vector[f64, 3]


@vd.struct(shared=True, c_type="VernonEngineExtent")
class Extent:
    """A size in pixels."""

    width: u32
    height: u32


@vd.struct(shared=True, c_type="VernonEngineViewportLook")
class ViewportLook:
    """How a viewport grades its frames and hazes distant surfaces."""

    exposure_compensation: f32
    """Stops added to the fixed exposure; positive brightens."""
    bloom: f32
    """The bloom's share of the displayed color, in [0, 1]."""
    contrast: f32
    """The power the tone curve's output is raised to; 1 keeps it, and
    higher deepens shadows and midtones."""
    saturation: f32
    """Scales chroma after the tone curve; 1 keeps it."""
    fog_density: f32
    """Extinction per meter at fog_height; 0 disables the fog."""
    fog_falloff: f32
    """Per meter: the density divides by e every 1 / fog_falloff meters
    higher; positive."""
    fog_height: f32
    """Along fog_up, in world meters."""
    fog_up: Vector[f32, 3]
    """The world's up, along which the fog thins."""


@vd.struct(
    shared=True,
    c_type="VernonEngineName",
    meta=vd.meta(component="vernon:Name"),
)
class Name:
    """What a person calls the entity; not unique."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="Name"),
)
def name_get_value(world: World, entity: Entity) -> str: ...


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Name"),
)
def name_set_value(world: World, entity: Entity, value: str) -> None: ...


@vd.struct(
    shared=True,
    c_type="VernonEngineOwnedBy",
    meta=vd.meta(component="vernon:OwnedBy"),
)
class OwnedBy:
    """The entity is a part of owner and is destroyed with it."""

    owner: Entity


@vd.struct(
    shared=True,
    c_type="VernonEngineParentFromLocal",
    meta=vd.meta(component="vernon:ParentFromLocal"),
)
class ParentFromLocal:
    """Maps the entity's local space to its spatial parent's, or to world
    space without a parent. Destroying the parent leaves the entity in world
    space, where its parent last placed it."""

    parent: Entity
    transform: Transform


@vd.struct(
    shared=True,
    c_type="VernonEngineWorldFromLocal",
    meta=vd.meta(derived=True),
)
class WorldFromLocal:
    """Maps the entity's local space to world space; an entity has one when
    it and its spatial parents have a ParentFromLocal."""

    transform: Transform


@vd.struct(
    shared=True,
    c_type="VernonEngineCameraLens",
    meta=vd.meta(component="vernon:CameraLens"),
)
class CameraLens:
    """A perspective camera looking down local -Z with local +Y up."""

    vertical_fov: f64
    """In radians."""
    z_near: f64
    z_far: f64


@vd.struct(
    shared=True,
    c_type="VernonEngineSunlight",
    meta=vd.meta(component="vernon:Sunlight"),
)
class Sunlight:
    """Light of radiance from infinitely far away along the entity's local
    -Z. A frame draws one sun."""

    radiance: Vector[f32, 3]


@vd.struct(
    shared=True,
    c_type="VernonEngineMeshRenderer",
    meta=vd.meta(component="vernon:MeshRenderer"),
)
class MeshRenderer:
    """Draws the mesh record mesh where the entity's WorldFromLocal places
    it, with a material record per slot. An unplaced entity, or one whose
    mesh is no record, draws nothing; a slot without a material record draws
    the default lit material."""

    mesh: Entity


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="MeshRenderer"),
)
def mesh_renderer_get_materials(
    world: World, entity: Entity
) -> dict[u32, Entity]:
    """By slot."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="MeshRenderer"),
)
def mesh_renderer_set_materials(
    world: World, entity: Entity, materials: dict[u32, Entity]
) -> None: ...


@vd.enum(c_type="VernonEngineMeshShape")
class MeshShape(IntEnum):
    """A generator of procedural mesh geometry."""

    plane = 0
    box = 1
    sphere = 2
    cylinder = 3
    cone = 4
    capsule = 5
    torus = 6
    arrow = 7
    double_arrow = 8


@vd.struct(
    shared=True,
    c_type="VernonEngineProceduralMesh",
    meta=vd.meta(component="vernon:ProceduralMesh"),
)
class ProceduralMesh:
    """What a mesh record's geometry is generated from; loading a scene
    builds the geometry of each record that has one. Setting it does not
    rebuild the geometry."""

    shape: MeshShape


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="ProceduralMesh"),
)
def procedural_mesh_get_parameters(world: World, entity: Entity) -> list[f32]:
    """The generator's sizes in order, each finite and positive: a plane's
    width and depth, a box's size, a sphere's radius, a cylinder's or
    capsule's length and radius, a cone's radius and height, a torus's inner
    and outer radius, and an arrow's shaft length, shaft radius, head length
    and head radius."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="ProceduralMesh"),
)
def procedural_mesh_set_parameters(
    world: World, entity: Entity, parameters: list[f32]
) -> None: ...


@vd.struct(
    shared=True,
    c_type="VernonEngineMeshInstances",
    meta=vd.meta(component="vernon:MeshInstances"),
)
class MeshInstances:
    """Draws the entity's renderer once per transform, each relative to the
    entity's WorldFromLocal, instead of once at it; no transforms draw
    nothing. Every instance shares the renderer's materials."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="MeshInstances"),
)
def mesh_instances_get_transforms(
    world: World, entity: Entity
) -> list[Transform]: ...


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="MeshInstances"),
)
def mesh_instances_set_transforms(
    world: World, entity: Entity, transforms: list[Transform]
) -> None: ...


@vd.struct(
    shared=True,
    c_type="VernonEngineTimeControl",
    meta=vd.meta(component="vernon:TimeControl"),
)
class TimeControl:
    """How the game clock of the schedule pointed at the entity follows the
    real clock: by scale times the real step, or not at all while paused.
    The schedule reads it at the start of each run."""

    scale: f64
    """Not negative."""
    paused: bool


@vd.struct(
    shared=True,
    c_type="VernonEnginePrefabInstance",
    meta=vd.meta(component="vernon:PrefabInstance"),
)
class PrefabInstance:
    """Places a prefab: what spawning it made under the entity are its
    parts, which a scene file does not save but spawns again on loading,
    keeping its edits to them. import_model makes one; setting it spawns
    nothing. Exactly one of asset and path is set."""

    fixed_base: bool
    """Whether an imported URDF's base is fixed rather than free."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_get_asset(world: World, entity: Entity) -> str:
    """A cooked prefab's asset id."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_set_asset(
    world: World, entity: Entity, asset: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_get_path(world: World, entity: Entity) -> str:
    """A model or URDF file the prefab is imported from."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_set_path(
    world: World, entity: Entity, path: str
) -> None: ...


@vd.struct(
    shared=True,
    c_type="VernonEnginePlanetTerrain",
    meta=vd.meta(component="vernon:PlanetTerrain"),
)
class PlanetTerrain:
    """Places a planet's terrain around an anchor in the entity's space,
    the anchor's east-north-up frame in meters. A Terrain draws it; a scene
    file saves only this, not the tiles."""

    radius: f64
    """The sphere's radius in meters."""
    lod_count: u32
    """How many levels of detail the tiles have."""
    resolution_power: u32
    """A tile has 2 to this power cells along each side."""
    latitude: f64
    """The anchor's latitude in degrees."""
    longitude: f64
    """The anchor's longitude in degrees."""
    altitude: f64
    """The anchor's altitude in meters."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_get_storage(world: World, entity: Entity) -> str:
    """The folder the planet keeps its generated tiles in, holding only
    recently used ones in memory."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_set_storage(
    world: World, entity: Entity, storage: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_get_props(world: World, entity: Entity) -> str:
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_set_props(
    world: World, entity: Entity, props: str
) -> None: ...


@vd.struct(
    shared=True,
    c_type="VernonEngineLandscape",
    meta=vd.meta(component="vernon:Landscape"),
)
class Landscape:
    """Places a flat square terrain on the xy plane of the entity's space,
    centered on its origin with +z up, in meters: the ground most games
    stand on. A Terrain draws it; a scene file saves only this, not the
    tiles."""

    length: f64
    """The square's side in meters."""
    lod_count: u32
    """How many levels of detail the tiles have."""
    resolution_power: u32
    """A tile has 2 to this power cells along each side."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_get_storage(world: World, entity: Entity) -> str:
    """The folder the landscape keeps its baked tiles in, holding only
    recently used ones in memory."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_set_storage(
    world: World, entity: Entity, storage: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_get_props(world: World, entity: Entity) -> str:
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_set_props(world: World, entity: Entity, props: str) -> None: ...


@vd.extern(effects="read", abi="status")
def component_get(world: World, entity: Entity, type: type[T]) -> T:
    """The entity's component of Struct type T: its fixed fields."""


@vd.extern(effects="write", abi="status")
def component_set(world: World, entity: Entity, value: T) -> None:
    """Sets the entity's component of value's Struct type, adding it with
    defaults for its variable fields."""


@vd.extern(effects="read", abi="status")
def component_has(world: World, entity: Entity, type: type[T]) -> bool:
    """Whether the entity has a component of Struct type T."""


@vd.extern(effects="write", abi="status")
def component_remove(world: World, entity: Entity, type: type[T]) -> None:
    """Removes the entity's component of Struct type T if it has one."""


@vd.extern(effects="io", abi="status")
def world_create() -> World:
    """An empty world."""


@vd.extern(effects="io", abi="status", meta=vd.meta(destroys="world"))
def world_destroy(world: World) -> None:
    """Destroys the world and first every viewport and terrain of it."""


@vd.extern(effects="write", abi="status")
def entity_create(world: World) -> Entity:
    """A new entity without components."""


@vd.extern(effects="write", abi="status")
def entity_destroy(world: World, entity: Entity) -> None:
    """Destroys the entity, the entities it owns, recursively, and detaches
    the entities placed in its space."""


@vd.extern(effects="read", abi="status")
def entity_alive(world: World, entity: Entity) -> bool:
    """Whether the entity is alive in the world."""


@vd.extern(effects="read", abi="status")
def entity_id(world: World, entity: Entity) -> u64:
    """The id the entity keeps across saves and loads; never 0."""


@vd.extern(effects="read", abi="status")
def entity_find(world: World, id: u64) -> Entity:
    """The living entity keeping id; none without one."""


@vd.extern(effects="write", abi="status")
def spawn_part(
    world: World, name: str, parent: Entity, parent_from_local: Transform
) -> Entity:
    """An entity named name placed in parent's space and owned by it; in
    world space and unowned for none."""


@vd.extern(effects="write", abi="status")
def import_model(world: World, path: str, parent: Entity) -> Entity:
    """A prefab instance of the model file, named as the file, in parent's
    space and owned by it: its nodes are entities owned by what they are
    attached to, with their meshes and materials, and the roots sit in the
    instance's space. A URDF file is a simulated robot with a free base.
    Animations are not played."""


@vd.extern(effects="read", abi="status")
def prefab_part(world: World, instance: Entity, path: str) -> Entity:
    """The part of the prefab instance at path, the names down its ownership
    from the instance joined by '/', such as "tree_round/leaves/leaves" for
    the renderer of a kit tree's leaves node; a record by its first use,
    such as "tree_round/leaves/leaves:material0". None if no part has it."""


@vd.extern(effects="write", abi="status")
def material_override(world: World, material: Entity, parameters: str) -> None:
    """Draws the material record with an instance deriving from its own,
    parameters, a JSON object, merged over its parameters: a lit material's
    {"params": {"base_color": [r, g, b, a]}} recolors it (linear, times its
    color map and vertex colors). Every renderer drawing the record changes;
    each prefab instance has records of its own. Scene files do not save
    it."""


@vd.extern(effects="io", abi="status")
def scene_save(world: World, path: str) -> None:
    """Writes the world's entities, but those tagged Transient and what they
    own, with their saved components to the scene file at path."""


@vd.extern(effects="io", abi="status")
def scene_load(path: str) -> World:
    """A world of the entities the scene file at path holds, keeping their
    ids, with their saved components."""


@vd.extern(effects="pure", abi="status")
def look_at(
    eye: Vector[f64, 3], focus: Vector[f64, 3], up: Vector[f64, 3]
) -> Transform:
    """The rigid transform placing a camera at eye looking at focus, with up
    toward the image's top row."""


@vd.extern(effects="io", abi="status")
def viewport_create(world: World, extent: Extent, sky: str) -> Viewport:
    """A viewport of the world displaying extent pixels in front of the cube
    map asset sky. Needs the graphics runtime an application starts."""


@vd.extern(effects="io", abi="status", meta=vd.meta(destroys="viewport"))
def viewport_destroy(viewport: Viewport) -> None:
    """Destroys the viewport."""


@vd.extern(effects="io", abi="status")
def viewport_resize(viewport: Viewport, extent: Extent) -> None:
    """Resizes the display."""


@vd.extern(effects="io", abi="status")
def viewport_set_look(viewport: Viewport, look: ViewportLook) -> None:
    """Grades and fogs the frames rendered from now on; a viewport starts
    with no fog, bloom or grading."""


@vd.extern(effects="read", abi="status")
def viewport_extent(viewport: Viewport) -> Extent:
    """The display's size."""


@vd.extern(effects="io", abi="status")
def viewport_render(viewport: Viewport, camera: Entity) -> None:
    """Renders a frame of camera, a placed entity with a CameraLens."""


@vd.extern(effects="io", abi="status")
def viewport_pick(viewport: Viewport, column: u32, row: u32) -> Entity:
    """The entity drawn at the pixel in the last rendered frame; none
    outside the display or where nothing was drawn."""


@vd.extern(effects="io", abi="status")
def viewport_capture(viewport: Viewport, path: str) -> None:
    """Writes the last rendered frame's display to the image file at path,
    its format by the path's extension. Waits for that frame."""


@vd.extern(effects="write", abi="status")
def terrain_create(world: World, entity: Entity) -> Terrain:
    """A terrain drawing the entity's PlanetTerrain or Landscape, with the
    "materials/terrain" asset; draws no tile before an update. Needs the
    asset service an application starts."""


@vd.extern(effects="io", abi="status", meta=vd.meta(destroys="terrain"))
def terrain_destroy(terrain: Terrain) -> None:
    """Destroys the terrain."""


@vd.extern(effects="write", abi="status")
def terrain_update(terrain: Terrain, camera: Entity, extent: Extent) -> None:
    """Draws the tiles selected for camera, a CameraLens placed rigidly in
    the terrain entity's space, drawing extent pixels. It reads the
    component again: a planet's new anchor moves the terrain, and any other
    change builds it anew."""


@vd.extern(effects="read", abi="status")
def terrain_ground_height(terrain: Terrain, east: f64, north: f64) -> f64:
    """The height in the entity's space of the terrain below its point
    (east, north); for a planet, an error before the first update."""


@vd.extern(effects="read", abi="status")
def terrain_surface_height(
    terrain: Terrain, east: f64, north: f64, below: f64
) -> f64:
    """The height in the entity's space of the highest walkable surface
    below its point (east, north) no higher than below: a bridge deck
    standing there, or else the terrain; for a planet, an error before the
    first update."""


@vd.extern(effects="io", abi="status")
def animator_create(world: World, instance: Entity) -> Animator:
    """The animator of instance, a prefab instance import_model made or a
    scene file loaded, its model's clips bound to its skeletons by joint
    name. Needs the asset service an application starts."""


@vd.extern(effects="io", abi="status", meta=vd.meta(destroys="animator"))
def animator_destroy(animator: Animator) -> None:
    """Destroys the animator."""


@vd.extern(effects="read", abi="status")
def animator_clip_duration(animator: Animator, name: str) -> f64:
    """The seconds the first clip named name lasts."""


@vd.extern(effects="write", abi="status")
def animator_play(animator: Animator, name: str, loop: bool) -> None:
    """Plays the first clip named name from its start, looping it or
    holding its last pose."""


@vd.extern(effects="write", abi="status")
def animator_update(animator: Animator, seconds: f64) -> None:
    """Advances the playing clip by seconds and poses the skeletons."""
