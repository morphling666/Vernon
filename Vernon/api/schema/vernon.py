"""The Engine C API: worlds, entities, their core components, viewports."""

from engine.api_gen.declarations import (
    List,
    Map,
    Mat3d,
    Path,
    Str,
    Vec3d,
    Vec3f,
    api,
    component,
    enum,
    f32,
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

Terrain = handle(
    "Terrain",
    owned=True,
    depends_on=World,
    cpp="vernon::Terrain",
    header="terrain/terrain.h",
)
"""Draws an entity's PlanetTerrain or Landscape with the tiles a camera
selects, as entities owned by it that scene files do not save. Destroying
it destroys the tiles."""

Animator = handle(
    "Animator",
    owned=True,
    depends_on=World,
    cpp="vernon::api::Animator",
    header="api/animator.h",
)
"""Plays the clips of a prefab instance's model on the skeletons of its
parts, on a clock of its own. Once the parts are spawned again, as loading
a scene does, it poses nothing."""


@enum
class TransformKind:
    """The kind of a Transform: the narrowest one representing it."""

    rigid = 0
    similarity = 1
    vector_scale = 2
    affine = 3


@struct(
    cpp="vernon::SpaceTransform",
    header="world/transform_hierarchy.h",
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


@struct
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
    fog_up: Vec3f
    """The world's up, along which the fog thins."""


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
    header="world/transform_hierarchy.h",
)
class ParentFromLocal:
    """Maps the entity's local space to its spatial parent's, or to world
    space without a parent. Destroying the parent leaves the entity in world
    space, where its parent last placed it."""

    parent: Entity
    transform: Transform


@component(
    cpp="vernon::WorldFromLocal",
    header="world/transform_hierarchy.h",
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
    "vernon:MeshRenderer",
    cpp="vernon::MeshRenderer",
    header="scene/render_components.h",
)
class MeshRenderer:
    """Draws the mesh record mesh where the entity's WorldFromLocal places
    it, with a material record per slot. An unplaced entity, or one whose
    mesh is no record, draws nothing; a slot without a material record draws
    the default lit material."""

    mesh: Entity
    materials: Map[u32, Entity]
    """By slot."""


@enum(cpp="vernon::MeshShape", header="model/procedural_mesh.h")
class MeshShape:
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


@component(
    "vernon:ProceduralMesh",
    cpp="vernon::ProceduralMesh",
    header="model/procedural_mesh.h",
)
class ProceduralMesh:
    """What a mesh record's geometry is generated from; loading a scene
    builds the geometry of each record that has one. Setting it does not
    rebuild the geometry."""

    shape: MeshShape
    parameters: List[f32]
    """The generator's sizes in order, each finite and positive: a plane's
    width and depth, a box's size, a sphere's radius, a cylinder's or
    capsule's length and radius, a cone's radius and height, a torus's inner
    and outer radius, and an arrow's shaft length, shaft radius, head length
    and head radius."""


@component(
    "vernon:MeshInstances",
    cpp="vernon::MeshInstances",
    header="scene/render_components.h",
)
class MeshInstances:
    """Draws the entity's renderer once per transform, each relative to the
    entity's WorldFromLocal, instead of once at it; no transforms draw
    nothing. Every instance shares the renderer's materials."""

    transforms: List[Transform]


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


@component(
    "vernon:PrefabInstance",
    cpp="vernon::PrefabInstance",
    header="model/prefab_instance.h",
)
class PrefabInstance:
    """Places a prefab: what spawning it made under the entity are its
    parts, which a scene file does not save but spawns again on loading,
    keeping its edits to them. import_model makes one; setting it spawns
    nothing. Exactly one of asset and path is set."""

    asset: Str
    """A cooked prefab's asset id."""
    path: Path
    """A model or URDF file the prefab is imported from."""
    fixed_base: bool
    """Whether an imported URDF's base is fixed rather than free."""


@component(
    "vernon:PlanetTerrain",
    cpp="vernon::PlanetTerrain",
    header="terrain/planet_terrain.h",
)
class PlanetTerrain:
    """Places a planet's terrain around an anchor in the entity's space,
    the anchor's east-north-up frame in meters. A Terrain draws it; a scene
    file saves only this, not the tiles."""

    storage: Path
    """The folder the planet keeps its generated tiles in, holding only
    recently used ones in memory."""
    props: Path
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""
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


@component(
    "vernon:Landscape",
    cpp="vernon::LandscapeTerrain",
    header="terrain/landscape_terrain.h",
)
class Landscape:
    """Places a flat square terrain on the xy plane of the entity's space,
    centered on its origin with +z up, in meters: the ground most games
    stand on. A Terrain draws it; a scene file saves only this, not the
    tiles."""

    storage: Path
    """The folder the landscape keeps its baked tiles in, holding only
    recently used ones in memory."""
    props: Path
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""
    length: f64
    """The square's side in meters."""
    lod_count: u32
    """How many levels of detail the tiles have."""
    resolution_power: u32
    """A tile has 2 to this power cells along each side."""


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
    """A prefab instance of the model file, named as the file, in parent's
    space and owned by it: its nodes are entities owned by what they are
    attached to, with their meshes and materials, and the roots sit in the
    instance's space. A URDF file is a simulated robot with a free base.
    Animations are not played."""


@function(effects="read")
def prefab_part(world: World, instance: Entity, path: Str) -> Entity:
    """The part of the prefab instance at path, the names down its ownership
    from the instance joined by '/', such as "tree_round/leaves/leaves" for
    the renderer of a kit tree's leaves node; a record by its first use,
    such as "tree_round/leaves/leaves:material0". None if no part has it."""


@function(effects="write")
def material_override(world: World, material: Entity, parameters: Str) -> None:
    """Draws the material record with an instance deriving from its own,
    parameters, a JSON object, merged over its parameters: a lit material's
    {"params": {"base_color": [r, g, b, a]}} recolors it (linear, times its
    color map and vertex colors). Every renderer drawing the record changes;
    each prefab instance has records of its own. Scene files do not save
    it."""


@function(effects="io")
def scene_save(world: World, path: Str) -> None:
    """Writes the world's entities, but those tagged Transient and what they
    own, with their saved components to the scene file at path."""


@function(effects="io")
def scene_load(path: Str) -> World:
    """A world of the entities the scene file at path holds, keeping their
    ids, with their saved components."""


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


@function(effects="io")
def viewport_set_look(viewport: Viewport, look: ViewportLook) -> None:
    """Grades and fogs the frames rendered from now on; a viewport starts
    with no fog, bloom or grading."""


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


@function(effects="io")
def viewport_capture(viewport: Viewport, path: Str) -> None:
    """Writes the last rendered frame's display to the image file at path,
    its format by the path's extension. Waits for that frame."""


@function(effects="write")
def terrain_create(world: World, entity: Entity) -> Terrain:
    """A terrain drawing the entity's PlanetTerrain or Landscape, with the
    "materials/terrain" asset; draws no tile before an update. Needs the
    asset service an application starts."""


@function(effects="write")
def terrain_update(terrain: Terrain, camera: Entity, extent: Extent) -> None:
    """Draws the tiles selected for camera, a CameraLens placed rigidly in
    the terrain entity's space, drawing extent pixels. It reads the
    component again: a planet's new anchor moves the terrain, and any other
    change builds it anew."""


@function(effects="read")
def terrain_ground_height(terrain: Terrain, east: f64, north: f64) -> f64:
    """The height in the entity's space of the terrain below its point
    (east, north); for a planet, an error before the first update."""


@function(effects="read")
def terrain_surface_height(
    terrain: Terrain, east: f64, north: f64, below: f64
) -> f64:
    """The height in the entity's space of the highest walkable surface
    below its point (east, north) no higher than below: a bridge deck
    standing there, or else the terrain; for a planet, an error before the
    first update."""


@function(effects="io")
def animator_create(world: World, instance: Entity) -> Animator:
    """The animator of instance, a prefab instance import_model made or a
    scene file loaded, its model's clips bound to its skeletons by joint
    name. Needs the asset service an application starts."""


@function(effects="read")
def animator_clip_duration(animator: Animator, name: Str) -> f64:
    """The seconds the first clip named name lasts."""


@function(effects="write")
def animator_play(animator: Animator, name: Str, loop: bool) -> None:
    """Plays the first clip named name from its start, looping it or
    holding its last pose."""


@function(effects="write")
def animator_update(animator: Animator, seconds: f64) -> None:
    """Advances the playing clip by seconds and poses the skeletons."""
