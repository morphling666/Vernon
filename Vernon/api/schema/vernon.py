"""The Engine C API: worlds, entities, their core components, viewports."""

from __future__ import annotations

from enum import IntEnum
from typing import TypeVar

import vernon_dsl as vd
from vernon_dsl import Matrix, Vector, f32, f64, i32, u32, u64

T = TypeVar("T")
# A Host class instance a call moves into the engine, as a system.
S = TypeVar("S", bound=vd.HostClass)

# Every non-pure function asks vernon::api::impl::allow whether the running
# system may make the call (api/impl/effects_impl.cpp). A component
# accessor names its component's Struct with `accesses`; the registry checks
# it against the system's declared reads and writes.
vd.library(
    "vernon_engine",
    version=0,
    binding="engine.api",
    meta=vd.meta(cpp_namespace="vernon::api::impl", effect_check="allow"),
)


@vd.handle(
    c_type="VernonEngineWorld",
    meta=vd.meta(cpp="vernon::world::World", header="world/world.h"),
)
class World:
    """Entities and their components, deriving world transforms and what
    renderers draw."""

    @staticmethod
    @vd.extern(effects="io", abi="status")
    def create() -> World:
        """An empty world."""

    @vd.extern(effects="io", abi="status", meta=vd.meta(destroys="world"))
    def destroy(self) -> None:
        """Destroys the world and first every viewport and terrain of it."""

    @vd.extern(effects="read", abi="status")
    def access(self) -> Access:
        """The access to every component and event of the world, for code
        outside a schedule's run and for a structural system. Refused in the
        run of any other system, which reaches its world through the Access
        its run receives."""


@vd.handle(c_type="VernonEngineAccess")
class Access:
    """What a system reaches of its world: the components and events its
    declaration reads and writes, which every call is checked against. A
    system's `run(self, access, clock)` receives its own, valid only during
    that run; World.access gives the whole world's. Entities are created and
    destroyed through the World, which only structural systems hold."""

    @vd.extern(effects="read", abi="status")
    def get(self, entity: Entity, type: type[T]) -> T:
        """The entity's component of Struct type T: its fixed fields."""

    @vd.extern(effects="write", abi="status")
    def set(self, entity: Entity, value: T) -> None:
        """Sets the entity's component of value's Struct type, adding it with
        defaults for its variable fields."""

    @vd.extern(effects="read", abi="status")
    def has(self, entity: Entity, type: type[T]) -> bool:
        """Whether the entity has a component of Struct type T."""

    @vd.extern(effects="read", abi="status")
    def entities(self, type: type[T]) -> list[Entity]:
        """The living entities with a component of Struct type T, in the
        order of their indices, which loading a scene keeps."""

    @vd.extern(effects="write", abi="status")
    def remove(self, entity: Entity, type: type[T]) -> None:
        """Removes the entity's component of Struct type T if it has one."""

    @vd.extern(effects="read", abi="status")
    def alive(self, entity: Entity) -> bool:
        """Whether the entity is alive in the world."""

    @vd.extern(effects="read", abi="status")
    def id(self, entity: Entity) -> u64:
        """The id the entity keeps across saves and loads; never 0."""

    @vd.extern(effects="read", abi="status")
    def find(self, id: u64) -> Entity:
        """The living entity keeping id; none without one."""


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

    @staticmethod
    @vd.extern(effects="io", abi="status")
    def create(world: World, extent: Extent, sky: str) -> Viewport:
        """A viewport of the world displaying extent pixels in front of the
        cube map asset sky. Needs the graphics runtime an application
        starts."""

    @vd.extern(effects="io", abi="status", meta=vd.meta(destroys="viewport"))
    def destroy(self) -> None:
        """Destroys the viewport."""

    @vd.extern(effects="io", abi="status")
    def resize(self, extent: Extent) -> None:
        """Resizes the display."""

    @vd.extern(effects="io", abi="status")
    def set_look(self, look: ViewportLook) -> None:
        """Grades and fogs the frames rendered from now on; a viewport starts
        with no fog, bloom or grading."""

    @vd.extern(effects="read", abi="status")
    def extent(self) -> Extent:
        """The display's size."""

    @vd.extern(effects="io", abi="status")
    def render(self, camera: Entity) -> None:
        """Renders a frame of camera, a placed entity with a CameraLens."""

    @vd.extern(effects="io", abi="status")
    def pick(self, column: u32, row: u32) -> Entity:
        """The entity drawn at the pixel in the last rendered frame; none
        outside the display or where nothing was drawn."""

    @vd.extern(effects="io", abi="status")
    def capture(self, path: str) -> None:
        """Writes the last rendered frame's display to the image file at
        path, its format by the path's extension. Waits for that frame."""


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

    @staticmethod
    @vd.extern(effects="write", abi="status")
    def create(world: World, entity: Entity) -> Terrain:
        """A terrain drawing the entity's PlanetTerrain or Landscape, with the
        "materials/terrain" asset; draws no tile before an update. Needs the
        asset service an application starts."""

    @vd.extern(effects="io", abi="status", meta=vd.meta(destroys="terrain"))
    def destroy(self) -> None:
        """Destroys the terrain."""

    @vd.extern(effects="write", abi="status")
    def update(self, camera: Entity, extent: Extent) -> None:
        """Draws the tiles selected for camera, a CameraLens placed rigidly in
        the terrain entity's space, drawing extent pixels. It reads the
        component again: a planet's new anchor moves the terrain, and any
        other change builds it anew."""

    @vd.extern(effects="read", abi="status")
    def ground_height(self, east: f64, north: f64) -> f64:
        """The height in the entity's space of the terrain below its point
        (east, north); for a planet, an error before the first update."""

    @vd.extern(effects="read", abi="status")
    def surface_height(self, east: f64, north: f64, below: f64) -> f64:
        """The height in the entity's space of the highest walkable surface
        below its point (east, north) no higher than below: a bridge deck
        standing there, or else the terrain; for a planet, an error before
        the first update."""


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

    @staticmethod
    @vd.extern(effects="io", abi="status")
    def create(world: World, instance: Entity) -> Animator:
        """The animator of instance, a prefab instance import_model made or a
        scene file loaded, its model's clips bound to its skeletons by joint
        name. Needs the asset service an application starts."""

    @vd.extern(effects="io", abi="status", meta=vd.meta(destroys="animator"))
    def destroy(self) -> None:
        """Destroys the animator."""

    @vd.extern(effects="read", abi="status")
    def clip_duration(self, name: str) -> f64:
        """The seconds the first clip named name lasts."""

    @vd.extern(effects="write", abi="status")
    def play(self, name: str, loop: bool) -> None:
        """Plays the first clip named name from its start, looping it or
        holding its last pose."""

    @vd.extern(effects="write", abi="status")
    def update(self, seconds: f64) -> None:
        """Advances the playing clip by seconds and poses the skeletons."""


@vd.handle(
    c_type="VernonEngineApplication",
    meta=vd.meta(cpp="vernon::Application", header="app/ui/application.h"),
)
class Application:
    """An application: the process's graphics device and asset service,
    its schedule of systems, its clock and its window. Destroying it
    removes its systems, then, with a graphics device, destroys every
    viewport and terrain, which draw with it, then the window, the assets
    and the device. Worlds outlive it."""

    @staticmethod
    @vd.extern(effects="io", abi="status")
    def create() -> Application:
        """An application without systems or a window, on the wall clock.
        It starts the graphics device `--device` names (the build's default
        without one; none for cpu or cuda, whose devices the process creates
        on first use), with `--validation` and `--labels`, and the asset
        service. Fails while another application lives."""

    @vd.extern(effects="io", abi="status", meta=vd.meta(destroys="application"))
    def destroy(self) -> None:
        """Fails, leaving the application alive, while physics worlds hold
        its devices."""

    @vd.extern(effects="io", abi="status")
    def update(self) -> None:
        """Runs one frame: the window's events, then the systems; fails when
        a system fails, naming it."""

    @vd.extern(effects="io", abi="status")
    def run(self) -> None:
        """Updates until the window closes; fails without a window, or when a
        system fails."""

    @vd.extern(effects="read", abi="status")
    def should_close(self) -> bool:
        """Whether the window was closed; false without one."""

    @vd.extern(effects="write", abi="status")
    def set_frame_step(self, step: f64) -> None:
        """Advances every update by step seconds instead of the wall-clock
        time since the previous one, as a replay or a test does; 0 restores
        the wall clock. The first update advances nothing either way."""

    @vd.extern(effects="io", abi="status")
    def open_window(
        self, title: str, width: u32, height: u32, vsync: bool
    ) -> None:
        """Opens the application's window, which presents on its graphics
        device; fails without one. An application has at most one window.
        Its views draw into it, and the application runs until it
        closes."""

    @vd.extern(effects="io", abi="status")
    def add_system(self, world: World, system: S) -> None:
        """Moves system, an instance of a Host class with `vernon_system`
        meta, into the application's schedule on world (world/design.md, "A
        Host system"). Its phase, sets and orders come from its meta, and
        what it reads and writes from the calls its run reaches. Its run
        takes the World when it is structural and its Access otherwise.
        Fails when the declaration does not allow a call run reaches, or the
        schedule refuses it; the instance is released then."""


@vd.handle(c_type="VernonEngineUi")
class Ui:
    """The builder a Host view's `run(self, access, clock, ui)` draws its
    window elements with, valid only during that run. A container, as
    `with ui.window(title, options) as shown:`, closes when its block
    exits, whether its contents show or not."""

    @vd.extern(effects="io", abi="status")
    def end(self) -> None:
        """Closes the innermost container still open."""

    @vd.extern(effects="io", abi="status", closed_by=end)
    def window(self, title: str, options: WindowOptions) -> bool:
        """Opens the window keyed by title; whether its contents show."""

    @vd.extern(effects="io", abi="status")
    def text(self, text: str) -> None:
        """A line of text."""

    @vd.extern(effects="io", abi="status")
    def viewport(self, key: str, viewport: Viewport, overlay: str) -> None:
        """The viewport's display, filling the rest of its window, with
        overlay drawn over its top-right corner. Its input goes to the view's
        world as the viewport input keyed by key, which the input functions
        read."""

    @vd.extern(effects="read", abi="status")
    def fps(self) -> f64:
        """The application's frames per second."""


@vd.enum(c_type="VernonEngineKey")
class Key(IntEnum):
    """A keyboard key, as viewport input reports it."""

    tab = 512
    left_arrow = 513
    right_arrow = 514
    up_arrow = 515
    down_arrow = 516
    page_up = 517
    page_down = 518
    home = 519
    end = 520
    insert = 521
    delete = 522
    backspace = 523
    space = 524
    enter = 525
    escape = 526
    left_ctrl = 527
    left_shift = 528
    left_alt = 529
    left_super = 530
    right_ctrl = 531
    right_shift = 532
    right_alt = 533
    right_super = 534
    menu = 535
    digit_0 = 536
    digit_1 = 537
    digit_2 = 538
    digit_3 = 539
    digit_4 = 540
    digit_5 = 541
    digit_6 = 542
    digit_7 = 543
    digit_8 = 544
    digit_9 = 545
    a = 546
    b = 547
    c = 548
    d = 549
    e = 550
    f = 551
    g = 552
    h = 553
    i = 554
    j = 555
    k = 556
    l = 557
    m = 558
    n = 559
    o = 560
    p = 561
    q = 562
    r = 563
    s = 564
    t = 565
    u = 566
    v = 567
    w = 568
    x = 569
    y = 570
    z = 571
    f1 = 572
    f2 = 573
    f3 = 574
    f4 = 575
    f5 = 576
    f6 = 577
    f7 = 578
    f8 = 579
    f9 = 580
    f10 = 581
    f11 = 582
    f12 = 583
    f13 = 584
    f14 = 585
    f15 = 586
    f16 = 587
    f17 = 588
    f18 = 589
    f19 = 590
    f20 = 591
    f21 = 592
    f22 = 593
    f23 = 594
    f24 = 595
    apostrophe = 596
    comma = 597
    minus = 598
    period = 599
    slash = 600
    semicolon = 601
    equal = 602
    left_bracket = 603
    backslash = 604
    right_bracket = 605
    grave_accent = 606
    caps_lock = 607
    scroll_lock = 608
    num_lock = 609
    print_screen = 610
    pause = 611
    keypad_0 = 612
    keypad_1 = 613
    keypad_2 = 614
    keypad_3 = 615
    keypad_4 = 616
    keypad_5 = 617
    keypad_6 = 618
    keypad_7 = 619
    keypad_8 = 620
    keypad_9 = 621
    keypad_decimal = 622
    keypad_divide = 623
    keypad_multiply = 624
    keypad_subtract = 625
    keypad_add = 626
    keypad_enter = 627
    keypad_equal = 628
    app_back = 629
    app_forward = 630


@vd.enum(c_type="VernonEngineMouseButton")
class MouseButton(IntEnum):
    left = 0
    right = 1
    middle = 2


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


@vd.struct(shared=True, c_type="VernonEngineClock")
class Clock:
    """A schedule's time as a Host system's `run(self, access, clock)` sees
    it, in seconds: time is the game time the current step brings the world
    to and step its length; real_time and real_step are on the real clock,
    which pausing and the time scale leave alone."""

    time: f64
    step: f64
    real_time: f64
    real_step: f64


@vd.struct(shared=True, c_type="VernonEngineWindowOptions")
class WindowOptions:
    """How Ui.window shows a window."""

    title_bar: bool
    tab_bar: bool
    """Of a docked window: the tab bar of its dock node."""
    scrollbar: bool
    menu_bar: bool
    dock: bool
    """Docks the window into the application's dock space the first time it
    shows, unless a saved layout places it."""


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
def name_get_value(access: Access, entity: Entity) -> str: ...


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Name"),
)
def name_set_value(access: Access, entity: Entity, value: str) -> None: ...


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
    access: Access, entity: Entity
) -> dict[u32, Entity]:
    """By slot."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="MeshRenderer"),
)
def mesh_renderer_set_materials(
    access: Access, entity: Entity, materials: dict[u32, Entity]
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
def procedural_mesh_get_parameters(access: Access, entity: Entity) -> list[f32]:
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
    access: Access, entity: Entity, parameters: list[f32]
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
    access: Access, entity: Entity
) -> list[Transform]: ...


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="MeshInstances"),
)
def mesh_instances_set_transforms(
    access: Access, entity: Entity, transforms: list[Transform]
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
    keeping its edits to them. import_model or spawn_prefab makes one;
    setting it spawns nothing. Exactly one of asset and path is set."""

    fixed_base: bool
    """Deprecated: robots now cook offline into .cooked.vprefab assets."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_get_asset(access: Access, entity: Entity) -> str:
    """A cooked prefab's asset id."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_set_asset(
    access: Access, entity: Entity, asset: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_get_path(access: Access, entity: Entity) -> str:
    """A native model file (.gltf, .glb, .obj) the prefab is imported from."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PrefabInstance"),
)
def prefab_instance_set_path(
    access: Access, entity: Entity, path: str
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
def planet_terrain_get_storage(access: Access, entity: Entity) -> str:
    """The folder the planet keeps its generated tiles in, holding only
    recently used ones in memory."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_set_storage(
    access: Access, entity: Entity, storage: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_get_props(access: Access, entity: Entity) -> str:
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="PlanetTerrain"),
)
def planet_terrain_set_props(
    access: Access, entity: Entity, props: str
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


@vd.struct(
    shared=True,
    c_type="VernonEnginePhysicsSettings",
    meta=vd.meta(component="vernon:PhysicsSettings"),
)
class PhysicsSettings:
    """How the physics steps every world; one entity has it, and the
    defaults hold without one."""

    gravity: Vector[f64, 3]
    """In m/s^2, along world axes."""
    still_speed: f64
    """A free body is still while its speed stays under this, in m/s."""
    still_spin: f64
    """and its spin under this, in rad/s."""
    rest_time: f64
    """A group of touching bodies, each still this long in seconds, sleeps;
    0 never sleeps."""
    deformable_step: f64
    """The deformables step once per this many seconds, and at least once
    per physics step."""
    continuum_step: f64
    """The continua step once per this many seconds, and at least once per
    physics step."""
    continuum_spacing: f64
    """The continua's grid spacing, in m."""
    continuum_per_axis: u32
    """A continuum spawns this many points per grid spacing along each
    axis."""


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_get_storage(access: Access, entity: Entity) -> str:
    """The folder the landscape keeps its baked tiles in, holding only
    recently used ones in memory."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_set_storage(
    access: Access, entity: Entity, storage: str
) -> None: ...


@vd.extern(
    effects="read",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_get_props(access: Access, entity: Entity) -> str:
    """The prop catalog naming the meshes its tiles' labels draw; none
    draws only the ground, buildings and roads."""


@vd.extern(
    effects="write",
    abi="status",
    meta=vd.meta(accesses="Landscape"),
)
def landscape_set_props(access: Access, entity: Entity, props: str) -> None: ...


@vd.extern(effects="write", abi="status")
def entity_create(world: World) -> Entity:
    """A new entity without components."""


@vd.extern(effects="write", abi="status")
def entity_destroy(world: World, entity: Entity) -> None:
    """Destroys the entity, the entities it owns, recursively, and detaches
    the entities placed in its space."""


@vd.extern(effects="write", abi="status")
def spawn_part(
    world: World, name: str, parent: Entity, parent_from_local: Transform
) -> Entity:
    """An entity named name placed in parent's space and owned by it; in
    world space and unowned for none."""


@vd.extern(effects="write", abi="status")
def import_model(world: World, path: str, parent: Entity) -> Entity:
    """A prefab instance of the native model file (.gltf, .glb, .obj), named
    as the file, in parent's space and owned by it: its nodes are entities
    owned by what they are attached to, with their meshes and materials, and
    the roots sit in the instance's space. Animations are not played."""


@vd.extern(effects="write", abi="status")
def spawn_prefab(world: World, asset: str, parent: Entity) -> Entity:
    """A prefab instance of the .cooked.vprefab asset id, named by the id's
    last segment, in parent's space and owned by it: its nodes and physics
    are spawned under the instance. Animations are not played."""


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


# The input functions read the viewport input a Host system's world
# received since its previous run, published by ui.viewport elements keyed
# by viewport, through the system's access, or a structural system's world's
# access. A system calling one reads the ViewportInput events; it sees none
# outside its run.


@vd.extern(effects="read", abi="status", meta=vd.meta(events="ViewportInput"))
def input_key_held(access: Access, viewport: str, key: Key) -> bool:
    """Whether key is down in the latest input; nothing is held once the
    viewport's window loses focus."""


@vd.extern(effects="read", abi="status", meta=vd.meta(events="ViewportInput"))
def input_key_pressed(access: Access, viewport: str, key: Key) -> bool:
    """Whether key went down in any of the inputs."""


@vd.extern(effects="read", abi="status", meta=vd.meta(events="ViewportInput"))
def input_drag(
    access: Access, viewport: str, button: MouseButton
) -> Vector[f64, 2]:
    """How far the pointer moved right and down, in screen points, while
    button was held over the viewport; the press itself moves nothing."""


@vd.extern(effects="read", abi="status", meta=vd.meta(events="ViewportInput"))
def input_wheel(access: Access, viewport: str) -> Vector[f64, 2]:
    """How far the wheel turned over the viewport, right and up."""


@vd.extern(effects="read", abi="status", meta=vd.meta(events="ViewportInput"))
def input_extent(access: Access, viewport: str) -> Extent:
    """The viewport element's size in pixels in the latest input; zero
    without any."""


# The program's command line: `--name value` or `--name=value` sets the
# option name, and `--name` alone sets it to "true". The launcher passes its
# arguments and Python mode `sys.argv`; a later setting wins.


@vd.extern(effects="read", abi="status")
def option_str(name: str, fallback: str) -> str:
    """The option's value; fallback when it is not set."""


@vd.extern(effects="read", abi="status")
def option_f64(name: str, fallback: f64) -> f64:
    """The option as a number; fallback when it is not set. Fails when its
    value is not one."""


@vd.extern(effects="read", abi="status")
def option_i32(name: str, fallback: i32) -> i32:
    """The option as an integer; fallback when it is not set. Fails when its
    value is not one."""


@vd.extern(effects="read", abi="status")
def option_flag(name: str) -> bool:
    """Whether the option is set to anything but "false" or "0"."""
