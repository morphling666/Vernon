"""planet_walker.py as one Host app: main opens the window, makes the world
and its terrain, and runs WalkSystem and SceneView. `python
planet_walker_host.py` runs it in Python mode, and the PlanetWalker
executable `vernon_add_host_app` builds from the same source runs it
compiled, both taking the same options.

The arrow keys steer the human: up walks, Shift with up runs, left and right
turn, and Space jumps. The camera follows behind it: dragging with the right
mouse button orbits and the wheel zooms. F switches to flying the camera free:
W, A, S and D fly it, Q and E lower and raise it, Ctrl speeds it up, and
right-dragging looks around. Click the view first to focus it.
"""

from enum import IntEnum

import vernon_dsl as vd
from Vernon.api.schema.vernon import (
    Access,
    Animator,
    Application,
    CameraLens,
    Clock,
    Entity,
    Extent,
    Key,
    Landscape,
    MouseButton,
    ParentFromLocal,
    PlanetTerrain,
    Sunlight,
    Terrain,
    Transform,
    TransformKind,
    Ui,
    Viewport,
    ViewportLook,
    WindowOptions,
    World,
    entity_create,
    import_model,
    input_drag,
    input_extent,
    input_key_held,
    input_key_pressed,
    input_wheel,
    landscape_set_props,
    landscape_set_storage,
    look_at,
    name_set_value,
    option_f64,
    option_flag,
    option_i32,
    option_str,
    planet_terrain_set_props,
    planet_terrain_set_storage,
    spawn_part,
)
from vernon_dsl import Matrix, Vector, f64

EARTH_RADIUS_M = 6_371_000.0
LOD_NUM = 17
RESOLUTION_POWER = 8
FLAT_LENGTH_M = 8192.0
FLAT_LOD_NUM = 7

# The clips run in place; these are the speeds their planted feet sweep back
# at, so the feet do not slide.
WALK_SPEED = 1.1
RUN_SPEED = 5.9
# Turning in place steps with the walk clip slowed down to this rate.
TURN_STEP_RATE = 0.6
# A quarter turn a second.
TURN_RATE = 1.5707963267948966
JUMP_SPEED = 4.0
GRAVITY = 9.81
# Jump_Land stands back up this long after its impact.
LAND_RECOVERY = 0.8
# The walker steps up onto a surface at most this much higher in a frame, so
# it climbs a ramp onto a deck but not a deck from beneath it.
STEP_UP = 0.5
# Above any surface: the highest one, a deck or else the terrain.
NO_CEILING = 1.0e30

FOLLOW_DISTANCE = 5.0
FOLLOW_MIN_DISTANCE = 1.5
FOLLOW_MAX_DISTANCE = 30.0
# The point followed, above the walker's feet, and the pitch looked down at it.
FOLLOW_HEIGHT = 1.4
FOLLOW_PITCH = -0.3
# Per second: how fast the followed point catches up with the walker, and how
# fast the camera swings in behind it once it has not been orbited for
# FOLLOW_DELAY seconds.
FOLLOW_RATE = 10.0
FOLLOW_SWING_RATE = 2.0
FOLLOW_DELAY = 1.5
ZOOM_FACTOR = 1.15
CAMERA_CLEARANCE = 0.3
# A quarter turn: the camera's field of view, top to bottom.
CAMERA_FOV = 0.7853981633974483
CAMERA_NEAR = 0.1
CAMERA_FAR = 20000.0

FLY_SPEED = 10.0
FAST_FACTOR = 5.0
LOOK_RATE = 0.004
# Short of straight up or down, where the view's right is undefined.
FLY_PITCH_LIMIT = 1.5393804002589986
# The longest frame step simulated, so a stall does not teleport anything.
MAX_STEP = 0.1
# Moving the camera reselects the terrain tiles at most this often.
RESELECT_INTERVAL = 0.25


@vd.host(effects="pure")
def rigid(
    rotation: Matrix[f64, 3, 3], translation: Vector[f64, 3]
) -> Transform:
    zero = Vector([0.0, 0.0, 0.0])
    return Transform(
        TransformKind.rigid, rotation, 0.0, zero, rotation * 0.0, translation
    )


@vd.host(effects="pure")
def view_direction(yaw: f64, pitch: f64) -> Vector[f64, 3]:
    """The view direction at heading yaw, counterclockwise from north, and
    pitch up from the horizon."""
    return Vector(
        [
            -vd.cos(pitch) * vd.sin(yaw),
            vd.cos(pitch) * vd.cos(yaw),
            vd.sin(pitch),
        ]
    )


@vd.host(effects="pure")
def approach(rate: f64, step: f64) -> f64:
    """The share of the remaining way a value eased at rate per second
    covers in step seconds, whatever the frame rate."""
    return 1.0 - vd.exp(-rate * step)


@vd.enum
class Clip(IntEnum):
    """The walker's clips of the Universal Animation Library."""

    IDLE = 0
    WALK = 1
    RUN = 2
    JUMP_START = 3
    JUMP_AIR = 4
    JUMP_LAND = 5


@vd.host(effects="write")
def place_camera(
    access: Access, camera: Entity, eye: Vector[f64, 3], focus: Vector[f64, 3]
) -> None:
    """Places the camera at eye looking at focus, up toward its top."""
    up = Vector([0.0, 0.0, 1.0])
    access.set(camera, ParentFromLocal(Entity(), look_at(eye, focus, up)))
    access.set(camera, CameraLens(CAMERA_FOV, CAMERA_NEAR, CAMERA_FAR))


@vd.host
class Walker:
    """A human on the ground, the glTF file `model`, steered by the arrow
    keys: it walks or runs at the speed its clips step at, turns, and jumps
    on Space."""

    model: str
    world: World
    terrain: Terrain
    entity: Entity
    animator: Animator
    position: Vector[f64, 3]
    heading: f64
    jump_start: f64
    clip: Clip
    loop: bool
    rate: f64
    clip_time: f64
    airborne: bool
    velocity: Vector[f64, 3]
    landing: f64
    moving: bool

    def spawn(self, world: World, terrain: Terrain) -> None:
        """Stands the human on the ground at the origin, idle and facing
        north."""
        self.world = world
        self.terrain = terrain
        self.entity = entity_create(world)
        name_set_value(world.access(), self.entity, "walker")
        self.position = Vector([0.0, 0.0, self.ground(0.0, 0.0, NO_CEILING)])
        self.heading = 0.0
        # A skeleton binds only in a placed space.
        self.place()
        human = import_model(world, self.model, self.entity)
        self.animator = Animator.create(world, human)
        self.jump_start = self.animator.clip_duration("Jump_Start")
        self.animator.play("Idle_Loop", True)
        self.clip = Clip.IDLE
        self.loop = True
        self.rate = 1.0

    def ground(self, east: f64, north: f64, below: f64) -> f64:
        """The surface the walker stands on there: a bridge deck no higher
        than `below`, so it walks onto a deck from its ramp and under one
        from the bank below, or else the terrain."""
        return self.terrain.surface_height(east, north, below)

    def play(self, clip: Clip, loop: bool, rate: f64) -> None:
        if clip != self.clip or loop != self.loop:
            if clip == Clip.IDLE:
                self.animator.play("Idle_Loop", loop)
            elif clip == Clip.WALK:
                self.animator.play("Walk_Loop", loop)
            elif clip == Clip.RUN:
                self.animator.play("Jog_Fwd_Loop", loop)
            elif clip == Clip.JUMP_START:
                self.animator.play("Jump_Start", loop)
            elif clip == Clip.JUMP_AIR:
                self.animator.play("Jump_Loop", loop)
            else:
                self.animator.play("Jump_Land", loop)
            self.clip = clip
            self.loop = loop
            self.clip_time = 0.0
        self.rate = rate

    def forward(self) -> Vector[f64, 3]:
        return Vector([-vd.sin(self.heading), vd.cos(self.heading), 0.0])

    def update(
        self,
        turn: f64,
        jump: bool,
        forward: bool,
        running: bool,
        step: f64,
    ) -> None:
        """Steps the walker turning left at turn, from -1 to 1, walking or
        running forward and jumping as the keys ask; a jump in the air is
        dropped, not kept for the landing."""
        self.heading += turn * TURN_RATE * step
        if self.airborne:
            self.fly(step)
        else:
            self.walk(forward, running, turn, jump, step)
        self.clip_time += step * self.rate
        self.animator.update(step * self.rate)
        self.place()

    def walk(
        self, forward: bool, running: bool, turn: f64, jump: bool, step: f64
    ) -> None:
        speed: f64 = 0.0
        if forward and running:
            speed = RUN_SPEED
        elif forward:
            speed = WALK_SPEED
        self.moving = forward
        if jump:
            # The jump keeps the speed it leaves the ground with.
            self.airborne = True
            self.velocity = (self.forward() * speed).at[2].set(JUMP_SPEED)
            self.play(Clip.JUMP_START, False, 1.0)
            return
        self.landing = max(self.landing - step, 0.0)
        if forward:
            self.landing = 0.0
            if running:
                self.play(Clip.RUN, True, 1.0)
            else:
                self.play(Clip.WALK, True, 1.0)
        elif self.landing <= 0.0 and turn != 0.0:
            self.play(Clip.WALK, True, TURN_STEP_RATE)
        elif self.landing <= 0.0:
            self.play(Clip.IDLE, True, 1.0)
        ahead = self.forward() * (speed * step)
        east = self.position[0] + ahead[0]
        north = self.position[1] + ahead[1]
        height = self.ground(east, north, self.position[2] + STEP_UP)
        self.position = Vector([east, north, height])

    def fly(self, step: f64) -> None:
        self.velocity = self.velocity.at[2].set(
            self.velocity[2] - GRAVITY * step
        )
        before = self.position[2]
        self.position = self.position + self.velocity * step
        ground = self.ground(
            self.position[0],
            self.position[1],
            max(before, self.position[2]) + STEP_UP,
        )
        if self.position[2] <= ground:
            self.position = self.position.at[2].set(ground)
            self.airborne = False
            self.landing = LAND_RECOVERY
            self.play(Clip.JUMP_LAND, False, 1.0)
        elif self.clip == Clip.JUMP_START and self.clip_time >= self.jump_start:
            self.play(Clip.JUMP_AIR, True, 1.0)

    def place(self) -> None:
        # The heading's turn about +z after standing the glTF human, Y-up
        # facing +Z, on +Z up facing north (+Y): rotation_z(heading) times
        # [[-1, 0, 0], [0, 0, 1], [0, 1, 0]].
        c = vd.cos(self.heading)
        s = vd.sin(self.heading)
        rotation = Matrix([[-c, 0.0, -s], [-s, 0.0, c], [0.0, 1.0, 0.0]])
        self.world.access().set(
            self.entity,
            ParentFromLocal(Entity(), rigid(rotation, self.position)),
        )


@vd.host
class FollowCamera:
    """A third-person camera orbiting the walker: right-drag orbits, the
    wheel zooms, and once left alone it swings in behind the walker as it
    moves. It stays above the ground."""

    yaw: f64
    pitch: f64
    distance: f64
    since_orbit: f64
    focus: Vector[f64, 3]
    eye: Vector[f64, 3]

    def start(
        self, terrain: Terrain, walker: Vector[f64, 3], heading: f64
    ) -> None:
        """Looks at the walker at walker from behind its heading."""
        self.yaw = heading
        self.pitch = FOLLOW_PITCH
        self.distance = FOLLOW_DISTANCE
        self.focus = walker.at[2].set(walker[2] + FOLLOW_HEIGHT)
        self.since_orbit = FOLLOW_DELAY
        self.eye = self.place_eye(terrain)

    def place_eye(self, terrain: Terrain) -> Vector[f64, 3]:
        eye = self.focus - view_direction(self.yaw, self.pitch) * self.distance
        ground = terrain.ground_height(eye[0], eye[1])
        return eye.at[2].set(max(eye[2], ground + CAMERA_CLEARANCE))

    def update(
        self,
        terrain: Terrain,
        walker: Vector[f64, 3],
        heading: f64,
        moving: bool,
        drag: Vector[f64, 2],
        wheel: f64,
        step: f64,
    ) -> None:
        if drag[0] != 0.0 or drag[1] != 0.0:
            self.since_orbit = 0.0
        self.since_orbit += step
        self.yaw -= drag[0] * LOOK_RATE
        self.pitch = vd.clamp(self.pitch - drag[1] * LOOK_RATE, -1.2, 0.6)
        zoom = vd.exp(-wheel * vd.log(ZOOM_FACTOR))
        self.distance = vd.clamp(
            self.distance * zoom, FOLLOW_MIN_DISTANCE, FOLLOW_MAX_DISTANCE
        )
        if moving and self.since_orbit >= FOLLOW_DELAY:
            offset = heading - self.yaw
            behind = vd.atan2(vd.sin(offset), vd.cos(offset))
            self.yaw += behind * approach(FOLLOW_SWING_RATE, step)
        target = walker.at[2].set(walker[2] + FOLLOW_HEIGHT)
        self.focus = self.focus + (target - self.focus) * approach(
            FOLLOW_RATE, step
        )
        self.eye = self.place_eye(terrain)

    def look_yaw(self) -> f64:
        """The heading the camera looks at the walker along."""
        view = self.focus - self.eye
        return vd.atan2(-view[0], view[1])

    def look_pitch(self) -> f64:
        """The pitch the camera looks at the walker along."""
        view = self.focus - self.eye
        return vd.atan2(view[2], vd.norm(view.xy))


@vd.host
class FlyingCamera:
    """A camera flown by WASD, Q and E, turned by right-dragging."""

    yaw: f64
    pitch: f64
    eye: Vector[f64, 3]
    focus: Vector[f64, 3]

    def start(self, eye: Vector[f64, 3], yaw: f64, pitch: f64) -> None:
        self.eye = eye
        self.yaw = yaw
        self.pitch = pitch
        self.focus = eye + view_direction(yaw, pitch)

    def update(
        self,
        flight: Vector[f64, 3],
        fast: bool,
        drag: Vector[f64, 2],
        step: f64,
    ) -> None:
        """Flies flight's components, each from -1 to 1, to the right,
        forward and up, faster when fast."""
        self.yaw -= drag[0] * LOOK_RATE
        self.pitch = vd.clamp(
            self.pitch - drag[1] * LOOK_RATE, -FLY_PITCH_LIMIT, FLY_PITCH_LIMIT
        )
        up = Vector([0.0, 0.0, 1.0])
        forward = view_direction(self.yaw, self.pitch)
        right = vd.normalize(vd.cross(forward, up))
        speed: f64 = FLY_SPEED
        if fast:
            speed = FLY_SPEED * FAST_FACTOR
        moved = right * flight[0] + forward * flight[1] + up * flight[2]
        self.eye = self.eye + moved * (speed * step)
        self.focus = self.eye + forward


@vd.host(meta=vd.meta(vernon_system="frame", structural=True))
class WalkSystem:
    """Steps the walker and the camera each frame by the input of the
    viewport `view`, and reselects the terrain tiles for the camera once it
    has moved. F switches between following the walker and flying free.
    Reselecting spawns and destroys tiles."""

    view: str
    camera: Entity
    viewport: Viewport
    terrain: Terrain
    walker: Walker
    follow: FollowCamera
    flying: FlyingCamera
    is_flying: bool
    # Walks forward, turning slowly, without input, so a run measures the
    # frames walking costs.
    walking: bool
    # Walks forward turning at the full turn rate without input, so the
    # camera swings behind the walker and a run measures the frames turning
    # costs.
    turning: bool
    selected_eye: Vector[f64, 3]
    selected_at: f64

    def start(
        self,
        world: World,
        camera: Entity,
        viewport: Viewport,
        terrain: Terrain,
    ) -> None:
        """Spawns the walker on the terrain, with the camera following it."""
        self.camera = camera
        self.viewport = viewport
        self.terrain = terrain
        self.walker.spawn(world, terrain)
        self.follow.start(terrain, self.walker.position, self.walker.heading)
        self.selected_eye = self.follow.eye

    def held(self, access: Access, key: Key) -> bool:
        return input_key_held(access, self.view, key)

    def axis(self, access: Access, negative: Key, positive: Key) -> f64:
        """1 while only positive is held, -1 while only negative is, and 0
        otherwise."""
        value: f64 = 0.0
        if self.held(access, positive):
            value += 1.0
        if self.held(access, negative):
            value -= 1.0
        return value

    def run(self, world: World, clock: Clock) -> None:
        access = world.access()
        now = clock.real_time
        step = min(clock.step, MAX_STEP)
        real_step = min(clock.real_step, MAX_STEP)
        if input_key_pressed(access, self.view, Key.f):
            if self.is_flying:
                self.is_flying = False
            else:
                self.flying.start(
                    self.follow.eye,
                    self.follow.look_yaw(),
                    self.follow.look_pitch(),
                )
                self.is_flying = True
        turn = self.axis(access, Key.right_arrow, Key.left_arrow)
        if self.walking:
            turn = 0.1
        if self.turning:
            turn = 1.0
        self.walker.update(
            turn,
            input_key_pressed(access, self.view, Key.space),
            self.walking or self.turning or self.held(access, Key.up_arrow),
            self.held(access, Key.left_shift)
            or self.held(access, Key.right_shift),
            step,
        )
        drag = input_drag(access, self.view, MouseButton.right)
        wheel = input_wheel(access, self.view)[1]
        eye = self.follow.eye
        if self.is_flying:
            flight = Vector(
                [
                    self.axis(access, Key.a, Key.d),
                    self.axis(access, Key.s, Key.w),
                    self.axis(access, Key.q, Key.e),
                ]
            )
            fast = self.held(access, Key.left_ctrl) or self.held(
                access, Key.right_ctrl
            )
            self.flying.update(flight, fast, drag, real_step)
            eye = self.flying.eye
            place_camera(access, self.camera, eye, self.flying.focus)
        else:
            self.follow.update(
                self.terrain,
                self.walker.position,
                self.walker.heading,
                self.walker.moving,
                drag,
                wheel,
                real_step,
            )
            eye = self.follow.eye
            place_camera(access, self.camera, eye, self.follow.focus)
        moved = vd.norm(eye - self.selected_eye) > 0.0
        if now - self.selected_at >= RESELECT_INTERVAL and moved:
            self.terrain.update(self.camera, self.viewport.extent())
            self.selected_eye = eye
            self.selected_at = now


@vd.host(meta=vd.meta(vernon_system="present"))
class SceneView:
    """Draws the world from its camera into the viewport window `name`,
    once the frame's other systems have moved it, and keeps the viewport the
    size the window shows it at."""

    name: str
    viewport: Viewport
    camera: Entity

    def run(self, access: Access, clock: Clock, ui: Ui) -> None:
        extent = input_extent(access, self.name)
        shown = self.viewport.extent()
        resized = extent.width != shown.width or extent.height != shown.height
        if extent.width != 0 and resized:
            self.viewport.resize(extent)
        self.viewport.render(self.camera)
        options = WindowOptions(
            title_bar=True,
            tab_bar=False,
            scrollbar=True,
            menu_bar=False,
            dock=True,
        )
        with ui.window(self.name, options):
            ui.viewport(self.name, self.viewport, f"fps: {ui.fps():.0f}")


@vd.host(effects="write")
def spawn_sun(world: World) -> None:
    """A sun high in the south-west, with a warm radiance, where the glow
    engine/render/stylized_sky.py bakes into the sky is."""
    toward = Vector([-0.45, -0.55, 0.70])
    zero = Vector([0.0, 0.0, 0.0])
    up = Vector([0.0, 0.0, 1.0])
    sun = spawn_part(world, "sun", Entity(), look_at(zero, -toward, up))
    world.access().set(sun, Sunlight(Vector([3.0, 2.85, 2.55])))


@vd.host
class Site:
    """Where the human walks: the terrain the server baked around the anchor
    (latitude, longitude, altitude), or with `flat` the flat landscape
    flat_bake.py lays the same OSM on, centered on its anchor. `root` is the
    repository, which the model and the default terrain `storage` are
    under."""

    # Where the tiles in terrain_data are baked, in Shanghai's Pudong.
    latitude: f64 = 31.185
    longitude: f64 = 121.63
    altitude: f64 = 0.0
    root: str = "."
    # applications/robot/terrain_data, or flat_terrain_data, when empty.
    storage: str = ""
    flat: bool = False

    def spawn_terrain(self, world: World) -> Entity:
        """The terrain at the origin: the planet's PlanetTerrain around the
        anchor or, with flat, the Landscape centered on it, its x and y east
        and north of the anchor."""
        identity = Matrix([[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        zero = Vector([0.0, 0.0, 0.0])
        terrain = spawn_part(world, "terrain", Entity(), rigid(identity, zero))
        access = world.access()
        robot = f"{self.root}/applications/robot"
        props = f"{robot}/assets/placement/props.json"
        storage = self.storage
        if self.flat:
            if len(storage) == 0:
                storage = f"{robot}/flat_terrain_data"
            landscape = Landscape(FLAT_LENGTH_M, FLAT_LOD_NUM, RESOLUTION_POWER)
            access.set(terrain, landscape)
            landscape_set_storage(access, terrain, storage)
            landscape_set_props(access, terrain, props)
        else:
            if len(storage) == 0:
                storage = f"{robot}/terrain_data"
            planet = PlanetTerrain(
                EARTH_RADIUS_M,
                LOD_NUM,
                RESOLUTION_POWER,
                self.latitude,
                self.longitude,
                self.altitude,
            )
            access.set(terrain, planet)
            planet_terrain_set_storage(access, terrain, storage)
            planet_terrain_set_props(access, terrain, props)
        return terrain


@vd.host
def main() -> None:
    """Opens the window on the site the options choose, run from the
    repository or with --root naming it, until it closes, or for --frames
    frames, then captures the view's last frame to the image --capture names,
    if any. --lat, --lon and --alt are the anchor, --storage the terrain's
    tiles, --flat walks the flat landscape, --no-vsync draws unsynced,
    --walk walks without input, and --turn walks in a tight circle without
    input."""
    app = Application.create()
    app.open_window("PlanetWalker", 1280, 720, not option_flag("no-vsync"))
    root = option_str("root", ".")
    storage = option_str("storage", "")
    site = Site(root=root, storage=storage, flat=option_flag("flat"))
    site.latitude = option_f64("lat", site.latitude)
    site.longitude = option_f64("lon", site.longitude)
    site.altitude = option_f64("alt", site.altitude)
    world = World.create()
    spawn_sun(world)
    access = world.access()
    camera = entity_create(world)
    name_set_value(access, camera, "camera")
    # The scene is in the anchor's east-north-up frame, so +z is up. The
    # first tiles are selected from behind the anchor, before the ground under
    # it is known.
    zero = Vector([0.0, 0.0, 0.0])
    behind = view_direction(0.0, FOLLOW_PITCH) * -FOLLOW_DISTANCE
    place_camera(access, camera, behind, zero)
    viewport = Viewport.create(
        world, Extent(width=1280, height=720), "cubemaps/stylized_sky"
    )
    # Saturated with deeper midtones, a little bloom, and a blue haze that
    # thins 100 m up and halves what is seen about 900 m away on the ground.
    viewport.set_look(
        ViewportLook(
            exposure_compensation=0.0,
            bloom=0.04,
            contrast=1.3,
            saturation=1.35,
            fog_density=0.0008,
            fog_falloff=0.01,
            fog_height=0.0,
            fog_up=Vector([0.0, 0.0, 1.0]),
        )
    )
    terrain = Terrain.create(world, site.spawn_terrain(world))
    terrain.update(camera, viewport.extent())
    # Quaternius' Universal Animation Library: a mannequin with its clips,
    # CC0.
    model = (
        f"{site.root}/assets/third_party/models/gltf/quaternius_ual/"
        "animation_library.glb"
    )
    # The window the world is viewed in keys its viewport input.
    walk = WalkSystem(
        view="Visualizer",
        walker=Walker(model=model),
        walking=option_flag("walk"),
        turning=option_flag("turn"),
    )
    walk.start(world, camera, viewport, terrain)
    app.add_system(world, walk)
    scene = SceneView(name="Visualizer", viewport=viewport, camera=camera)
    app.add_system(world, scene)
    frames = option_i32("frames", 0)
    if frames == 0:
        app.run()
    for _ in range(frames):
        app.update()
    capture = option_str("capture", "")
    if len(capture) > 0:
        viewport.capture(capture)
    app.destroy()
    world.destroy()


if __name__ == "__main__":
    main()
