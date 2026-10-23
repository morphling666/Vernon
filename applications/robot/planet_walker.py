"""Walks a human over the terrain the server baked around a GPS anchor.

The arrow keys steer the human: up walks, Shift with up runs, left and right
turn, and Space jumps. The camera follows behind it: dragging with the right
mouse button orbits and the wheel zooms. F switches to flying the camera free:
W, A, S and D fly it, Q and E lower and raise it, Ctrl speeds it up, and
right-dragging looks around. Click the view first to focus it.
"""

import argparse
import time
from pathlib import Path

import numpy as np
from engine import api
from engine.application import Application
from engine.lib_loader import libvcore
from engine.location.local_frame import EARTH_RADIUS_M
from engine.location.osm_gis import GlobalPosition
from engine.scene.animated_model import AnimatedModel
from engine.scene.planet import Planet, PlanetActor
from engine.scene.scene import SceneSystem
from engine.system import System

TERRAIN_DATA = Path(__file__).resolve().parent / "terrain_data"
LOD_NUM = 17
RESOLUTION_POWER = 8

# Quaternius' Universal Animation Library: a mannequin with its clips, CC0.
HUMAN = (
    Path(__file__).resolve().parents[2]
    / "assets/third_party/models/gltf/quaternius_ual/animation_library.glb"
)
IDLE = "Idle_Loop"
WALK = "Walk_Loop"
RUN = "Jog_Fwd_Loop"
JUMP_START = "Jump_Start"
JUMP_AIR = "Jump_Loop"
JUMP_LAND = "Jump_Land"
# The clips run in place; these are the speeds their planted feet sweep back
# at, so the feet do not slide.
WALK_SPEED = 1.1
RUN_SPEED = 5.9
# Turning in place steps with the walk clip slowed down to this rate.
TURN_STEP_RATE = 0.6
TURN_RATE = np.pi / 2
JUMP_SPEED = 4.0
GRAVITY = 9.81
# Jump_Land stands back up this long after its impact.
LAND_RECOVERY = 0.8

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

FLY_SPEED = 10.0
FAST_FACTOR = 5.0
LOOK_RATE = 0.004
# The longest frame step simulated, so a stall does not teleport anything.
MAX_STEP = 0.1
# Moving the camera reselects the terrain tiles at most this often.
RESELECT_INTERVAL = 0.25

_UP = np.array([0.0, 0.0, 1.0])
# The glTF human is Y-up facing +Z; this stands it on the scene's +Z up,
# facing north (+Y) at heading zero.
_STAND_UP = np.array([[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]])


def _rotation_z(angle: float) -> np.ndarray:
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def _rigid(rotation: np.ndarray, translation: np.ndarray) -> api.Transform:
    return api.Transform(
        kind=api.TransformKind.rigid,
        rotation=rotation.tolist(),
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[[0.0] * 3] * 3,
        translation=translation.tolist(),
    )


class Keys:
    """The keys held down in a window while it has focus. The window
    reports a held key as pressed every frame."""

    def __init__(self, window) -> None:
        self._held: set = set()
        self._pressed: set = set()
        window.setKeyboardEventHandler(self._on_key)

    def _on_key(self, event) -> None:
        if event.action == libvcore.DeviceAction.KeyPress:
            if event.key not in self._held:
                self._pressed.add(event.key)
            self._held.add(event.key)
        elif event.action == libvcore.DeviceAction.KeyRelease:
            self._held.discard(event.key)

    def axis(self, negative, positive) -> float:
        return float(positive in self._held) - float(negative in self._held)

    def held(self, *keys) -> bool:
        return any(key in self._held for key in keys)

    def take_press(self, key) -> bool:
        """Whether key went down since the last time this was asked."""
        pressed = key in self._pressed
        self._pressed.discard(key)
        return pressed


class Walker:
    """A human on the ground, steered by the arrow keys: it walks or runs at
    the speed its clips step at, turns, and jumps on Space."""

    def __init__(self, scene: SceneSystem, actor: PlanetActor) -> None:
        self._world = scene.world
        self._actor = actor
        self.entity = api.entity_create(self._world)
        api.name_set_value(self._world, self.entity, "walker")
        self.position = np.array([0.0, 0.0, actor.ground_height(0.0, 0.0)])
        self.heading = 0.0
        # A skeleton binds only in a placed space.
        self._place()
        self._model = AnimatedModel(self._world, HUMAN, self.entity)
        self._jump_start = self._model.clip_duration(JUMP_START)
        self._clip = ""
        self._loop = True
        self._rate = 1.0
        self._clip_time = 0.0
        self._airborne = False
        self._velocity = np.zeros(3)
        self._landing = 0.0
        self.moving = False
        self._play(IDLE)

    def _play(self, clip: str, loop: bool = True, rate: float = 1.0) -> None:
        if (clip, loop) != (self._clip, self._loop):
            self._model.play(clip, loop)
            self._clip, self._loop, self._clip_time = clip, loop, 0.0
        self._rate = rate

    def _forward(self) -> np.ndarray:
        return np.array([-np.sin(self.heading), np.cos(self.heading), 0.0])

    def update(self, keys: Keys, step: float) -> None:
        key = libvcore.Key
        turn = keys.axis(key.Key_RightArrow, key.Key_LeftArrow)
        self.heading += turn * TURN_RATE * step
        # A press in the air is dropped, not kept for the landing.
        jump = keys.take_press(key.Key_Space)
        if self._airborne:
            self._fly(step)
        else:
            self._walk(keys, turn, jump, step)
        self._clip_time += step * self._rate
        self._model.update(step * self._rate)
        self._place()

    def _walk(self, keys: Keys, turn: float, jump: bool, step: float) -> None:
        key = libvcore.Key
        forward = keys.held(key.Key_UpArrow)
        running = keys.held(key.Key_LeftShift, key.Key_RightShift)
        speed = (RUN_SPEED if running else WALK_SPEED) if forward else 0.0
        self.moving = forward
        if jump:
            # The jump keeps the speed it leaves the ground with.
            self._airborne = True
            self._velocity = self._forward() * speed
            self._velocity[2] = JUMP_SPEED
            self._play(JUMP_START, loop=False)
            return
        self._landing = max(self._landing - step, 0.0)
        if forward:
            self._landing = 0.0
            self._play(RUN if running else WALK)
        elif self._landing > 0.0:
            pass
        elif turn != 0.0:
            self._play(WALK, rate=TURN_STEP_RATE)
        else:
            self._play(IDLE)
        self.position[:2] += self._forward()[:2] * speed * step
        self.position[2] = self._actor.ground_height(*self.position[:2])

    def _fly(self, step: float) -> None:
        self._velocity[2] -= GRAVITY * step
        self.position += self._velocity * step
        ground = self._actor.ground_height(*self.position[:2])
        if self.position[2] <= ground:
            self.position[2] = ground
            self._airborne = False
            self._landing = LAND_RECOVERY
            self._play(JUMP_LAND, loop=False)
        elif self._clip == JUMP_START and self._clip_time >= self._jump_start:
            self._play(JUMP_AIR)

    def _place(self) -> None:
        api.parent_from_local_set(
            self._world,
            self.entity,
            api.ParentFromLocal(
                parent=api.Entity(),
                transform=_rigid(
                    _rotation_z(self.heading) @ _STAND_UP, self.position
                ),
            ),
        )


class Mouse:
    """The right-button drag and the wheel turns a window got since they
    were last taken."""

    def __init__(self, window) -> None:
        self._last = None
        self._drag = np.zeros(2)
        self._wheel = 0.0
        window.setMouseEventHandler(self._on_mouse)
        window.setWheelEventHandler(self._on_wheel)

    def _on_mouse(self, event) -> None:
        if not event.buttons & libvcore.MouseButton.RightButton:
            return
        point = np.array([event.x(), event.y()])
        if event.action == libvcore.DeviceAction.MouseMove and (
            self._last is not None
        ):
            self._drag += point - self._last
        self._last = (
            None
            if event.action == libvcore.DeviceAction.MouseRelease
            else point
        )

    def _on_wheel(self, event) -> None:
        self._wheel += event.y()

    def take_drag(self) -> np.ndarray:
        drag, self._drag = self._drag, np.zeros(2)
        return drag

    def take_wheel(self) -> float:
        wheel, self._wheel = self._wheel, 0.0
        return wheel


def _view(yaw: float, pitch: float) -> np.ndarray:
    """The view direction at heading yaw, counterclockwise from north, and
    pitch up from the horizon."""
    return np.array(
        [
            -np.cos(pitch) * np.sin(yaw),
            np.cos(pitch) * np.cos(yaw),
            np.sin(pitch),
        ]
    )


def _approach(rate: float, step: float) -> float:
    """The share of the remaining way a value eased at rate per second
    covers in step seconds, whatever the frame rate."""
    return 1.0 - np.exp(-rate * step)


class FollowCamera:
    """A third-person camera orbiting the walker: right-drag orbits, the
    wheel zooms, and once left alone it swings in behind the walker as it
    moves. It stays above the ground."""

    def __init__(self, scene: SceneSystem, actor: PlanetActor, walker) -> None:
        self._scene = scene
        self._actor = actor
        self._walker = walker
        self._yaw = walker.heading
        self._pitch = FOLLOW_PITCH
        self._distance = FOLLOW_DISTANCE
        self._focus = self._target()
        self._since_orbit = FOLLOW_DELAY
        self.eye = self._eye()

    def _target(self) -> np.ndarray:
        return self._walker.position + _UP * FOLLOW_HEIGHT

    def _eye(self) -> np.ndarray:
        eye = self._focus - _view(self._yaw, self._pitch) * self._distance
        ground = self._actor.ground_height(*eye[:2])
        eye[2] = max(eye[2], ground + CAMERA_CLEARANCE)
        return eye

    def update(self, mouse: Mouse, step: float) -> None:
        drag = mouse.take_drag()
        if drag.any():
            self._since_orbit = 0.0
        self._since_orbit += step
        self._yaw -= drag[0] * LOOK_RATE
        self._pitch = float(
            np.clip(self._pitch - drag[1] * LOOK_RATE, -1.2, 0.6)
        )
        self._distance = float(
            np.clip(
                self._distance * ZOOM_FACTOR ** -mouse.take_wheel(),
                FOLLOW_MIN_DISTANCE,
                FOLLOW_MAX_DISTANCE,
            )
        )
        if self._walker.moving and self._since_orbit >= FOLLOW_DELAY:
            behind = np.angle(np.exp(1j * (self._walker.heading - self._yaw)))
            self._yaw += behind * _approach(FOLLOW_SWING_RATE, step)
        self._focus += (self._target() - self._focus) * _approach(
            FOLLOW_RATE, step
        )
        self.eye = self._eye()
        self._scene.set_camera(self.eye, self._focus, _UP, far=20000.0)

    @property
    def orientation(self) -> tuple[float, float]:
        """The yaw and pitch the camera looks at the walker along."""
        view = self._focus - self.eye
        return (
            float(np.arctan2(-view[0], view[1])),
            float(np.arctan2(view[2], np.linalg.norm(view[:2]))),
        )


class FlyingCamera:
    """A camera flown by WASD, Q and E, turned by right-dragging."""

    def __init__(
        self,
        scene: SceneSystem,
        eye: np.ndarray,
        orientation: tuple[float, float],
    ) -> None:
        self._scene = scene
        self.eye = eye.astype(float)
        self._yaw, self._pitch = orientation

    def update(self, keys: Keys, mouse: Mouse, step: float) -> None:
        drag = mouse.take_drag()
        mouse.take_wheel()
        self._yaw -= drag[0] * LOOK_RATE
        self._pitch = float(
            np.clip(
                self._pitch - drag[1] * LOOK_RATE, -0.49 * np.pi, 0.49 * np.pi
            )
        )
        forward = _view(self._yaw, self._pitch)
        right = np.cross(forward, _UP)
        right /= np.linalg.norm(right)
        speed = FLY_SPEED * (
            FAST_FACTOR
            if keys.held(libvcore.Key.Key_LeftCtrl, libvcore.Key.Key_RightCtrl)
            else 1.0
        )
        self.eye += (
            forward * keys.axis(libvcore.Key.Key_S, libvcore.Key.Key_W)
            + right * keys.axis(libvcore.Key.Key_A, libvcore.Key.Key_D)
            + _UP * keys.axis(libvcore.Key.Key_Q, libvcore.Key.Key_E)
        ) * (speed * step)
        self._scene.set_camera(self.eye, self.eye + forward, _UP, far=20000.0)


class WalkSystem(System):
    """Steps the walker and the camera each frame, and reselects the terrain
    tiles for the camera once it has moved. F switches between following the
    walker and flying free."""

    def __init__(
        self, scene: SceneSystem, actor: PlanetActor, anchor: GlobalPosition
    ) -> None:
        super().__init__()
        self._scene = scene
        self._actor = actor
        self._anchor = anchor
        self._keys = Keys(scene.window)
        self._mouse = Mouse(scene.window)
        self._walker = Walker(scene, actor)
        self._follow = FollowCamera(scene, actor, self._walker)
        self._flying = None
        self._last = time.perf_counter()
        self._selected_eye = self._follow.eye.copy()
        self._selected_at = self._last

    def update(self) -> None:
        now = time.perf_counter()
        step = min(now - self._last, MAX_STEP)
        self._last = now
        if self._keys.take_press(libvcore.Key.Key_F):
            self._flying = (
                FlyingCamera(
                    self._scene, self._follow.eye, self._follow.orientation
                )
                if self._flying is None
                else None
            )
        self._walker.update(self._keys, step)
        if self._flying is None:
            self._follow.update(self._mouse, step)
            eye = self._follow.eye
        else:
            self._flying.update(self._keys, self._mouse, step)
            eye = self._flying.eye
        if now - self._selected_at >= RESELECT_INTERVAL and not np.array_equal(
            eye, self._selected_eye
        ):
            self._actor.update(self._anchor)
            self._selected_eye = eye.copy()
            self._selected_at = now


class PlanetWalker(Application):
    def __init__(self, anchor: GlobalPosition, storage: Path) -> None:
        super().__init__()
        self.add_ui("PlanetWalker")
        self._scene = SceneSystem(self._ui)
        # The scene is in the anchor's east-north-up frame, so +z is up. The
        # first tiles are selected from behind the anchor, before the ground
        # under it is known.
        self._scene.set_camera(
            _view(0.0, FOLLOW_PITCH) * -FOLLOW_DISTANCE,
            np.zeros(3),
            _UP,
            far=20000.0,
        )
        self._planet = Planet(
            EARTH_RADIUS_M, LOD_NUM, RESOLUTION_POWER, str(storage)
        )
        self._actor = PlanetActor(self._planet, self._scene)
        self._actor.update(anchor)
        self._walk = WalkSystem(self._scene, self._actor, anchor)
        # The walk poses the scene before the scene renders it.
        self.add_system(self._scene, self.add_system(self._walk))


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--lat", type=float, required=True)
    parser.add_argument("--lon", type=float, required=True)
    parser.add_argument("--alt", type=float, default=0.0)
    parser.add_argument("--storage", type=Path, default=TERRAIN_DATA)
    args = parser.parse_args()
    anchor = GlobalPosition(args.lat, args.lon, args.alt)
    with PlanetWalker(anchor, args.storage) as app:
        app.run()


if __name__ == "__main__":
    main()
