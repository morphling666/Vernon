"""Plays a Go2 policy trained on Vernon physics, steered from the keyboard, in Vernon, in its MuJoCo twin
(`mujoco_go2.py`), or in both side by side from the same start.

python -m legged_lab.vernon.play --checkpoint logs/vernon/go2/<run>/model_1999.pt --sim both --terrain rough

Keys, in the Vernon window once it is clicked, or in the MuJoCo viewer: each press of W or S steps the forward
velocity command up or down, A or D the leftward one, Q or E the turn rate (counterclockwise with Q), within the
ranges the policy trained on; Space zeroes the command, R restarts from a new start, P pauses and T starts or stops
recording. With `--sim both` the command and the restarts drive both robots. The MuJoCo viewer's own shortcuts for
those letters are undone. A robot that falls restarts: Vernon's at a new start, MuJoCo's at the last one.

`--record out.mp4` records from the start; without it T records to `transient/legged_lab/play/`. A recording has a
frame per policy step at the policy's rate, the two simulators side by side with `--sim both`. `--seconds` ends the
run after that much simulated time, as a recording script does.
"""

from __future__ import annotations

import argparse
import gc
import queue
import tempfile
import time
from dataclasses import replace
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import mujoco.viewer
import numpy as np
import torch
from engine import api, application
from engine.scene.scene import SceneSystem
from engine.system import Clock, System, open_cursor
from engine.view import Key, ViewportInput
from PIL import Image
from tensordict import TensorDict

from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.mujoco_go2 import GO2, MujocoGo2
from legged_lab.vernon.sim2sim import TERRAINS, load_policy
from legged_lab.vernon.terrain import Terrain, TerrainCfg
from legged_lab.vernon.vec_env import RandomizationCfg, VernonVecEnv

ROOT = Path(__file__).resolve().parents[4]
RECORDINGS = ROOT / "transient/legged_lab/play"
PLAY_TERRAINS = {
    **{
        name: replace(cfg, levels=1, columns=1, start_levels=1)
        for name, cfg in TERRAINS.items()
    },
    # Two levels of every kind but flat, side by side.
    "mixed": TerrainCfg(levels=2, columns=6, start_levels=2),
}
COMMAND_STEP = 0.25
# At most this many policy steps catch up per frame; a slower machine plays in slow motion.
MAX_STEPS_PER_FRAME = 2
# The follow camera, behind the base along its heading.
CAMERA_DISTANCE = 1.8
CAMERA_ELEVATION = np.radians(-20.0)
CAMERA_SWING_RATE = 3.0
WINDOW = (960, 720)
SKY = "cubemaps/stylized_sky"
SUN_TOWARD = np.array([-0.45, -0.55, 0.70])
SUN_RADIANCE = np.array([3.0, 2.85, 2.55])

ACTIONS = {
    "w": "forward",
    "s": "back",
    "a": "left",
    "d": "right",
    "q": "turn_left",
    "e": "turn_right",
    " ": "stop",
    "r": "restart",
    "p": "pause",
    "t": "record",
}
VERNON_KEYS = {
    Key.Key_W: "w",
    Key.Key_S: "s",
    Key.Key_A: "a",
    Key.Key_D: "d",
    Key.Key_Q: "q",
    Key.Key_E: "e",
    Key.Key_Space: " ",
    Key.Key_R: "r",
    Key.Key_P: "p",
    Key.Key_T: "t",
}


def _rotation(quaternion: np.ndarray) -> np.ndarray:
    """The rotation matrix of a unit quaternion (w, x, y, z)."""
    w, x, y, z = quaternion
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def _yaw(quaternion: np.ndarray) -> float:
    w, x, y, z = quaternion
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def _rigid(rotation: np.ndarray, translation: np.ndarray) -> api.Transform:
    return api.Transform(
        kind=api.TransformKind.rigid,
        rotation=rotation.ravel().tolist(),
        uniform_scale=0.0,
        scale=[0.0, 0.0, 0.0],
        linear=[0.0] * 9,
        translation=np.asarray(translation, dtype=float).tolist(),
    )


def _view(yaw: float) -> np.ndarray:
    """The follow camera's view direction at heading yaw, MuJoCo's camera azimuth."""
    c = np.cos(CAMERA_ELEVATION)
    return np.array(
        [c * np.cos(yaw), c * np.sin(yaw), np.sin(CAMERA_ELEVATION)]
    )


def write_terrain(terrain: Terrain, path: Path) -> Path:
    """The terrain's heightmap as an OBJ mesh of the engine's triangles, checkered per meter, darker below."""
    h = terrain.heights.astype(np.float64)
    rows, cols = h.shape
    cell = terrain.cfg.cell
    y, x = np.meshgrid(
        np.arange(rows) * cell, np.arange(cols) * cell, indexing="ij"
    )
    gy, gx = np.gradient(h, cell)
    normals = np.stack([-gx, -gy, np.ones_like(h)], axis=-1)
    normals /= np.linalg.norm(normals, axis=-1, keepdims=True)
    checker = (np.floor(x) + np.floor(y)) % 2
    shade = 0.3 + 0.12 * checker + 0.8 * np.clip(h, -0.3, 0.3)
    colors = np.stack([shade * 0.9, shade, shade * 0.8], axis=-1)
    vertices = np.concatenate(
        [np.stack([x, y, h], axis=-1), colors], axis=-1
    ).reshape(-1, 6)
    index = np.arange(rows * cols).reshape(rows, cols) + 1
    a, b = index[:-1, :-1], index[:-1, 1:]
    c, d = index[1:, :-1], index[1:, 1:]
    faces = np.concatenate(
        [
            np.stack([a, b, c], axis=-1).reshape(-1, 3),
            np.stack([d, c, b], axis=-1).reshape(-1, 3),
        ]
    )
    normals = normals.reshape(-1, 3)
    if len(terrain.boxes):
        box_vertices, box_normals, box_faces = _box_mesh(terrain.boxes)
        faces = np.concatenate([faces, box_faces + len(vertices)])
        vertices = np.concatenate([vertices, box_vertices])
        normals = np.concatenate([normals, box_normals])
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w") as file:
        file.write("o terrain\n")
        np.savetxt(file, vertices, fmt="v %.4f %.4f %.4f %.3f %.3f %.3f")
        np.savetxt(file, normals, fmt="vn %.4f %.4f %.4f")
        np.savetxt(
            file, np.repeat(faces, 2, axis=1), fmt="f %d//%d %d//%d %d//%d"
        )
    return path


def _box_mesh(boxes: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Boxes (k, 6: center, full size) as colored vertices, normals and 0-based triangles, four vertices per face
    so each face shades flat; a step's top is lighter than its riser, so the noses read."""
    vertices, normals, faces = [], [], []
    for cx, cy, cz, sx, sy, sz in boxes:
        center, half = np.array([cx, cy, cz]), np.array([sx, sy, sz]) / 2.0
        for axis in range(3):
            for side in (-1.0, 1.0):
                normal = np.zeros(3)
                normal[axis] = side
                u, v = [a for a in range(3) if a != axis]
                corners = []
                for du, dv in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
                    corner = center + normal * half
                    corner[u] += du * half[u]
                    corner[v] += dv * half[v]
                    corners.append(corner)
                # Wound counterclockwise about the outward normal.
                if (
                    np.dot(
                        np.cross(
                            corners[1] - corners[0], corners[2] - corners[0]
                        ),
                        normal,
                    )
                    < 0.0
                ):
                    corners.reverse()
                shade = (
                    0.55 + 0.8 * np.clip(cz + half[2], -0.3, 0.3)
                    if normal[2] > 0.0
                    else 0.35
                )
                base = len(vertices)
                vertices += [
                    [*c, shade * 0.9, shade, shade * 0.8] for c in corners
                ]
                normals += [normal] * 4
                faces += [
                    [base, base + 1, base + 2],
                    [base, base + 2, base + 3],
                ]
    return np.asarray(vertices), np.asarray(normals), np.asarray(faces) + 1


class Session:
    """The policy walking the simulators under the keyboard's command: Vernon's single world, which also gives the
    terrain and the starts, and the MuJoCo twin."""

    def __init__(
        self, checkpoint: Path, sims: str, terrain: str, seed: int
    ) -> None:
        self.cfg = go2_cfg(
            1,
            terrain=PLAY_TERRAINS[terrain],
            randomization=RandomizationCfg(friction=None, added_base_mass=None),
            spawn_spread=0.0,
            spawn_yaw=0.0,
            episode_seconds=1e6,
            command_seconds=1e6,
            seed=seed,
        )
        self.env = VernonVecEnv(self.cfg, device="cpu")
        self.policy = load_policy(checkpoint, self.env)
        self.vernon = sims in ("vernon", "both")
        self.twin = (
            MujocoGo2(
                self.cfg,
                self.env.terrain,
                friction=self.cfg.terrain.friction,
                seed=seed,
                scenery=True,
            )
            if sims in ("mujoco", "both")
            else None
        )
        self.limits = np.array(
            [
                self.cfg.lin_vel_x,
                self.cfg.lin_vel_y,
                self.cfg.ang_vel_z,
            ]
        )
        self.command = np.zeros(3)
        self.paused = False
        self.steps = 0
        self._behind = 0.0
        self.restart()

    def restart(self) -> None:
        self.env.reset()
        self.start = (
            self.env.q[0].numpy().copy(),
            self.env.v[0].numpy().copy(),
        )
        if self.twin is not None:
            self.twin.set_state(*self.start)
        self._behind = 0.0

    def press(self, action: str) -> None:
        steps = {
            "forward": (0, 1.0),
            "back": (0, -1.0),
            "left": (1, 1.0),
            "right": (1, -1.0),
            "turn_left": (2, 1.0),
            "turn_right": (2, -1.0),
        }
        if action in steps:
            axis, sign = steps[action]
            low, high = self.limits[axis]
            self.command[axis] = np.clip(
                self.command[axis] + sign * COMMAND_STEP, low, high
            )
        elif action == "stop":
            self.command[:] = 0.0
        elif action == "restart":
            self.restart()
        elif action == "pause":
            self.paused = not self.paused

    def advance(self, seconds: float) -> int:
        """Steps the policy as often as `seconds` of real time hold, within `MAX_STEPS_PER_FRAME`; the steps taken."""
        if self.paused:
            return 0
        self._behind += seconds
        steps = min(int(self._behind / self.cfg.dt), MAX_STEPS_PER_FRAME)
        self._behind = min(self._behind - steps * self.cfg.dt, self.cfg.dt)
        for _ in range(steps):
            self.step()
        return steps

    def step(self) -> None:
        commands = torch.tensor(self.command[None], dtype=torch.float32)
        with torch.no_grad():
            if self.vernon:
                observations = self.env.set_commands(commands)
                self.env.step(self.policy(observations))
            if self.twin is not None:
                observation = torch.tensor(
                    self.twin.observe(self.command), dtype=torch.float32
                )
                action = self.policy(
                    TensorDict({"policy": observation[None]}, batch_size=[1])
                )[0].numpy()
                self.twin.step(action)
                if self._twin_fallen():
                    self.twin.set_state(*self.start)
        self.steps += 1

    def _twin_fallen(self) -> bool:
        q, _ = self.twin.state()
        up = _rotation(q[0:4])[2, 2]
        x, y = q[4], q[5]
        sx, sy = self.env.terrain.size
        return (
            self.twin.base_touching()
            or up < 0.3
            or not (0.0 < x < sx and 0.0 < y < sy)
        )

    def vernon_base(self) -> tuple[np.ndarray, np.ndarray]:
        q = self.env.q[0].numpy()
        return q[0:4].astype(float), q[4:7].astype(float)

    def twin_base(self) -> tuple[np.ndarray, np.ndarray]:
        q, _ = self.twin.state()
        return q[0:4], q[4:7]


class FollowYaw:
    """A heading that swings toward the robot's, so the camera behind it does not jerk with the gait."""

    def __init__(self) -> None:
        self.yaw: float | None = None

    def update(self, target: float, seconds: float) -> float:
        if self.yaw is None:
            self.yaw = target
        behind = np.angle(np.exp(1j * (target - self.yaw)))
        self.yaw += behind * (1.0 - np.exp(-CAMERA_SWING_RATE * seconds))
        return self.yaw


class Recorder:
    """An MP4 of the frames given while it records, at the policy's rate."""

    def __init__(self, path: Path | None, fps: float) -> None:
        self.path = path
        self.fps = fps
        self.recording = path is not None
        self._writer = None

    def toggle(self) -> None:
        self.recording = not self.recording
        if (
            not self.recording
            and self._writer is not None
            and self.path is None
        ):
            self.close()
        print("recording" if self.recording else "recording stopped")

    def add(self, frame: np.ndarray) -> None:
        if not self.recording:
            return
        if self._writer is None:
            path = self.path or RECORDINGS / time.strftime(
                "go2_%Y%m%d_%H%M%S.mp4"
            )
            path.parent.mkdir(parents=True, exist_ok=True)
            self._writer = imageio.get_writer(
                str(path), fps=self.fps, macro_block_size=1, quality=8
            )
            self._written = path
            h, w = frame.shape[:2]
            self._size = (w - w % 2, h - h % 2)
        if (frame.shape[1], frame.shape[0]) != self._size:
            # A movie keeps its first frame's size; the window can resize after.
            frame = np.asarray(
                Image.fromarray(frame).resize(self._size, Image.BILINEAR)
            )
        self._writer.append_data(frame)

    def close(self) -> None:
        if self._writer is not None:
            self._writer.close()
            print(f"recorded {self._written}")
            self._writer = None


class MujocoView:
    """The twin in MuJoCo's passive viewer, the camera following the base; its presses queue for the session."""

    def __init__(self, session: Session) -> None:
        self.session = session
        twin = session.twin
        self.presses: queue.Queue[str] = queue.Queue()
        self.viewer = mujoco.viewer.launch_passive(
            twin.model,
            twin.data,
            key_callback=self._key,
            show_left_ui=False,
            show_right_ui=False,
        )
        self._configure(self.viewer.cam)
        self._flags = (
            self.viewer.opt.flags.copy(),
            self.viewer.user_scn.flags.copy(),
        )
        self._yaw = FollowYaw()
        self.renderer = None

    def _key(self, keycode: int) -> None:
        key = chr(keycode).lower() if 32 <= keycode < 127 else None
        if key in ACTIONS:
            self.presses.put(ACTIONS[key])

    def _configure(self, camera: mujoco.MjvCamera) -> None:
        camera.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        camera.trackbodyid = self.session.twin.base
        camera.distance = CAMERA_DISTANCE
        camera.elevation = np.degrees(CAMERA_ELEVATION)

    def take_presses(self) -> list[str]:
        presses = []
        while not self.presses.empty():
            presses.append(self.presses.get())
        return presses

    @property
    def running(self) -> bool:
        return self.viewer.is_running()

    def sync(self, seconds: float) -> None:
        rotation, _ = self.session.twin_base()
        yaw = self._yaw.update(_yaw(rotation), seconds)
        with self.viewer.lock():
            self.viewer.opt.flags[:] = self._flags[0]
            self.viewer.user_scn.flags[:] = self._flags[1]
            self.viewer.cam.azimuth = np.degrees(yaw)
        self.viewer.sync()

    def frame(self, height: int, width: int) -> np.ndarray:
        """The twin from the follow camera, offscreen."""
        twin = self.session.twin
        if self.renderer is None or (
            self.renderer.height,
            self.renderer.width,
        ) != (
            height,
            width,
        ):
            twin.model.vis.global_.offwidth = max(
                twin.model.vis.global_.offwidth, width
            )
            twin.model.vis.global_.offheight = max(
                twin.model.vis.global_.offheight, height
            )
            self.renderer = mujoco.Renderer(twin.model, height, width)
            self._camera = mujoco.MjvCamera()
            self._configure(self._camera)
        self._camera.azimuth = self.viewer.cam.azimuth
        self.renderer.update_scene(twin.data, camera=self._camera)
        return self.renderer.render()

    def close(self) -> None:
        if self.renderer is not None:
            self.renderer.close()
        self.viewer.close()


class VernonView(System):
    """Draws Vernon's world in the render world each frame: the terrain's mesh, and the Go2 the MJCF imports with
    each link placed where the physics world has it. It steps the session by the frame's real time, takes the
    window's key presses, follows the base with the camera and gives the recorder its frames."""

    structural = True

    def __init__(
        self,
        scene: SceneSystem,
        session: Session,
        recorder: Recorder,
        mujoco_view: MujocoView | None,
        terrain_mesh: Path,
        seconds: float | None,
    ) -> None:
        super().__init__()
        self.scene = scene
        self.session = session
        self.recorder = recorder
        self.mujoco_view = mujoco_view
        self.seconds = seconds
        self.done = False
        self._inputs = open_cursor(scene.world, ViewportInput)
        self._yaw = FollowYaw()
        self._frame_file = Path(tempfile.mkdtemp()) / "frame.png"
        world = scene.world
        api.import_model(world, str(terrain_mesh), api.Entity())
        robot = api.import_model(world, str(GO2), api.Entity())
        if robot is None:
            raise RuntimeError(f"cannot import {GO2}")
        access = world.access()
        names = session.env.link_names
        by_name = {}
        for entity in access.entities(api.Name):
            name = api.name_get_value(access, entity)
            if name in names:
                if name in by_name:
                    raise ValueError(
                        f"the render world has two links named {name}"
                    )
                by_name[name] = entity
        missing = [name for name in names if name not in by_name]
        if missing:
            raise ValueError(f"the imported Go2 has no links {missing}")
        self.links = [by_name[name] for name in names]
        link_of = {entity: k for k, entity in enumerate(self.links)}
        # Per link its spatial parent and, when that is another link, the link's index; a link below no link sits
        # in its parent's space, which stays where the import placed it.
        self._parents = []
        for entity in self.links:
            parent = access.get(entity, api.ParentFromLocal).parent
            self._parents.append((parent, link_of.get(parent)))

    def _place_links(self, access) -> None:
        poses = self.session.env.link_poses[0].numpy().astype(float)
        rotations = [_rotation(pose[3:7]) for pose in poses]
        for k, entity in enumerate(self.links):
            parent, link = self._parents[k]
            if link is not None:
                parent_rotation, parent_origin = (
                    rotations[link],
                    poses[link, 0:3],
                )
            elif access.alive(parent):
                placed = access.get(parent, api.WorldFromLocal).transform
                parent_rotation = np.asarray(placed.rotation).reshape(3, 3)
                parent_origin = np.asarray(placed.translation)
            else:
                parent_rotation, parent_origin = np.eye(3), np.zeros(3)
            local = parent_rotation.T @ rotations[k]
            origin = parent_rotation.T @ (poses[k, 0:3] - parent_origin)
            access.set(
                entity,
                api.ParentFromLocal(
                    parent=parent, transform=_rigid(local, origin)
                ),
            )

    def _follow(self, seconds: float) -> None:
        rotation, origin = self.session.vernon_base()
        yaw = self._yaw.update(_yaw(rotation), seconds)
        focus = origin + np.array([0.0, 0.0, 0.05])
        eye = focus - _view(yaw) * CAMERA_DISTANCE
        self.scene.set_camera(eye, focus, np.array([0.0, 0.0, 1.0]))

    def _capture(self) -> np.ndarray:
        self.scene.viewport.capture(str(self._frame_file))
        return imageio.imread(self._frame_file)[..., :3]

    def run(self, world: api.World, clock: Clock) -> None:
        presses = [
            VERNON_KEYS[key]
            for viewed in self._inputs.read()
            if viewed.key == self.scene.name
            for key in viewed.keys_pressed
            if key in VERNON_KEYS
        ]
        actions = [ACTIONS[key] for key in presses]
        if self.mujoco_view is not None:
            actions += self.mujoco_view.take_presses()
        for action in actions:
            if action == "record":
                self.recorder.toggle()
            else:
                self.session.press(action)
        seconds = min(clock.real_step, 0.1)
        steps = self.session.advance(seconds)
        access = world.access()
        self._place_links(access)
        self._follow(seconds)
        if self.mujoco_view is not None:
            self.mujoco_view.sync(seconds)
            if not self.mujoco_view.running:
                self.done = True
        if steps and self.recorder.recording and self.session.steps > 1:
            frame = self._capture()
            if self.mujoco_view is not None:
                frame = np.concatenate(
                    [frame, self.mujoco_view.frame(*frame.shape[:2])], axis=1
                )
            for _ in range(steps):
                self.recorder.add(frame)
        if (
            self.seconds is not None
            and self.session.steps * self.session.cfg.dt >= self.seconds
        ):
            self.done = True


def play_vernon(
    app: api.Application,
    session: Session,
    recorder: Recorder,
    mujoco_view: MujocoView | None,
    terrain: str,
    seconds: float | None,
) -> None:
    """Runs the app's open window until it closes, `seconds` pass or the MuJoCo viewer closes."""
    mesh = write_terrain(
        session.env.terrain, RECORDINGS / f"{terrain}.terrain.obj"
    )
    scene = SceneSystem(application.gui(app), sky=SKY)
    scene.set_sun(SUN_TOWARD, SUN_RADIANCE)
    scene.viewport.set_look(
        api.ViewportLook(
            exposure_compensation=-0.8,
            bloom=0.02,
            contrast=1.25,
            saturation=1.2,
            fog_density=0.0,
            fog_falloff=0.01,
            fog_height=0.0,
            fog_up=[0.0, 0.0, 1.0],
        )
    )
    view = VernonView(scene, session, recorder, mujoco_view, mesh, seconds)
    application.add_system(app, scene.world, view)
    application.add_system(app, scene.world, scene)
    while not app.should_close() and not view.done:
        app.update()


def play_mujoco(
    session: Session,
    recorder: Recorder,
    view: MujocoView,
    seconds: float | None,
) -> None:
    last = time.perf_counter()
    while view.running:
        now = time.perf_counter()
        elapsed, last = min(now - last, 0.1), now
        for action in view.take_presses():
            if action == "record":
                recorder.toggle()
            else:
                session.press(action)
        steps = session.advance(elapsed)
        view.sync(elapsed)
        if steps and recorder.recording:
            frame = view.frame(*WINDOW[::-1])
            for _ in range(steps):
                recorder.add(frame)
        if seconds is not None and session.steps * session.cfg.dt >= seconds:
            break
        time.sleep(max(session.cfg.dt / 2.0 - (time.perf_counter() - now), 0.0))


def main() -> None:
    parser = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument(
        "--sim", choices=("vernon", "mujoco", "both"), default="both"
    )
    parser.add_argument(
        "--terrain", choices=tuple(PLAY_TERRAINS), default="flat"
    )
    parser.add_argument(
        "--record", type=Path, help="an MP4 to record from the start"
    )
    parser.add_argument(
        "--command", type=float, nargs=3, metavar=("VX", "VY", "WZ")
    )
    parser.add_argument(
        "--seconds", type=float, help="end after this much simulated time"
    )
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args()

    app = None
    session = recorder = mujoco_view = None
    try:
        if args.sim != "mujoco":
            # The window starts the asset service the physics worlds then share; they would start a narrower one.
            app = api.Application.create()
            app.open_window("Go2 in Vernon", *WINDOW, True)
        session = Session(args.checkpoint, args.sim, args.terrain, args.seed)
        if args.command is not None:
            session.command[:] = np.clip(args.command, *session.limits.T)
        recorder = Recorder(args.record, 1.0 / session.cfg.dt)
        mujoco_view = MujocoView(session) if session.twin is not None else None
        if app is not None:
            play_vernon(
                app, session, recorder, mujoco_view, args.terrain, args.seconds
            )
        else:
            play_mujoco(session, recorder, mujoco_view, args.seconds)
    finally:
        if recorder is not None:
            recorder.close()
        if mujoco_view is not None:
            mujoco_view.close()
        # The policy's runner and the environment hold each other; the worlds go before the app's services do.
        del session, mujoco_view
        gc.collect()
        if app is not None:
            app.destroy()


if __name__ == "__main__":
    main()
