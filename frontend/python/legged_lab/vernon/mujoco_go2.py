"""Menagerie's Go2 in MuJoCo with a Vernon locomotion environment's settings, for sim-to-sim checks of a policy trained
on Vernon physics (`sim2sim.py`).

The twin steps the same MJCF at the environment's substep with Vernon's gravity, over the environment's terrain as a
static flex of its triangles (or a plane), and drives each joint by a position servo with the environment's gains, within the effort
limit and DC torque-speed curve of the motor the robot asset gives the joint (`go2.prefab.json`), which MuJoCo has
not: each substep bounds the actuator's force at the joint's speed as Vernon's step does. A `latency` holds the last
target over the substeps Vernon's would (`kernels.Control`). MuJoCo's `implicitfast` integrator linearizes the servo's damping about the step's end as Vernon does;
Vernon also takes the servo's position error at `q + h v`, which MuJoCo does not. Contacts stay as the MJCF authors
them, or with `matched_contacts` as near Vernon's training contacts as MuJoCo's go: the feet at MuJoCo's default
impedance rather than Menagerie's soft `solimp`, and `impratio` 1 rather than Menagerie's 100, whose stiff friction
holds a braced stance that Vernon's lets creep. The feet keep their condim 6: Vernon imports its torsional and
rolling friction, and without the torsional the twin turns a 1 rad/s command 0.18 rad/s faster than Vernon.

States are in the engine's layout: the base's rotation (w, x, y, z) and position, then the joints; its angular and
linear velocities along world axes, then the joints'. MuJoCo's free joint holds (position, rotation) and its angular
velocity along the body's axes.
"""

from __future__ import annotations

import json
from pathlib import Path

import mujoco
import numpy as np
import torch
from engine.physics.template import GRAVITY

from legged_lab.vernon.sensors import Sensing, Truth
from legged_lab.vernon.terrain import Terrain
from legged_lab.vernon.vec_env import BASE_CONFIGS, BASE_DOFS, LocomotionCfg

GO2 = (
    Path(__file__).resolve().parents[4]
    / "assets/builtin/robotics/mjcf/unitree_go2/go2.xml"
)
ROBOTICS = Path(__file__).resolve().parents[4] / "assets/builtin/robotics"
# The robot asset, Layer 2: the prefab the MJCF was imported into, whose actuators name each joint's motor.
PREFAB = ROBOTICS / "go2/go2.prefab.json"
FEET = ("FL", "FR", "RL", "RR")
DEFAULT_SOLIMP = [0.9, 0.95, 0.001, 0.5, 2.0]
# A terrain triangle collides as itself thickened by this radius, which must exceed the deepest a foot sinks
# (Menagerie's soft feet sink up to about 22 mm): a foot past the triangle's midplane is pushed out through its
# underside.
TERRAIN_RADIUS = 0.03


def _rotate(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    w, axis = quaternion[0], quaternion[1:4]
    twice = 2.0 * np.cross(axis, vector)
    return vector + w * twice + np.cross(axis, twice)


def _rotate_inverse(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    return _rotate(quaternion * np.array([1.0, -1.0, -1.0, -1.0]), vector)


def motor_limits(joints: list[str]) -> np.ndarray:
    """Per joint of `joints` the effort limit, DC saturation torque and no-load speed of the motor the robot asset's
    actuator on it drives it with; motors are `*.motor.json` documents under the builtin robotics root."""
    actuators = {
        actuator["joint"]: actuator["motor"]
        for actuator in json.loads(PREFAB.read_text())["actuators"]
    }
    motors = {}
    for path in ROBOTICS.rglob("*.motor.json"):
        motor = json.loads(path.read_text())
        motors[motor["id"]] = motor
    limits = np.zeros((len(joints), 3))
    for k, joint in enumerate(joints):
        motor = motors[actuators[joint]]
        dc = motor["dc"]
        limits[k] = (
            motor["effort_limit"],
            dc["saturation_effort"],
            dc["velocity_limit"],
        )
    return limits


def joint_losses() -> tuple[np.ndarray, np.ndarray]:
    """Per actuated joint, in the MJCF's order, its viscous damping (N m s/rad) and friction loss (N m)."""
    model = mujoco.MjSpec.from_file(str(GO2)).compile()
    return model.dof_damping[BASE_DOFS:].copy(), model.dof_frictionloss[
        BASE_DOFS:
    ].copy()


def _add_terrain(
    spec: mujoco.MjSpec, terrain: Terrain, friction: float
) -> None:
    """The terrain's own triangles as a static flex named `ground`. MuJoCo collides a height field as a union of
    triangular prisms instead: a foot near a cell's edge or diagonal touches a neighbor's side, tilting its normal,
    and a foot sunk as deep as Menagerie's feet sink wedges between two prisms' walls and holds there."""
    heights = terrain.heights.astype(np.float64)
    rows, cols = heights.shape
    cell = terrain.cfg.cell
    y, x = np.meshgrid(
        np.arange(rows) * cell, np.arange(cols) * cell, indexing="ij"
    )
    # Lowered by the radius, the thickened triangles' tops lie on the terrain; its convex edges round by the radius.
    vertices = np.stack([x, y, heights - TERRAIN_RADIUS], axis=-1).reshape(
        -1, 3
    )
    index = np.arange(rows * cols).reshape(rows, cols)
    a, b = index[:-1, :-1], index[:-1, 1:]
    c, d = index[1:, :-1], index[1:, 1:]
    # Vernon's triangles: (row, col), (row, col + 1), (row + 1, col) and (row + 1, col + 1), (row + 1, col),
    # (row, col + 1).
    elements = np.concatenate(
        [
            np.stack([a, b, c], -1).reshape(-1, 3),
            np.stack([d, c, b], -1).reshape(-1, 3),
        ]
    )
    flex = spec.add_flex()
    flex.name = "ground"
    flex.dim = 2
    flex.radius = TERRAIN_RADIUS
    flex.vertbody = ["world"] * len(vertices)
    flex.vert = vertices.ravel().tolist()
    flex.elem = elements.ravel().tolist()
    flex.friction = [friction, 0.005, 0.0001]
    flex.selfcollide = mujoco.mjtFlexSelf.mjFLEXSELF_NONE


def _add_boxes(spec: mujoco.MjSpec, terrain: Terrain, friction: float) -> None:
    """The terrain's static boxes (its stairs) as world box geoms, sharp as Vernon's."""
    for k, (cx, cy, cz, sx, sy, sz) in enumerate(terrain.boxes):
        spec.worldbody.add_geom(
            name=f"stair{k}",
            type=mujoco.mjtGeom.mjGEOM_BOX,
            size=[sx / 2.0, sy / 2.0, sz / 2.0],
            pos=[cx, cy, cz],
            friction=[friction, 0.005, 0.0001],
        )


def _add_scenery(spec: mujoco.MjSpec) -> None:
    """Menagerie's `scene.xml` visuals: a headlight, a directional light, a gradient sky and a checkered ground."""
    spec.visual.headlight.diffuse = [0.6, 0.6, 0.6]
    spec.visual.headlight.ambient = [0.3, 0.3, 0.3]
    spec.visual.headlight.specular = [0.0, 0.0, 0.0]
    spec.visual.rgba.haze = [0.15, 0.25, 0.35, 1.0]
    spec.add_texture(
        name="skybox",
        type=mujoco.mjtTexture.mjTEXTURE_SKYBOX,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_GRADIENT,
        rgb1=[0.3, 0.5, 0.7],
        rgb2=[0.0, 0.0, 0.0],
        width=512,
        height=3072,
    )
    spec.add_texture(
        name="groundplane",
        type=mujoco.mjtTexture.mjTEXTURE_2D,
        builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
        mark=mujoco.mjtMark.mjMARK_EDGE,
        rgb1=[0.2, 0.3, 0.4],
        rgb2=[0.1, 0.2, 0.3],
        markrgb=[0.8, 0.8, 0.8],
        width=300,
        height=300,
    )
    material = spec.add_material(
        name="groundplane",
        texrepeat=[1.0, 1.0],
        texuniform=True,
        reflectance=0.1,
    )
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "groundplane"
    ground = spec.geom("ground")
    if ground is not None:
        ground.material = "groundplane"
    else:
        spec.flex("ground").rgba = [0.2, 0.3, 0.4, 1.0]
    spec.worldbody.add_light(
        pos=[0.0, 0.0, 1.5],
        dir=[0.0, 0.0, -1.0],
        type=mujoco.mjtLightType.mjLIGHT_DIRECTIONAL,
    )


class MujocoGo2:
    def __init__(
        self,
        cfg: LocomotionCfg,
        terrain: Terrain | None,
        friction: float = 1.0,
        matched_contacts: bool = False,
        latency: float = 0.0,
        seed: int = 0,
        scenery: bool = False,
    ) -> None:
        """`scenery` lights the model and gives it a sky and a checkered ground for viewing, as Menagerie's
        `scene.xml` does; it leaves the physics alone."""
        self.cfg = cfg
        h = cfg.dt / cfg.substeps
        # Vernon's substep s acts on the last command while `latency - s h` exceeds h / 2.
        self.delayed_substeps = int(np.ceil(latency / h - 0.5 - 1e-9))
        spec = mujoco.MjSpec.from_file(str(GO2))
        spec.option.timestep = cfg.dt / cfg.substeps
        spec.option.gravity = [0.0, 0.0, -GRAVITY]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        if matched_contacts:
            spec.option.impratio = 1.0
            for name in FEET:
                spec.geom(name).solimp = DEFAULT_SOLIMP
        efforts = motor_limits([actuator.target for actuator in spec.actuators])
        for actuator, (effort, _, _) in zip(
            spec.actuators, efforts, strict=True
        ):
            actuator.gaintype = mujoco.mjtGain.mjGAIN_FIXED
            actuator.gainprm[0] = cfg.kp
            actuator.biastype = mujoco.mjtBias.mjBIAS_AFFINE
            actuator.biasprm[0:3] = [0.0, -cfg.kp, -cfg.kv]
            actuator.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
            actuator.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
            actuator.forcerange = [-effort, effort]
        level = (
            float(terrain.heights.flat[0])
            if terrain is not None and np.ptp(terrain.heights) == 0.0
            else None
        )
        if terrain is None or level is not None:
            spec.worldbody.add_geom(
                name="ground",
                type=mujoco.mjtGeom.mjGEOM_PLANE,
                size=[0.0, 0.0, 0.05],
                pos=[0.0, 0.0, level or 0.0],
                friction=[friction, 0.005, 0.0001],
            )
        else:
            _add_terrain(spec, terrain, friction)
        if terrain is not None:
            _add_boxes(spec, terrain, friction)
        if scenery:
            _add_scenery(spec)
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.joint_names = [
            self.model.joint(self.model.actuator_trnid[a, 0]).name
            for a in range(self.model.nu)
        ]
        addresses = [
            self.model.jnt_qposadr[self.model.actuator_trnid[a, 0]]
            for a in range(self.model.nu)
        ]
        if addresses != list(range(BASE_CONFIGS, BASE_CONFIGS + self.model.nu)):
            raise ValueError(
                "the actuators drive the joints in their coordinates' order"
            )
        self.effort, self.saturation, self.no_load_speed = motor_limits(
            self.joint_names
        ).T
        self._bound_forces()
        self.stance = np.zeros(self.model.nu)
        for k, name in enumerate(self.joint_names):
            for suffix, angle in cfg.stance.items():
                if name.endswith(suffix):
                    self.stance[k] = angle
        self.feet = [self.model.geom(name).id for name in FEET]
        self.base = self.model.body("base").id
        self.base_geoms = {
            g
            for g in range(self.model.ngeom)
            if self.model.geom_bodyid[g] == self.base
        }
        self.actions = np.zeros(self.model.nu)
        self.target = self.data.qpos[7:].copy()
        self.sensing = None
        if cfg.sensors is not None:
            self.sensing = Sensing(
                cfg.sensors,
                1,
                self.model.nu,
                len(self.feet),
                cfg.dt,
                torch.device("cpu"),
                torch.Generator().manual_seed(seed),
            )

    @property
    def num_actions(self) -> int:
        return self.model.nu

    def set_state(self, q: np.ndarray, v: np.ndarray) -> None:
        qpos, qvel = self.data.qpos, self.data.qvel
        qpos[0:3], qpos[3:7], qpos[7:] = q[4:7], q[0:4], q[BASE_CONFIGS:]
        qvel[0:3] = v[3:6]
        qvel[3:6] = _rotate_inverse(q[0:4], v[0:3])
        qvel[6:] = v[BASE_DOFS:]
        self.data.ctrl[:] = q[BASE_CONFIGS:]
        self.target = q[BASE_CONFIGS:].copy()
        self.actions[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        self._bound_forces()
        if self.sensing is not None:
            self.sensing.reset(torch.arange(1), self._truth())

    def state(self) -> tuple[np.ndarray, np.ndarray]:
        qpos, qvel = self.data.qpos, self.data.qvel
        q = np.concatenate([qpos[3:7], qpos[0:3], qpos[7:]])
        v = np.concatenate([_rotate(qpos[3:7], qvel[3:6]), qvel[0:3], qvel[6:]])
        return q, v

    def _ground_contacts(self) -> list[tuple[int, int]]:
        """The ground's contacts, each as its index and the robot's geom in it. The ground is the world body's only
        geom or flex; a flex's side of a contact has no geom (-1)."""

        def ground(geom: int) -> bool:
            return geom < 0 or self.model.geom_bodyid[geom] == 0

        contacts = []
        for k, contact in enumerate(self.data.contact[: self.data.ncon]):
            first, second = int(contact.geom[0]), int(contact.geom[1])
            if ground(first):
                contacts.append((k, second))
            elif ground(second):
                contacts.append((k, first))
        return contacts

    def _foot_forces(self) -> np.ndarray:
        """Per foot the vertical force the ground's contacts push it with."""
        forces = np.zeros(len(self.feet))
        wrench = np.zeros(6)
        for k, geom in self._ground_contacts():
            if geom in self.feet:
                mujoco.mj_contactForce(self.model, self.data, k, wrench)
                # The contact frame's rows are its axes along world axes; the force is in that frame.
                frame = self.data.contact[k].frame.reshape(3, 3)
                forces[self.feet.index(geom)] += abs(frame.T @ wrench[0:3])[2]
        return forces

    def _truth(self) -> Truth:
        q, v = self.state()
        velocities = np.zeros((len(self.feet), 3))
        twist = np.zeros(6)
        for f, foot in enumerate(self.feet):
            mujoco.mj_objectVelocity(
                self.model, self.data, mujoco.mjtObj.mjOBJ_GEOM, foot, twist, 0
            )
            velocities[f] = twist[3:6]

        def tensor(values):
            return torch.tensor(np.asarray(values), dtype=torch.float32)[None]

        return Truth(
            rotation=tensor(q[0:4]),
            angular=tensor(v[0:3]),
            linear=tensor(v[3:6]),
            joint_q=tensor(q[BASE_CONFIGS:]),
            joint_v=tensor(v[BASE_DOFS:]),
            foot_forces=tensor(self._foot_forces()),
            foot_velocities=tensor(velocities),
        )

    def observe(self, commands: np.ndarray) -> np.ndarray:
        """The policy's observation as `VernonVecEnv` makes it: what the sensors read with `cfg.sensors`, else the
        state as it is."""
        qpos, qvel = self.data.qpos, self.data.qvel
        rotation = qpos[3:7]
        if self.sensing is None:
            # A free joint's velocity is its origin's linear velocity along world axes, then its angular velocity
            # along its own.
            read = {
                "lin_vel": _rotate_inverse(rotation, qvel[0:3]),
                "ang_vel": qvel[3:6],
                "gravity": _rotate_inverse(
                    rotation, np.array([0.0, 0.0, -1.0])
                ),
                "joint_q": qpos[7:],
                "joint_v": qvel[6:],
            }
        else:
            read = {
                name: value[0].numpy().astype(np.float64)
                for name, value in self.sensing.read().items()
            }
        lin_vel = [read["lin_vel"] * 2.0] if self.cfg.observe_lin_vel else []
        return np.concatenate(
            lin_vel
            + [
                read["ang_vel"] * 0.25,
                read["gravity"],
                commands * np.array([2.0, 2.0, 0.25]),
                read["joint_q"] - self.stance,
                read["joint_v"] * 0.05,
                self.actions,
            ]
        )

    def _bound_forces(self) -> None:
        """The actuators' force ranges at the joints' speeds: the effort limit, within the DC curve
        `saturation (+-1 - speed / no_load_speed)` (`kernels.motor_drive`)."""
        back = self.data.qvel[6:] / self.no_load_speed
        upper = np.clip(self.saturation * (1.0 - back), 0.0, self.effort)
        lower = np.clip(self.saturation * (-1.0 - back), -self.effort, 0.0)
        self.model.actuator_forcerange[:] = np.stack([lower, upper], axis=1)

    def step(self, actions: np.ndarray) -> None:
        """One environment step: the servos' targets from `actions`, acting after the latency's substeps and held
        over the rest."""
        self.actions[:] = np.clip(actions, -100.0, 100.0)
        previous = self.target.copy()
        self.target[:] = self.stance + self.cfg.action_scale * self.actions
        for substep in range(self.cfg.substeps):
            self.data.ctrl[:] = (
                previous if substep < self.delayed_substeps else self.target
            )
            self._bound_forces()
            mujoco.mj_step(self.model, self.data)
        if self.sensing is not None:
            # mj_step leaves the contacts and velocities of the state before its last substep; a forward pass
            # brings them to the state the sensors read.
            mujoco.mj_forward(self.model, self.data)
            self.sensing.update(self._truth())

    def feet_touching(self) -> np.ndarray:
        """Per foot whether it touches the ground."""
        touching = np.zeros(len(self.feet), dtype=bool)
        for _, geom in self._ground_contacts():
            if geom in self.feet:
                touching[self.feet.index(geom)] = True
        return touching

    def foot_clearance(self, terrain: Terrain | None) -> np.ndarray:
        """Per foot how high its sphere's lowest point is over the ground under its center; without a terrain the
        ground is the plane z = 0."""
        centers = self.data.geom_xpos[self.feet]
        ground = (
            terrain.height_at(centers[:, 0], centers[:, 1])
            if terrain is not None
            else np.zeros(len(self.feet))
        )
        return centers[:, 2] - ground - self.model.geom_size[self.feet, 0]

    def base_touching(self) -> bool:
        return any(
            geom in self.base_geoms for _, geom in self._ground_contacts()
        )

    def torques(self) -> np.ndarray:
        return self.data.actuator_force.copy()
