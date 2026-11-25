"""Menagerie's Go2 in MuJoCo with a Vernon locomotion environment's settings, for sim-to-sim checks of a policy trained
on Vernon physics (`sim2sim.py`).

The twin steps the same MJCF at the environment's substep with Vernon's gravity, over the environment's terrain as a
height field (or a plane), and drives each joint by a position servo with the environment's gains and the motor's
effort limit. MuJoCo's `implicitfast` integrator linearizes the servo's damping about the step's end as Vernon does;
Vernon also takes the servo's position error at `q + h v`, which MuJoCo does not. Contacts stay as the MJCF authors
them, or with `matched_contacts` as near Vernon's training contacts as MuJoCo's go: the feet at MuJoCo's default
impedance rather than Menagerie's soft `solimp`, sliding friction only (condim 3, a training tier's cone), and
`impratio` 1 rather than Menagerie's 100, whose stiff friction holds a braced stance that Vernon's lets creep.

States are in the engine's layout: the base's rotation (w, x, y, z) and position, then the joints; its angular and
linear velocities along world axes, then the joints'. MuJoCo's free joint holds (position, rotation) and its angular
velocity along the body's axes.
"""

from __future__ import annotations

from pathlib import Path

import mujoco
import numpy as np
from engine.physics.template import GRAVITY

from legged_lab.vernon.terrain import Terrain
from legged_lab.vernon.vec_env import BASE_CONFIGS, BASE_DOFS, LocomotionCfg

GO2 = (
    Path(__file__).resolve().parents[4]
    / "assets/builtin/robotics/mjcf/unitree_go2/go2.xml"
)
FEET = ("FL", "FR", "RL", "RR")
DEFAULT_SOLIMP = [0.9, 0.95, 0.001, 0.5, 2.0]
# A height field needs a thickness below its lowest point.
HFIELD_BASE = 0.5


def _rotate(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    w, axis = quaternion[0], quaternion[1:4]
    twice = 2.0 * np.cross(axis, vector)
    return vector + w * twice + np.cross(axis, twice)


def _rotate_inverse(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    return _rotate(quaternion * np.array([1.0, -1.0, -1.0, -1.0]), vector)


class MujocoGo2:
    def __init__(
        self,
        cfg: LocomotionCfg,
        terrain: Terrain | None,
        friction: float = 1.0,
        matched_contacts: bool = False,
    ) -> None:
        self.cfg = cfg
        spec = mujoco.MjSpec.from_file(str(GO2))
        spec.option.timestep = cfg.dt / cfg.substeps
        spec.option.gravity = [0.0, 0.0, -GRAVITY]
        spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        if matched_contacts:
            spec.option.impratio = 1.0
            for name in FEET:
                foot = spec.geom(name)
                foot.solimp = DEFAULT_SOLIMP
                foot.condim = 3
        for actuator in spec.actuators:
            # The MJCF bounds its torque motors' torques by their control ranges (`mjcf_assets.cpp`).
            effort = float(actuator.ctrlrange[1])
            actuator.gaintype = mujoco.mjtGain.mjGAIN_FIXED
            actuator.gainprm[0] = cfg.kp
            actuator.biastype = mujoco.mjtBias.mjBIAS_AFFINE
            actuator.biasprm[0:3] = [0.0, -cfg.kp, -cfg.kv]
            actuator.ctrllimited = mujoco.mjtLimited.mjLIMITED_FALSE
            actuator.forcelimited = mujoco.mjtLimited.mjLIMITED_TRUE
            actuator.forcerange = [-effort, effort]
        if terrain is None:
            spec.worldbody.add_geom(
                name="ground",
                type=mujoco.mjtGeom.mjGEOM_PLANE,
                size=[0.0, 0.0, 0.05],
                friction=[friction, 0.005, 0.0001],
            )
        else:
            # MuJoCo splits a height field's cell along the diagonal from (row, col) to (row + 1, col + 1), Vernon
            # along the other one; the field turned a quarter about z, its rows along -x and its columns along y,
            # splits along Vernon's diagonals, so both collide with the same triangles.
            heights = terrain.heights.astype(np.float64).T[::-1]
            low, high = float(heights.min()), float(heights.max())
            rise = max(high - low, 1e-6)
            sx, sy = terrain.size
            spec.add_hfield(
                name="terrain",
                size=[sy / 2.0, sx / 2.0, rise, HFIELD_BASE],
                nrow=heights.shape[0],
                ncol=heights.shape[1],
                userdata=((heights - low) / rise).ravel().tolist(),
            )
            cx, cy, _ = terrain.center
            spec.worldbody.add_geom(
                name="ground",
                type=mujoco.mjtGeom.mjGEOM_HFIELD,
                hfieldname="terrain",
                pos=[cx, cy, low],
                quat=[np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)],
                friction=[friction, 0.005, 0.0001],
            )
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
        self.stance = np.zeros(self.model.nu)
        for k, name in enumerate(self.joint_names):
            for suffix, angle in cfg.stance.items():
                if name.endswith(suffix):
                    self.stance[k] = angle
        self.feet = [self.model.geom(name).id for name in FEET]
        self.ground = self.model.geom("ground").id
        self.base = self.model.body("base").id
        self.actions = np.zeros(self.model.nu)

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
        self.actions[:] = 0.0
        mujoco.mj_forward(self.model, self.data)

    def state(self) -> tuple[np.ndarray, np.ndarray]:
        qpos, qvel = self.data.qpos, self.data.qvel
        q = np.concatenate([qpos[3:7], qpos[0:3], qpos[7:]])
        v = np.concatenate([_rotate(qpos[3:7], qvel[3:6]), qvel[0:3], qvel[6:]])
        return q, v

    def observe(self, commands: np.ndarray) -> np.ndarray:
        """The policy's observation as `VernonVecEnv` makes it, without noise."""
        qpos, qvel = self.data.qpos, self.data.qvel
        rotation = qpos[3:7]
        # A free joint's velocity is its origin's linear velocity along world axes, then its angular velocity along
        # its own.
        lin_vel = (
            [_rotate_inverse(rotation, qvel[0:3]) * 2.0]
            if self.cfg.observe_lin_vel
            else []
        )
        return np.concatenate(
            lin_vel
            + [
                qvel[3:6] * 0.25,
                _rotate_inverse(rotation, np.array([0.0, 0.0, -1.0])),
                commands * np.array([2.0, 2.0, 0.25]),
                qpos[7:] - self.stance,
                qvel[6:] * 0.05,
                self.actions,
            ]
        )

    def step(self, actions: np.ndarray) -> None:
        """One environment step: the servos' targets from `actions`, held over the environment's substeps."""
        self.actions[:] = np.clip(actions, -100.0, 100.0)
        self.data.ctrl[:] = self.stance + self.cfg.action_scale * self.actions
        for _ in range(self.cfg.substeps):
            mujoco.mj_step(self.model, self.data)

    def feet_touching(self) -> np.ndarray:
        """Per foot whether it touches the ground."""
        touching = np.zeros(len(self.feet), dtype=bool)
        for contact in self.data.contact[: self.data.ncon]:
            pair = {int(contact.geom1), int(contact.geom2)}
            if self.ground in pair:
                for k, foot in enumerate(self.feet):
                    touching[k] |= foot in pair
        return touching

    def base_touching(self) -> bool:
        base_geoms = {
            g
            for g in range(self.model.ngeom)
            if self.model.geom_bodyid[g] == self.base
        }
        return any(
            {int(c.geom1), int(c.geom2)} & base_geoms
            and self.ground in (c.geom1, c.geom2)
            for c in self.data.contact[: self.data.ncon]
        )

    def torques(self) -> np.ndarray:
        return self.data.actuator_force.copy()
