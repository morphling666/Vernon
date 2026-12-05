"""Menagerie's Unitree Go2, imported from its MJCF by the engine, against MuJoCo stepping the same file: in the air with
contact off, from a perturbed stance under open-loop torques, at MuJoCo's semi-implicit Euler step."""

import json
from pathlib import Path

import numpy as np
import pytest
import torch
from engine import libvcore
from engine.assets.robots import import_robot
from engine.physics.template import GRAVITY

mujoco = pytest.importorskip("mujoco")

BUILTIN_ROOT = Path(__file__).resolve().parents[5] / "assets/builtin"
GO2 = BUILTIN_ROOT / "robotics/mjcf/unitree_go2/go2.xml"
DT = 0.002
LINKS = 13
_COOKED_COUNTER = 0


def _scene(directory: Path, asset_id: str) -> Path:
    rigid = {
        "kind": "rigid",
        "rotation": [[1, 0, 0], [0, 1, 0], [0, 0, 1]],
        "uniform_scale": 0,
        "scale": [0, 0, 0],
        "linear": [[0, 0, 0], [0, 0, 0], [0, 0, 0]],
        "translation": [0, 0, 0],
    }
    instance = {"asset": asset_id, "path": "", "fixed_base": False}
    entity = {
        "id": 4611686018427387921,
        "components": {
            "vernon:Name": {"value": "go2"},
            "vernon:ParentFromLocal": {"parent": 0, "transform": rigid},
            "vernon:PrefabInstance": instance,
        },
    }
    path = directory / "go2.scene.json"
    path.write_text(
        json.dumps(
            {"format": "vernon.scene", "version": 1, "entities": [entity]}
        )
    )
    return path


def _rotate(quaternion: np.ndarray, vector: np.ndarray) -> np.ndarray:
    w, axis = quaternion[0], quaternion[1:4]
    twice = 2.0 * np.cross(axis, vector)
    return vector + w * twice + np.cross(axis, twice)


class _Pair:
    """The engine's and MuJoCo's Go2 from one MJCF, `edit` applied to its text, started in one state."""

    def __init__(self, app, directory: Path, edit=lambda text: text):
        global _COOKED_COUNTER
        _COOKED_COUNTER += 1
        text = edit(GO2.read_text()).replace(
            'meshdir="assets"',
            f'meshdir="{(GO2.parent / "assets").as_posix()}"',
        )
        source = directory / "go2.xml"
        source.write_text(text)
        cooked_root = directory / "cooked"
        asset_id = f"tests/go2_mujoco_{_COOKED_COUNTER}"
        # The edited description is imported into a Layer 2 folder and cooked as the build cooks one.
        layer2 = directory / "layer2"
        import_robot(source, folder=layer2 / "go2", asset_id=asset_id)
        libvcore.cook_asset_roots(
            [str(layer2)], str(cooked_root), [str(BUILTIN_ROOT)]
        )
        # Its motors and physics materials are documents read from their authored root.
        libvcore.mount_asset_root(str(layer2))
        libvcore.mount_asset_root(str(cooked_root))
        self.worlds = libvcore.physics.Worlds(
            app, str(_scene(directory, asset_id)), 1
        )
        self.worlds.hold(DT)
        row = self.worlds.articulations()[0]["row"]

        def view(name: str) -> np.ndarray:
            return torch.from_dlpack(self.worlds.storage(name))[row].numpy()

        self.q, self.v = view("tree_state.q"), view("tree_state.v")
        self.command, self.poses = (
            view("control.command"),
            view("sensors.link_poses"),
        )

        self.model = mujoco.MjModel.from_xml_path(str(source))
        self.model.opt.timestep = DT
        self.model.opt.gravity[:] = (0.0, 0.0, -GRAVITY)
        self.model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.data = mujoco.MjData(self.model)
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        rng = np.random.default_rng(3)
        self.data.qpos[7:] += rng.uniform(-0.2, 0.2, 12)
        self.data.qvel[:] = rng.uniform(-0.5, 0.5, 18)
        self.phase = rng.uniform(0.0, 2.0 * np.pi, 12)

        # MuJoCo's free joint is (position, quaternion) with its angular velocity along the body's axes; the engine's
        # is (quaternion, position) with both velocities along the world's.
        qpos, qvel = self.data.qpos, self.data.qvel
        self.q[0:4], self.q[4:7], self.q[7:19] = qpos[3:7], qpos[0:3], qpos[7:]
        self.v[0:3], self.v[3:6], self.v[6:18] = (
            _rotate(qpos[3:7], qvel[3:6]),
            qvel[0:3],
            qvel[6:],
        )

    def run(self, steps: int) -> dict[str, float]:
        """The largest gaps over `steps` steps in joint positions and velocities and link positions and rotations."""
        worst = dict.fromkeys(("q", "v", "position", "rotation"), 0.0)
        for step in range(steps):
            control = 8.0 * np.sin(2.0 * np.pi * 2.0 * step * DT + self.phase)
            self.data.ctrl[:] = control
            self.command[6:18] = control
            self.worlds.step(1)
            mujoco.mj_step(self.model, self.data)
            # mj_step leaves the body poses of the step's start.
            mujoco.mj_kinematics(self.model, self.data)
            alignment = np.einsum(
                "ij,ij->i",
                self.poses[:LINKS, 3:7],
                self.data.xquat[1 : LINKS + 1],
            )
            gaps = {
                "q": np.abs(self.q[7:19] - self.data.qpos[7:]).max(),
                "v": np.abs(self.v[6:18] - self.data.qvel[6:]).max(),
                "position": np.abs(
                    self.poses[:LINKS, 0:3] - self.data.xpos[1 : LINKS + 1]
                ).max(),
                "rotation": np.abs(np.abs(alignment) - 1.0).max(),
            }
            worst = {key: max(worst[key], float(gaps[key])) for key in worst}
        return worst


def test_go2_without_joint_friction_steps_as_mujoco(app, tmp_path):
    """Damping, armature, the inertias and the torque motors all match: the state agrees to rounding until a knee
    reaches its stop, and the links, whose poses the engine reports in single precision, to that. There the engine's
    speculative limit halts the joint at the stop within the step, while MuJoCo lets it pass and pushes it back."""
    worst = _Pair(
        app,
        tmp_path,
        lambda text: text.replace('frictionloss="0.2"', 'frictionloss="0"'),
    ).run(250)
    assert worst["q"] < 1e-12 and worst["v"] < 1e-10, worst
    assert worst["position"] < 1e-6 and worst["rotation"] < 1e-6, worst


def test_go2_without_damping_takes_joint_friction_as_mujoco(app, tmp_path):
    """Before the undamped legs hit their stops, friction loss sticks and slips as MuJoCo's does."""
    worst = _Pair(
        app, tmp_path, lambda text: text.replace('damping="2"', 'damping="0"')
    ).run(25)
    assert worst["q"] < 1e-12 and worst["v"] < 1e-10, worst


def test_go2_with_damped_friction_stays_near_mujoco(app, tmp_path):
    """MuJoCo solves friction loss against the undamped mass and then integrates damping implicitly, so a joint it
    holds still drifts; the engine solves friction against the damped step, which holds it. The legs part by under
    3 mrad over half a second."""
    worst = _Pair(app, tmp_path).run(250)
    assert worst["q"] < 3e-3 and worst["v"] < 0.2, worst
