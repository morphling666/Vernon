"""Legged robots on flat ground tracking velocity commands, as an rsl_rl `VecEnv`.

Each environment is one world of a Vernon scene batch (`libvcore.physics.Worlds`): the scene spawns once per world
what it simulates, one robot, and once for all of them the rest, its ground. The engine holds the worlds in the
storages of its step, and the environment reads observations from and writes actions into the robots' tree rows
through torch views of the same memory (DLPack), so a step copies nothing between the simulator and torch. On CUDA the
step is cooked for the batch when the environment starts (`training_tier`), with `substeps` substeps of `dt` sharing
one broadphase; on the CPU the engine's linked steps take one substep, so an environment step is `substeps` steps of
`dt / substeps`. The engine's CUDA stream orders with torch's default stream, so neither waits on the host for the
other.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import torch
from engine import libvcore
from engine.physics import training_tier
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    MAT_FRICTION,
    JointType,
    MotorControl,
)
from rsl_rl.env import VecEnv
from tensordict import TensorDict

# A floating base's configuration is its rotation (w, x, y, z) then its position; its velocity is the angular velocity,
# then the linear velocity of its origin, both along world axes. The joints follow, one coordinate each.
BASE_CONFIGS = 7
BASE_DOFS = 6
# A link inertia row's rotational inertia about its center (`template.INERTIA_FIELDS`), after its mass and center.
INERTIA_ROTATIONAL = slice(4, 10)
SCENES = (
    Path(__file__).resolve().parents[4]
    / "assets"
    / "builtin"
    / "robotics"
    / "scenes"
)


@dataclass
class RewardScales:
    track_lin_vel_xy: float = 1.0
    track_ang_vel_z: float = 0.5
    lin_vel_z: float = -2.0
    ang_vel_xy: float = -0.05
    orientation: float = -1.0
    joint_acc: float = -2.5e-7
    action_rate: float = -0.01
    collision: float = -1.0
    termination: float = -10.0


@dataclass(frozen=True)
class RandomizationCfg:
    """Per-world physics drawn uniformly once the worlds are held, as legged_gym's domain randomization: the sliding
    friction of the robot's shapes, which a contact combines with the ground's by their materials' modes (by default
    their average), and a mass added at the base's center of mass, its rotational inertia scaled in proportion. None
    keeps the scene's values."""

    friction: tuple[float, float] | None = (0.5, 1.25)
    added_base_mass: tuple[float, float] | None = (-0.2, 0.3)


@dataclass
class LocomotionCfg:
    """A scene holding one robot on its ground, the robot's standing pose and its training task. `stance` gives each
    actuated joint's default angle by joint name suffix; actions are offsets from it, scaled by `action_scale`."""

    scene: Path
    stance: dict[str, float]
    base_height: float
    num_envs: int = 4096
    dt: float = 0.02
    substeps: int = 4
    kp: float = 20.0
    kv: float = 0.5
    action_scale: float = 0.25
    episode_seconds: float = 20.0
    command_seconds: float = 10.0
    lin_vel_x: tuple[float, float] = (-0.6, 0.6)
    lin_vel_y: tuple[float, float] = (-0.4, 0.4)
    ang_vel_z: tuple[float, float] = (-1.0, 1.0)
    tracking_sigma: float = 0.25
    # Links whose ground contact ends an episode, and links whose contact is penalized, by name suffix.
    terminate_on: tuple[str, ...] = ("body",)
    penalize_on: tuple[str, ...] = ("upper_leg", "hip")
    rewards: RewardScales = field(default_factory=RewardScales)
    randomization: RandomizationCfg = field(default_factory=RandomizationCfg)
    seed: int = 0


def _rotate_inverse(
    quaternion: torch.Tensor, vector: torch.Tensor
) -> torch.Tensor:
    """`vector` along world axes expressed along the axes of the rotation `quaternion` (w, x, y, z)."""
    w = quaternion[:, 0:1]
    axis = quaternion[:, 1:4]
    twice = 2.0 * torch.cross(axis, vector, dim=1)
    return vector - w * twice + torch.cross(axis, twice, dim=1)


def _hold(
    cfg: LocomotionCfg, device: torch.device
) -> tuple[libvcore.physics.Worlds, int]:
    """The scene's worlds held on `device`, and the engine steps an environment step takes."""
    worlds = libvcore.physics.Worlds(str(cfg.scene), cfg.num_envs, device.type)
    if device.type == "cpu":
        worlds.hold(cfg.dt / cfg.substeps)
        return worlds, cfg.substeps
    measured = worlds.measure()
    measured["articulation_lanes"] = tuple(measured["articulation_lanes"])
    tier = training_tier.tier_for(
        training_tier.Measured(**measured), cfg.substeps
    )
    mount, tier_file = training_tier.cook(tier, device.type)
    worlds.mount(str(mount))
    worlds.use_tiers(str(tier_file))
    worlds.hold(cfg.dt)
    return worlds, 1


class VernonVecEnv(VecEnv):
    def __init__(self, cfg: LocomotionCfg, device: str = "cuda") -> None:
        self.cfg = cfg
        self.device = torch.device(device)
        self.num_envs = n = cfg.num_envs
        self.generator = torch.Generator(device=self.device).manual_seed(
            cfg.seed
        )
        self.worlds, self.engine_steps = _hold(cfg, self.device)

        robots = sorted(
            self.worlds.articulations(), key=lambda robot: robot["world"]
        )
        if [robot["world"] for robot in robots] != list(range(n)):
            raise ValueError("each world holds one robot")
        robot = robots[0]
        rows = [entry["row"] for entry in robots]
        if rows != list(range(rows[0], rows[0] + n)) or any(
            (entry["configs"], entry["dofs"])
            != (robot["configs"], robot["dofs"])
            for entry in robots
        ):
            raise AssertionError(
                "the worlds' robots are consecutive rows of one robot"
            )
        links = robot["links"]
        if links[0]["type"] != JointType.FREE:
            raise ValueError(
                "a locomotion robot's first link is its floating base"
            )
        self.link_names = [link["name"] for link in links]
        configs, dofs = robot["configs"], robot["dofs"]
        self.joints = np.array(
            [link["dof"] for link in links if link["actuated"]]
        )
        if not np.array_equal(self.joints, np.arange(BASE_DOFS, dofs)):
            raise ValueError(
                "every joint below the base is actuated, one dof each, in dof order"
            )
        self.num_actions = self.joints.size

        def view(name: str) -> torch.Tensor:
            return torch.from_dlpack(self.worlds.storage(name))[
                rows[0] : rows[0] + n
            ]

        actuators = view("parameters.actuators")[:, BASE_DOFS:dofs]
        actuators[..., ACT_CONTROL] = float(MotorControl.POSITION)
        actuators[..., ACT_KP] = cfg.kp
        actuators[..., ACT_KV] = cfg.kv
        # The rows' storages hold the class's widest robot; the views keep this robot's entries.
        self.q = view("tree_state.q")[:, :configs]
        self.v = view("tree_state.v")[:, :dofs]
        self.command_storage = view("control.command")[:, :dofs]
        self.contact_forces = view("sensors.contact_forces")[:, : len(links)]
        self._randomize(
            [robot["links"][0]["body"] for robot in robots],
            view("parameters.inertia")[:, 0],
        )

        stance = np.zeros(self.num_actions)
        for link in links[1:]:
            for suffix, angle in cfg.stance.items():
                if link["joint"].endswith(suffix):
                    stance[link["dof"] - BASE_DOFS] = angle
        self.stance = torch.tensor(
            stance, dtype=self.q.dtype, device=self.device
        )
        rest = self.q[0].clone()
        rest[0:4] = torch.tensor((1.0, 0.0, 0.0, 0.0))
        rest[4:7] = torch.tensor((0.0, 0.0, cfg.base_height))
        rest[BASE_CONFIGS:] = self.stance
        self.rest_q = rest

        def matching(suffixes):
            return torch.tensor(
                [
                    i
                    for i, name in enumerate(self.link_names)
                    if name.endswith(suffixes)
                ],
                device=self.device,
            )

        self.terminal_links = matching(cfg.terminate_on)
        self.penalized_links = matching(cfg.penalize_on)

        self.max_episode_length = int(round(cfg.episode_seconds / cfg.dt))
        self.command_steps = int(round(cfg.command_seconds / cfg.dt))
        self.episode_length_buf = torch.zeros(
            n, dtype=torch.long, device=self.device
        )
        self.commands = torch.zeros(n, 3, device=self.device)
        self.actions = torch.zeros(n, self.num_actions, device=self.device)
        self.last_actions = torch.zeros_like(self.actions)
        self.last_joint_v = torch.zeros(n, self.num_actions, device=self.device)
        self.episode_sums: dict[str, torch.Tensor] = {
            name: torch.zeros(n, device=self.device)
            for name in vars(cfg.rewards)
        }
        self.reset_worlds(torch.arange(n, device=self.device))
        self._observe()

    # ---- episodes ----------------------------------------------------------------------------------------------------

    def _uniform(self, count: int, bounds: tuple[float, float]) -> torch.Tensor:
        low, high = bounds
        return low + (high - low) * torch.rand(
            count, device=self.device, generator=self.generator
        )

    def _randomize(
        self, base_bodies: list[int], base_inertia: torch.Tensor
    ) -> None:
        """Draws `cfg.randomization` per world into the held storages; `base_inertia` is the bases' link inertia rows,
        in world order as `base_bodies`, their body rows."""
        cfg = self.cfg.randomization
        n = self.num_envs
        self.friction = self.added_base_mass = None
        if cfg.friction is not None:
            self.friction = self._uniform(n, cfg.friction)

            def storage(name: str) -> torch.Tensor:
                return torch.from_dlpack(self.worlds.storage(name))

            shape_world = storage("shapes.world").long()
            robot = (storage("shapes.active") != 0) & (
                storage("shapes.body") >= 0
            )
            robot &= (shape_world >= 0) & (shape_world < n)
            # The engine gives each world's shapes material rows of their own, so a world's rows are only its.
            rows = storage("shapes.material")[robot].long()
            materials = storage("materials")
            materials[rows, MAT_FRICTION] = self.friction[
                shape_world[robot]
            ].to(materials.dtype)
        if cfg.added_base_mass is not None:
            self.added_base_mass = self._uniform(n, cfg.added_base_mass)
            mass = base_inertia[:, 0]
            scale = ((mass + self.added_base_mass) / mass).to(
                base_inertia.dtype
            )
            # A link's inertia is both its row's (the articulation's dynamics) and its body row's (contact and sleep).
            body_inertia = torch.from_dlpack(
                self.worlds.storage("model.inertia")
            )
            bodies = torch.tensor(base_bodies, device=self.device)
            for inertia, at in (
                (base_inertia, slice(None)),
                (body_inertia, bodies),
            ):
                inertia[at, 0] *= scale
                inertia[at, INERTIA_ROTATIONAL] *= scale[:, None]

    def resample_commands(self, ids: torch.Tensor) -> None:
        count = ids.numel()
        if count == 0:
            return
        self.commands[ids, 0] = self._uniform(count, self.cfg.lin_vel_x)
        self.commands[ids, 1] = self._uniform(count, self.cfg.lin_vel_y)
        self.commands[ids, 2] = self._uniform(count, self.cfg.ang_vel_z)

    def reset_worlds(self, ids: torch.Tensor) -> None:
        count = ids.numel()
        if count == 0:
            return
        q = self.rest_q.expand(count, -1).clone()
        jitter = (
            torch.rand(
                count,
                self.num_actions,
                device=self.device,
                generator=self.generator,
            )
            - 0.5
        )
        q[:, BASE_CONFIGS:] += 0.2 * jitter.to(q.dtype)
        self.q[ids] = q
        self.v[ids] = 0.0
        self.command_storage[ids] = 0.0
        self.command_storage[ids, BASE_DOFS:] = q[:, BASE_CONFIGS:]
        self.actions[ids] = 0.0
        self.last_actions[ids] = 0.0
        self.last_joint_v[ids] = 0.0
        self.episode_length_buf[ids] = 0
        self.resample_commands(ids)

    # ---- the VecEnv --------------------------------------------------------------------------------------------------

    def _observe(self) -> None:
        q, v = self.q.float(), self.v.float()
        rotation = q[:, 0:4]
        down = torch.zeros(self.num_envs, 3, device=self.device)
        down[:, 2] = -1.0
        self.gravity_b = _rotate_inverse(rotation, down)
        self.ang_vel_b = _rotate_inverse(rotation, v[:, 0:3])
        self.lin_vel_b = _rotate_inverse(rotation, v[:, 3:6])
        self.joint_q = q[:, BASE_CONFIGS:] - self.stance.float()
        self.joint_v = v[:, BASE_DOFS:]
        policy = torch.cat(
            (
                self.ang_vel_b * 0.25,
                self.gravity_b,
                self.commands
                * torch.tensor((2.0, 2.0, 0.25), device=self.device),
                self.joint_q,
                self.joint_v * 0.05,
                self.actions,
            ),
            dim=1,
        )
        critic = torch.cat((self.lin_vel_b * 2.0, policy), dim=1)
        self.observations = TensorDict(
            {"policy": policy, "critic": critic}, batch_size=[self.num_envs]
        )

    def get_observations(self) -> TensorDict:
        return self.observations

    def reset(self) -> TensorDict:
        self.reset_worlds(torch.arange(self.num_envs, device=self.device))
        self._observe()
        return self.observations

    def _rewards(self, terminated: torch.Tensor) -> torch.Tensor:
        cfg = self.cfg
        scales = cfg.rewards
        forces = self.contact_forces.norm(dim=2)
        terms = {
            "track_lin_vel_xy": torch.exp(
                -((self.commands[:, 0:2] - self.lin_vel_b[:, 0:2]) ** 2).sum(
                    dim=1
                )
                / cfg.tracking_sigma
            ),
            "track_ang_vel_z": torch.exp(
                -((self.commands[:, 2] - self.ang_vel_b[:, 2]) ** 2)
                / cfg.tracking_sigma
            ),
            "lin_vel_z": self.lin_vel_b[:, 2] ** 2,
            "ang_vel_xy": (self.ang_vel_b[:, 0:2] ** 2).sum(dim=1),
            "orientation": (self.gravity_b[:, 0:2] ** 2).sum(dim=1),
            "joint_acc": (
                ((self.joint_v - self.last_joint_v) / cfg.dt) ** 2
            ).sum(dim=1),
            "action_rate": ((self.actions - self.last_actions) ** 2).sum(dim=1),
            "collision": (forces[:, self.penalized_links] > 0.1)
            .float()
            .sum(dim=1),
            "termination": terminated.float(),
        }
        total = torch.zeros(self.num_envs, device=self.device)
        for name, value in terms.items():
            # The termination penalty is per episode; the rest accrue per second.
            weighted = (
                value
                * getattr(scales, name)
                * (1.0 if name == "termination" else cfg.dt)
            )
            self.episode_sums[name] += weighted
            total += weighted
        return total

    def step(
        self, actions: torch.Tensor
    ) -> tuple[TensorDict, torch.Tensor, torch.Tensor, dict]:
        self.last_actions.copy_(self.actions)
        self.last_joint_v.copy_(self.v[:, BASE_DOFS:])
        self.actions.copy_(actions.clamp(-100.0, 100.0))
        self.command_storage[:, BASE_DOFS:] = (
            self.stance + self.cfg.action_scale * self.actions
        )
        self.worlds.step(self.engine_steps)
        self.episode_length_buf += 1

        self._observe()
        forces = self.contact_forces.norm(dim=2)
        terminated = (forces[:, self.terminal_links] > 1.0).any(dim=1) | (
            self.gravity_b[:, 2] > -0.3
        )
        terminated |= ~torch.isfinite(self.q).all(dim=1)
        time_outs = self.episode_length_buf >= self.max_episode_length
        rewards = self._rewards(terminated)
        dones = terminated | time_outs

        extras: dict = {"time_outs": time_outs, "log": {}}
        done_ids = dones.nonzero(as_tuple=False).flatten()
        if done_ids.numel() > 0:
            seconds = self.episode_length_buf[done_ids].float() * self.cfg.dt
            for name, sums in self.episode_sums.items():
                extras["log"][f"Episode_Reward/{name}"] = (
                    sums[done_ids] / seconds.clamp(min=self.cfg.dt)
                ).mean()
                sums[done_ids] = 0.0
            extras["log"]["Episode/length_s"] = seconds.mean()
            extras["log"]["Episode/terminated"] = (
                terminated[done_ids].float().mean()
            )
            self.reset_worlds(done_ids)
            self._observe()
        resample = (
            (self.episode_length_buf % self.command_steps == 0)
            .nonzero(as_tuple=False)
            .flatten()
        )
        self.resample_commands(resample)
        return self.observations, rewards, dones.long(), extras
