"""Legged robots on flat ground tracking velocity commands, as an rsl_rl `VecEnv`.

Each environment is one world of a Vernon physics scene, holding one robot on its own plane, and each environment
step is one contact step (`islands.ContactStep`) of the scene's `dt`. The robots are the scene's articulation rows,
row `i` in world `i`. On CUDA the policy reads observations from and writes actions into the rows' storages through
torch views of the same memory (DLPack), so a step copies nothing between the simulator and torch. Torch runs on the
legacy default stream, which orders after the step's launches and before the next without a host wait.
"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field

import numpy as np
import torch
import vernon_dsl as vd
from engine.physics.bodies import Scene
from engine.physics.islands import ContactStep
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    MotorControl,
    WorldTemplate,
)
from engine.physics.tree_rows import CLASS_LANES
from rsl_rl.env import VecEnv
from tensordict import TensorDict

# A floating base's configuration is its rotation (w, x, y, z) then its position; its velocity is the angular velocity,
# then the linear velocity of its origin, both along world axes. The joints follow, one coordinate each.
BASE_CONFIGS = 7
BASE_DOFS = 6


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


@dataclass
class LocomotionCfg:
    """A robot template, its standing pose and its training task. `stance` gives each actuated joint's default angle
    by joint name; actions are offsets from it, scaled by `action_scale`."""

    template: Callable[[], WorldTemplate]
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
    seed: int = 0


def _rotate_inverse(
    quaternion: torch.Tensor, vector: torch.Tensor
) -> torch.Tensor:
    """`vector` along world axes expressed along the axes of the rotation `quaternion` (w, x, y, z)."""
    w = quaternion[:, 0:1]
    axis = quaternion[:, 1:4]
    twice = 2.0 * torch.cross(axis, vector, dim=1)
    return vector - w * twice + torch.cross(axis, twice, dim=1)


class VernonVecEnv(VecEnv):
    def __init__(self, cfg: LocomotionCfg, device: str = "cuda") -> None:
        self.cfg = cfg
        self.device = torch.device(device)
        self.num_envs = cfg.num_envs
        self.shared = self.device.type == "cuda"
        vd.init(arch=vd.cuda if self.shared else vd.cpu)
        self.generator = torch.Generator(device=self.device).manual_seed(
            cfg.seed
        )

        template = cfg.template()
        self.template = template
        self.link_names = [link.name for link in template.links]
        if template.links[0].parent != -1 or template.dof_count < BASE_DOFS:
            raise ValueError(
                "a locomotion robot's first link is its floating base"
            )
        n = cfg.num_envs
        widest = max(template.link_count, template.dof_count)
        lanes = next(lane for lane in CLASS_LANES if lane >= widest)
        # A robot's link shapes pair with its plane alone; they exclude each other (`bodies.LINK_GROUP`).
        self.scene = Scene(
            n,
            real=vd.f32,
            capacity=max(template.link_count, len(template.shapes) + 1) * n,
            pair_capacity=len(template.shapes) * n,
            articulation_classes=((lanes, n),),
        )
        for world in range(n):
            self.scene.attach_plane(world)
            if self.scene.add_articulation(template, world).slot != world:
                raise AssertionError("world i's robot is articulation row i")
        self.rows = self.scene.articulations
        dofs = template.dof_count
        actuators = self.rows.parameters.actuators.to_numpy()
        actuated = actuators[0, :dofs, ACT_CONTROL] != MotorControl.NONE
        actuators[:, :dofs, ACT_CONTROL][:, actuated] = MotorControl.POSITION
        actuators[:, :dofs, ACT_KP][:, actuated] = cfg.kp
        actuators[:, :dofs, ACT_KV][:, actuated] = cfg.kv
        self.rows.parameters.actuators.copy_from_numpy(
            np.ascontiguousarray(actuators, dtype=np.float32)
        )
        self.joints = np.flatnonzero(actuated)
        if not np.array_equal(
            self.joints, np.arange(BASE_DOFS, template.dof_count)
        ):
            raise ValueError(
                "every joint below the base is actuated, one dof each, in dof order"
            )
        self.num_actions = self.joints.size

        stance = np.zeros(self.num_actions)
        for index, link in enumerate(template.links[1:], start=1):
            for suffix, angle in cfg.stance.items():
                if link.joint_name.endswith(suffix):
                    stance[int(template.dof_starts[index]) - BASE_DOFS] = angle
        self.stance = torch.tensor(
            stance, dtype=torch.float32, device=self.device
        )
        rest = (
            self.rows.state.q.to_numpy()[0, : template.config_count]
            .astype(np.float32)
            .copy()
        )
        rest[0:4] = (1.0, 0.0, 0.0, 0.0)
        rest[4:7] = (0.0, 0.0, cfg.base_height)
        rest[BASE_CONFIGS:] = stance
        self.rest_q = torch.tensor(rest, device=self.device)

        def links(suffixes):
            return torch.tensor(
                [
                    i
                    for i, name in enumerate(self.link_names)
                    if name.endswith(suffixes)
                ],
                device=self.device,
            )

        self.terminal_links = links(cfg.terminate_on)
        self.penalized_links = links(cfg.penalize_on)

        self.scene.write_settings(cfg.dt, cfg.substeps)
        self.step_module = ContactStep.for_scene(self.scene, cfg.substeps)
        self.arguments = self.scene.step_arguments()
        # The rows' storages hold the class's widest robot; the views keep this robot's entries.
        self._shared = {
            "q": self._view(self.rows.state.q),
            "v": self._view(self.rows.state.v),
            "command": self._view(self.rows.control.command),
            "contact_forces": self._view(self.rows.sensors.contact_forces),
        }
        self.q = self._shared["q"][:, : template.config_count]
        self.v = self._shared["v"][:, :dofs]
        self.command_storage = self._shared["command"][:, :dofs]
        self.contact_forces = self._shared["contact_forces"][
            :, : template.link_count
        ]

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

    # ---- storages ----------------------------------------------------------------------------------------------------

    def _view(self, storage) -> torch.Tensor:
        """A torch tensor over `storage`: the storage's own memory on CUDA, a copy that `_upload` and `_download`
        keep in step on the CPU."""
        if self.shared:
            return torch.from_dlpack(storage)
        return torch.from_numpy(storage.to_numpy().copy())

    def _upload(self) -> None:
        if not self.shared:
            self.rows.state.q.copy_from_numpy(self._shared["q"].numpy())
            self.rows.state.v.copy_from_numpy(self._shared["v"].numpy())
            self.rows.control.command.copy_from_numpy(
                self._shared["command"].numpy()
            )

    def _download(self) -> None:
        if not self.shared:
            for name, storage in (
                ("q", self.rows.state.q),
                ("v", self.rows.state.v),
                ("contact_forces", self.rows.sensors.contact_forces),
            ):
                self._shared[name].copy_(torch.from_numpy(storage.to_numpy()))

    # ---- episodes ----------------------------------------------------------------------------------------------------

    def _uniform(self, count: int, bounds: tuple[float, float]) -> torch.Tensor:
        low, high = bounds
        return low + (high - low) * torch.rand(
            count, device=self.device, generator=self.generator
        )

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
        q[:, BASE_CONFIGS:] += 0.2 * jitter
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
        q, v = self.q, self.v
        rotation = q[:, 0:4]
        down = torch.zeros(self.num_envs, 3, device=self.device)
        down[:, 2] = -1.0
        self.gravity_b = _rotate_inverse(rotation, down)
        self.ang_vel_b = _rotate_inverse(rotation, v[:, 0:3])
        self.lin_vel_b = _rotate_inverse(rotation, v[:, 3:6])
        self.joint_q = q[:, BASE_CONFIGS:] - self.stance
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
        self._upload()
        self.step_module(*self.arguments)
        self._download()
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
