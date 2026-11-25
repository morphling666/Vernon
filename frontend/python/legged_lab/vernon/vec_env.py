"""Legged robots tracking velocity commands over flat ground or a curriculum of terrain, as an rsl_rl `VecEnv`.

Each environment is one world of a Vernon scene batch (`libvcore.physics.Worlds`): the scene spawns once per world
what it simulates, one robot, and once for all of them the rest, its ground. A generated terrain (`terrain.py`) is
one more static heightmap all worlds share; the robots of different worlds stand on its tiles together without
meeting. The engine holds the worlds in the storages of its step, and the environment reads observations from and
writes actions into the robots' tree rows through torch views of the same memory (DLPack), so a step copies nothing
between the simulator and torch. On CUDA the step is cooked for the batch when the environment starts
(`training_tier`), with `substeps` substeps of `dt` sharing one broadphase; on the CPU the engine's linked steps take
one substep, so an environment step is `substeps` steps of `dt / substeps`. The engine's CUDA stream orders with
torch's default stream, so neither waits on the host for the other.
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
    ACT_EFFORT,
    ACT_GEAR,
    ACT_KP,
    ACT_KV,
    DOF_LIMITED,
    DOF_LOWER,
    DOF_UPPER,
    MAT_DISSIPATION,
    MAT_FRICTION,
    MAT_STIFFNESS,
    JointType,
    MotorControl,
    ShapeKind,
)
from rsl_rl.env import VecEnv
from tensordict import TensorDict

from legged_lab.vernon.terrain import TerrainCfg, generate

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
# A link touches the ground when the vertical force on it exceeds this (N).
CONTACT_FORCE = 1.0
# How near a terrain's edge a base may come (m).
EDGE = 0.5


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
    # legged_gym's: a foot's swing longer than `LocomotionCfg.air_time` is rewarded when it lands, while commanded to
    # move; the motors' torques; the joints' excursions past the soft fraction `LocomotionCfg.soft_limits` of their
    # ranges.
    feet_air_time: float = 0.0
    torques: float = 0.0
    joint_limits: float = 0.0


@dataclass(frozen=True)
class RandomizationCfg:
    """Per-world physics drawn uniformly once the worlds are held, as legged_gym's domain randomization: the sliding
    friction of the robot's shapes, which a contact combines with the ground's by their materials' modes and
    priorities, a mass added at the base's center of mass, its rotational inertia scaled in proportion, a scale of
    each joint's position gains, and the stiffness (N/m) of the feet's spheres' contacts, drawn log-uniformly and damped
    critically under the robot's weight shared by its feet: from soft rubber to as stiff as the step resolves, where
    the contact turns near-rigid. Every `push_seconds` each base is pushed to a horizontal velocity of up to
    `push_speed` in each axis. None keeps the scene's values and pushes nothing."""

    friction: tuple[float, float] | None = (0.5, 1.25)
    added_base_mass: tuple[float, float] | None = (-0.2, 0.3)
    gain_scale: tuple[float, float] | None = None
    foot_stiffness: tuple[float, float] | None = None
    push_seconds: float | None = None
    push_speed: float = 1.0


@dataclass(frozen=True)
class NoiseCfg:
    """The amplitudes of uniform noise added to the policy's observations, in the observed units before scaling; the
    critic observes the state as it is."""

    lin_vel: float = 0.1
    ang_vel: float = 0.2
    gravity: float = 0.05
    joint_q: float = 0.01
    joint_v: float = 1.5
    heights: float = 0.1


@dataclass(frozen=True)
class ScanCfg:
    """A grid of height rays about link `link`, turned by its heading, cast down from `start` above it: the ground's
    height under each point, observed relative to the base's nominal height. The critic always observes it, the
    policy when `in_policy`."""

    link: str
    xs: tuple[float, ...] = tuple(np.round(np.arange(-0.8, 0.81, 0.1), 2))
    ys: tuple[float, ...] = tuple(np.round(np.arange(-0.5, 0.51, 0.1), 2))
    start: float = 1.0
    in_policy: bool = False

    def rays(self) -> np.ndarray:
        x, y = np.meshgrid(self.xs, self.ys, indexing="ij")
        return np.stack(
            [x.ravel(), y.ravel(), np.full(x.size, self.start)], axis=1
        )


@dataclass
class LocomotionCfg:
    """A scene holding one robot, the robot's standing pose and its training task. `stance` gives each actuated
    joint's default angle by joint name suffix; actions are offsets from it, scaled by `action_scale`. Without a
    `terrain` the robot walks on the scene's ground from the origin; with one each world's robot starts on a tile
    of its own column and a level the curriculum moves it between, `spawn_spread` off its platform's center and
    turned by up to `spawn_yaw`. The critic observes the base's linear velocity, the policy too when
    `observe_lin_vel`, as a robot whose state estimator gives it deploys."""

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
    # legged_gym's clip of each step's total reward at zero: an early fall then forfeits the reward still to come
    # rather than ending the penalties, so the policy neither seeks it nor needs a termination penalty to avoid it,
    # which outweighing the reward of a standing episode makes standing still the policy's best.
    only_positive_rewards: bool = False
    observe_lin_vel: bool = False
    # Links whose ground contact ends an episode, links whose contact is penalized, and the feet, by name suffix.
    terminate_on: tuple[str, ...] = ("body",)
    penalize_on: tuple[str, ...] = ("upper_leg", "hip")
    feet: tuple[str, ...] = ()
    air_time: float = 0.5
    soft_limits: float = 0.9
    rewards: RewardScales = field(default_factory=RewardScales)
    randomization: RandomizationCfg = field(default_factory=RandomizationCfg)
    noise: NoiseCfg | None = None
    terrain: TerrainCfg | None = None
    scan: ScanCfg | None = None
    spawn_spread: float = 0.0
    spawn_yaw: float = 0.0
    # Candidate pairs per dynamic shape that a cooked step holds; a terrain's triangles need more than a plane.
    pairs_per_shape: int = training_tier.PAIRS_PER_SHAPE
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
    cfg: LocomotionCfg, worlds: libvcore.physics.Worlds, device: torch.device
) -> int:
    """Holds the worlds on `device`, and returns the engine steps an environment step takes."""
    measured = worlds.measure()
    measured["articulation_lanes"] = tuple(measured["articulation_lanes"])
    measured = training_tier.Measured(**measured)
    pairs = max(
        cfg.pairs_per_shape * (measured.shapes - measured.static_shapes), 1
    )
    if device.type == "cpu":
        worlds.hold(cfg.dt / cfg.substeps, pairs=pairs)
        return cfg.substeps
    tier = training_tier.tier_for(measured, cfg.substeps, pairs=pairs)
    mount, tier_file = training_tier.cook(tier, device.type)
    worlds.mount(str(mount))
    worlds.use_tiers(str(tier_file))
    worlds.hold(cfg.dt)
    return 1


class VernonVecEnv(VecEnv):
    def __init__(self, cfg: LocomotionCfg, device: str = "cuda") -> None:
        self.cfg = cfg
        self.device = torch.device(device)
        self.num_envs = n = cfg.num_envs
        self.generator = torch.Generator(device=self.device).manual_seed(
            cfg.seed
        )
        self.worlds = libvcore.physics.Worlds(
            str(cfg.scene), n, self.device.type
        )
        self.terrain = generate(cfg.terrain) if cfg.terrain else None
        if self.terrain is not None:
            self.worlds.add_heightmap(
                "terrain",
                self.terrain.heights,
                (cfg.terrain.cell, cfg.terrain.cell),
                self.terrain.center,
                cfg.terrain.friction,
            )
        if cfg.scan is not None:
            self.worlds.height_scan(cfg.scan.link, cfg.scan.rays())
        self.engine_steps = _hold(cfg, self.worlds, self.device)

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

        self.actuators = view("parameters.actuators")[:, BASE_DOFS:dofs]
        if cfg.rewards.torques and not torch.all(
            self.actuators[..., ACT_GEAR] == 1.0
        ):
            raise ValueError(
                "the torque penalty reads the motors' torques as the joints', so the motors are ungeared"
            )
        self.actuators[..., ACT_CONTROL] = float(MotorControl.POSITION)
        self.effort = self.actuators[..., ACT_EFFORT].float().clone()
        joint_rows = view("parameters.dofs")[0, BASE_DOFS:dofs].float()
        middle = 0.5 * (joint_rows[:, DOF_LOWER] + joint_rows[:, DOF_UPPER])
        reach = torch.where(
            joint_rows[:, DOF_LIMITED] != 0.0,
            0.5 * (joint_rows[:, DOF_UPPER] - joint_rows[:, DOF_LOWER]),
            torch.inf,
        )
        self.soft_lower = middle - cfg.soft_limits * reach
        self.soft_upper = middle + cfg.soft_limits * reach
        # The rows' storages hold the class's widest robot; the views keep this robot's entries.
        self.q = view("tree_state.q")[:, :configs]
        self.v = view("tree_state.v")[:, :dofs]
        self.command_storage = view("control.command")[:, :dofs]
        self.contact_forces = view("sensors.contact_forces")[:, : len(links)]
        self.heights = (
            view("sensors.heights")[:, : cfg.scan.rays().shape[0]]
            if cfg.scan is not None
            else None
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
                dtype=torch.long,
                device=self.device,
            )

        self.terminal_links = matching(cfg.terminate_on)
        self.penalized_links = matching(cfg.penalize_on)
        self.feet = matching(cfg.feet)
        self._randomize(robots, view("parameters.inertia")[:, : len(links)])

        if self.terrain is not None:
            self.origins = torch.tensor(
                self.terrain.origins, dtype=self.q.dtype, device=self.device
            )
            self.levels = torch.randint(
                0,
                cfg.terrain.start_levels,
                (n,),
                device=self.device,
                generator=self.generator,
            )
            self.columns = (
                torch.arange(n, device=self.device) % cfg.terrain.columns
            )
        self.spawn_xy = torch.zeros(
            n, 2, dtype=self.q.dtype, device=self.device
        )

        self.max_episode_length = int(round(cfg.episode_seconds / cfg.dt))
        self.command_steps = int(round(cfg.command_seconds / cfg.dt))
        push = cfg.randomization.push_seconds
        self.push_steps = int(round(push / cfg.dt)) if push else 0
        self.common_steps = 0
        self.episode_length_buf = torch.zeros(
            n, dtype=torch.long, device=self.device
        )
        self.commands = torch.zeros(n, 3, device=self.device)
        self.actions = torch.zeros(n, self.num_actions, device=self.device)
        self.last_actions = torch.zeros_like(self.actions)
        self.last_joint_v = torch.zeros(n, self.num_actions, device=self.device)
        self.air_time = torch.zeros(n, self.feet.numel(), device=self.device)
        self.last_contacts = torch.zeros(
            n, self.feet.numel(), dtype=torch.bool, device=self.device
        )
        self.episode_sums: dict[str, torch.Tensor] = {
            name: torch.zeros(n, device=self.device)
            for name in vars(cfg.rewards)
        }
        self.reset_worlds(torch.arange(n, device=self.device))
        self._observe()

    # ---- episodes ----------------------------------------------------------------------------------------------------

    def _uniform(self, shape, bounds: tuple[float, float]) -> torch.Tensor:
        low, high = bounds
        return low + (high - low) * torch.rand(
            shape, device=self.device, generator=self.generator
        )

    def _randomize(self, robots: list[dict], inertia: torch.Tensor) -> None:
        """Draws `cfg.randomization` per world into the held storages; `robots` are the worlds' articulations in world
        order and `inertia` their link inertia rows."""
        cfg = self.cfg.randomization
        n = self.num_envs

        def storage(name: str) -> torch.Tensor:
            return torch.from_dlpack(self.worlds.storage(name))

        shape_world = storage("shapes.world").long()
        shape_body = storage("shapes.body").long()
        robot = (storage("shapes.active") != 0) & (shape_body >= 0)
        robot &= (shape_world >= 0) & (shape_world < n)
        # The engine gives each world's shapes material rows of their own, so a world's rows are only its.
        materials = storage("materials")
        self.friction = self.added_base_mass = self.foot_stiffness = None
        if cfg.friction is not None:
            self.friction = self._uniform(n, cfg.friction)
            rows = storage("shapes.material")[robot].long()
            materials[rows, MAT_FRICTION] = self.friction[
                shape_world[robot]
            ].to(materials.dtype)
        if cfg.foot_stiffness is not None:
            low, high = np.log(cfg.foot_stiffness)
            self.foot_stiffness = torch.exp(self._uniform(n, (low, high)))
            feet = self.feet.tolist()
            foot_bodies = torch.tensor(
                [entry["links"][k]["body"] for entry in robots for k in feet],
                device=self.device,
            )
            # A foot is the sphere of its link; the link's other shapes are its shin's.
            on_feet = robot & torch.isin(shape_body, foot_bodies)
            on_feet &= storage("shapes.kind") == int(ShapeKind.SPHERE)
            rows = storage("shapes.material")[on_feet].long()
            stiffness = self.foot_stiffness[shape_world[on_feet]]
            load = inertia[0, :, 0].sum().float() / len(feet)
            materials[rows, MAT_STIFFNESS] = stiffness.to(materials.dtype)
            # A dissipation time of 2 sqrt(m / k) damps the foot's spring critically under its share m of the weight.
            materials[rows, MAT_DISSIPATION] = (
                2.0 * torch.sqrt(load / stiffness)
            ).to(materials.dtype)
        base_inertia = inertia[:, 0]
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
            bodies = torch.tensor(
                [entry["links"][0]["body"] for entry in robots],
                device=self.device,
            )
            for rows, at in (
                (base_inertia, slice(None)),
                (body_inertia, bodies),
            ):
                rows[at, 0] *= scale
                rows[at, INERTIA_ROTATIONAL] *= scale[:, None]
        shape = (n, self.num_actions)
        gains = cfg.gain_scale
        self.kp = self.cfg.kp * (
            self._uniform(shape, gains)
            if gains
            else torch.ones(shape, device=self.device)
        )
        self.kv = self.cfg.kv * (
            self._uniform(shape, gains)
            if gains
            else torch.ones(shape, device=self.device)
        )
        self.actuators[..., ACT_KP] = self.kp.to(self.actuators.dtype)
        self.actuators[..., ACT_KV] = self.kv.to(self.actuators.dtype)

    def resample_commands(self, ids: torch.Tensor) -> None:
        count = ids.numel()
        if count == 0:
            return
        self.commands[ids, 0] = self._uniform(count, self.cfg.lin_vel_x)
        self.commands[ids, 1] = self._uniform(count, self.cfg.lin_vel_y)
        self.commands[ids, 2] = self._uniform(count, self.cfg.ang_vel_z)

    def _update_curriculum(self, ids: torch.Tensor) -> None:
        """legged_gym's terrain curriculum: a robot that walked past its tile's edge moves a level up, one that walked
        less than half its commanded distance a level down, and one past the last level to a random level."""
        terrain = self.cfg.terrain
        walked = (self.q[ids, 4:6] - self.spawn_xy[ids]).norm(dim=1)
        up = walked > terrain.tile / 2.0
        commanded = (
            self.commands[ids, 0:2].norm(dim=1) * self.cfg.episode_seconds
        )
        down = (walked < 0.5 * commanded) & ~up
        levels = self.levels[ids] + up.long() - down.long()
        restart = torch.randint(
            0,
            terrain.levels,
            (ids.numel(),),
            device=self.device,
            generator=self.generator,
        )
        self.levels[ids] = torch.where(
            levels >= terrain.levels, restart, levels.clamp(min=0)
        )

    def reset_worlds(self, ids: torch.Tensor, curriculum: bool = False) -> None:
        count = ids.numel()
        if count == 0:
            return
        if curriculum and self.terrain is not None:
            self._update_curriculum(ids)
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
        if self.cfg.spawn_yaw:
            yaw = self._uniform(
                count, (-self.cfg.spawn_yaw, self.cfg.spawn_yaw)
            )
            q[:, 0] = torch.cos(0.5 * yaw).to(q.dtype)
            q[:, 3] = torch.sin(0.5 * yaw).to(q.dtype)
        if self.terrain is not None:
            origin = self.origins[self.levels[ids], self.columns[ids]]
            q[:, 4:7] += origin
        if self.cfg.spawn_spread:
            spread = self.cfg.spawn_spread
            q[:, 4:6] += self._uniform((count, 2), (-spread, spread)).to(
                q.dtype
            )
        self.spawn_xy[ids] = q[:, 4:6]
        self.q[ids] = q
        self.v[ids] = 0.0
        self.command_storage[ids] = 0.0
        self.command_storage[ids, BASE_DOFS:] = q[:, BASE_CONFIGS:]
        self.actions[ids] = 0.0
        self.last_actions[ids] = 0.0
        self.last_joint_v[ids] = 0.0
        self.air_time[ids] = 0.0
        self.last_contacts[ids] = False
        self.episode_length_buf[ids] = 0
        self.resample_commands(ids)

    # ---- the VecEnv --------------------------------------------------------------------------------------------------

    def _noise(self, values: torch.Tensor, amplitude: float) -> torch.Tensor:
        return values + amplitude * (
            2.0 * self._uniform(values.shape, (0.0, 1.0)) - 1.0
        )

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
        command_scale = torch.tensor((2.0, 2.0, 0.25), device=self.device)
        lin_vel = (self.lin_vel_b, 2.0, "lin_vel")
        terms = [lin_vel] if self.cfg.observe_lin_vel else []
        terms += [
            (self.ang_vel_b, 0.25, "ang_vel"),
            (self.gravity_b, 1.0, "gravity"),
            (self.commands, command_scale, None),
            (self.joint_q, 1.0, "joint_q"),
            (self.joint_v, 0.05, "joint_v"),
            (self.actions, 1.0, None),
        ]
        scan = None
        if self.heights is not None:
            # The ground under each ray below the base at its nominal height; a ray that meets nothing reads far below.
            scan = (
                q[:, 6:7] - self.cfg.base_height - self.heights.float()
            ).clamp(-1.0, 1.0)
            if self.cfg.scan.in_policy:
                terms.append((scan, 5.0, "heights"))
        clean = torch.cat([value * scale for value, scale, _ in terms], dim=1)
        noise = self.cfg.noise
        if noise is None:
            policy = clean
        else:
            policy = torch.cat(
                [
                    (
                        self._noise(value, getattr(noise, name))
                        if name
                        else value
                    )
                    * scale
                    for value, scale, name in terms
                ],
                dim=1,
            )
        critic = (
            [clean]
            if self.cfg.observe_lin_vel
            else [self.lin_vel_b * 2.0, clean]
        )
        if scan is not None and not self.cfg.scan.in_policy:
            critic.append(scan * 5.0)
        self.observations = TensorDict(
            {"policy": policy, "critic": torch.cat(critic, dim=1)},
            batch_size=[self.num_envs],
        )

    def get_observations(self) -> TensorDict:
        return self.observations

    def reset(self) -> TensorDict:
        self.reset_worlds(torch.arange(self.num_envs, device=self.device))
        self._observe()
        return self.observations

    def set_commands(self, commands: torch.Tensor) -> TensorDict:
        """Replaces every world's velocity command (vx, vy, wz) until it is next resampled."""
        self.commands[:] = commands.to(self.commands)
        self._observe()
        return self.observations

    def torques(self) -> torch.Tensor:
        """The position servos' torques at the state the step ended in, as their gains and effort limits give them."""
        target = self.command_storage[:, BASE_DOFS:].float()
        tau = (
            self.kp * (target - self.q[:, BASE_CONFIGS:].float())
            - self.kv * self.joint_v
        )
        return torch.maximum(torch.minimum(tau, self.effort), -self.effort)

    def _feet_air_time(self) -> torch.Tensor:
        """legged_gym's: the swing time beyond `air_time` of each foot landing this step, while commanded to move. A
        contact counts over this step or the last, as one step's contact flickers on uneven ground."""
        contact = self.contact_forces[:, self.feet, 2].float() > CONTACT_FORCE
        touching = contact | self.last_contacts
        self.last_contacts = contact
        landed = (self.air_time > 0.0) & touching
        self.air_time += self.cfg.dt
        reward = ((self.air_time - self.cfg.air_time) * landed).sum(dim=1)
        self.air_time *= ~touching
        return reward * (self.commands[:, 0:2].norm(dim=1) > 0.1)

    def _rewards(self, terminated: torch.Tensor) -> torch.Tensor:
        cfg = self.cfg
        scales = cfg.rewards
        forces = self.contact_forces.norm(dim=2)
        joint_q = self.q[:, BASE_CONFIGS:].float()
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
            "feet_air_time": self._feet_air_time(),
            "torques": (self.torques() ** 2).sum(dim=1),
            "joint_limits": (
                (self.soft_lower - joint_q).clamp(min=0.0)
                + (joint_q - self.soft_upper).clamp(min=0.0)
            ).sum(dim=1),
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
        return total.clamp(min=0.0) if cfg.only_positive_rewards else total

    def _push(self) -> None:
        if not self.push_steps or self.common_steps % self.push_steps:
            return
        speed = self.cfg.randomization.push_speed
        self.v[:, 3:5] = self._uniform((self.num_envs, 2), (-speed, speed)).to(
            self.v.dtype
        )

    def step(
        self, actions: torch.Tensor
    ) -> tuple[TensorDict, torch.Tensor, torch.Tensor, dict]:
        self.last_actions.copy_(self.actions)
        self.last_joint_v.copy_(self.v[:, BASE_DOFS:])
        self.actions.copy_(actions.clamp(-100.0, 100.0))
        self.command_storage[:, BASE_DOFS:] = (
            self.stance + self.cfg.action_scale * self.actions
        )
        self.common_steps += 1
        self._push()
        self.worlds.step(self.engine_steps)
        self.episode_length_buf += 1

        self._observe()
        forces = self.contact_forces.norm(dim=2)
        terminated = (forces[:, self.terminal_links] > 1.0).any(dim=1) | (
            self.gravity_b[:, 2] > -0.3
        )
        terminated |= ~torch.isfinite(self.q).all(dim=1)
        time_outs = self.episode_length_buf >= self.max_episode_length
        if self.terrain is not None:
            # A robot walking off the grid would fall past its edge; it ends its episode as a time-out does, unfailed.
            size = torch.tensor(
                self.terrain.size, dtype=self.q.dtype, device=self.device
            )
            xy = self.q[:, 4:6]
            time_outs |= ((xy < EDGE) | (xy > size - EDGE)).any(dim=1)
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
            self.reset_worlds(done_ids, curriculum=True)
            if self.terrain is not None:
                extras["log"]["Curriculum/terrain_level"] = (
                    self.levels.float().mean()
                )
            self._observe()
        resample = (
            (self.episode_length_buf % self.command_steps == 0)
            .nonzero(as_tuple=False)
            .flatten()
        )
        self.resample_commands(resample)
        return self.observations, rewards, dones.long(), extras
