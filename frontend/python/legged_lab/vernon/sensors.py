"""What a legged robot's onboard sensors and state estimator report of its state, per world of a batch, at the policy's
rate: an IMU, the joints' encoders, foot force sensors, and a filter fusing the IMU with leg odometry into the base's
linear velocity. A policy observes these; its critic observes the state as it is.

The models work from the state the simulator gives, so a Vernon batch (`vec_env.py`) and its MuJoCo twin
(`mujoco_go2.py`) sense alike:

- the gyro reads the base's angular velocity with a bias drawn per episode that walks randomly, and white noise;
- the accelerometer reads the specific force at the base's origin, its acceleration (differenced from its velocity
  over the step) less gravity, with a bias per episode and white noise;
- the attitude estimate is the base's rotation turned by a small error per episode and white noise, as an AHRS
  leveled by its accelerometer holds it; the gravity the policy observes is along the estimate's axes;
- the encoders read the joints' positions quantized to their resolution, with noise, and their velocities with noise;
- a foot is in contact while its force sensor's reading of the vertical force on it exceeds a threshold, and a
  reading is missed now and then;
- the filter (a Kalman filter per world axis, the base's velocity its state) predicts with the accelerometer turned
  by the attitude estimate, and corrects with the mean of the stance feet's leg odometry: the base's velocity less the
  foot center's, which a planted foot's kinematics give, turned by the attitude error as the estimate's frame turns
  it, with noise for what the encoders' noise carries through the leg;
- each world's readings reach the policy `latency` seconds late, interpolated between the last two readings.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

import torch
from engine.physics.template import GRAVITY


@dataclass(frozen=True)
class ImuCfg:
    """Standard deviations of each reading's white noise, ranges of the biases drawn per episode (uniform within
    +-range per axis), and the gyro bias's random walk (rad/s per square root second)."""

    gyro_noise: float = 0.05
    gyro_bias: float = 0.02
    gyro_bias_walk: float = 0.005
    accel_noise: float = 0.2
    accel_bias: float = 0.1
    # The attitude estimate's error (rad per axis).
    tilt_bias: float = 0.02
    tilt_noise: float = 0.005


@dataclass(frozen=True)
class EncoderCfg:
    """`resolution` (rad) of the joints' position readings, 0 for continuous; standard deviations of their position
    (rad) and velocity (rad/s) noise."""

    resolution: float = 2.0 * math.pi / 2**15
    position_noise: float = 0.002
    velocity_noise: float = 0.3


@dataclass(frozen=True)
class ContactCfg:
    """The vertical force (N) above which a foot reads in contact, its force sensor's noise (N), and the probability
    that a reading is missed (reads no contact)."""

    threshold: float = 10.0
    force_noise: float = 2.0
    miss: float = 0.02


@dataclass(frozen=True)
class EstimatorCfg:
    """The velocity filter's noise: `process` (m/s^2) for the base's accelerations the accelerometer's model misses
    (impacts, its noise), and `leg` (m/s) for each stance foot's odometry."""

    process: float = 1.0
    leg: float = 0.1


@dataclass(frozen=True)
class SensorCfg:
    """Leg odometry gives the velocity of each foot's sphere's center. `latency` (s) is drawn per world once, at most
    one environment step; `heights` (m) is the standard deviation of a height scan's noise. None keeps a term exact."""

    imu: ImuCfg = field(default_factory=ImuCfg)
    encoders: EncoderCfg = field(default_factory=EncoderCfg)
    contacts: ContactCfg = field(default_factory=ContactCfg)
    estimator: EstimatorCfg = field(default_factory=EstimatorCfg)
    latency: tuple[float, float] | None = (0.0, 0.01)
    heights: float | None = 0.05


@dataclass
class Truth:
    """The state the sensors read, per world: the base's rotation (w, x, y, z), angular velocity and origin's
    velocity along world axes, the joints' positions and velocities, and per foot the vertical force on it and its
    center's velocity along world axes."""

    rotation: torch.Tensor
    angular: torch.Tensor
    linear: torch.Tensor
    joint_q: torch.Tensor
    joint_v: torch.Tensor
    foot_forces: torch.Tensor
    foot_velocities: torch.Tensor


READINGS = ("ang_vel", "gravity", "lin_vel", "joint_q", "joint_v")


def rotate(quaternion: torch.Tensor, vector: torch.Tensor) -> torch.Tensor:
    """`vector` along the axes of the rotation `quaternion` (w, x, y, z) expressed along world axes."""
    w, axis = quaternion[..., 0:1], quaternion[..., 1:4]
    twice = 2.0 * torch.linalg.cross(axis, vector, dim=-1)
    return vector + w * twice + torch.linalg.cross(axis, twice, dim=-1)


def rotate_inverse(
    quaternion: torch.Tensor, vector: torch.Tensor
) -> torch.Tensor:
    w, axis = quaternion[..., 0:1], quaternion[..., 1:4]
    twice = 2.0 * torch.linalg.cross(axis, vector, dim=-1)
    return vector - w * twice + torch.linalg.cross(axis, twice, dim=-1)


def turn(angle: torch.Tensor, vector: torch.Tensor) -> torch.Tensor:
    """`vector` turned by the rotation vector `angle` (Rodrigues)."""
    theta = angle.norm(dim=-1, keepdim=True)
    axis = angle / theta.clamp(min=1e-12)
    across = torch.linalg.cross(axis, vector, dim=-1)
    return (
        vector
        + torch.sin(theta) * across
        + (1.0 - torch.cos(theta)) * torch.linalg.cross(axis, across, dim=-1)
    )


class Sensing:
    """Per world the sensors' state: biases, attitude error, latency, the filter's estimate and variance, and the last
    two readings. `update` senses once per environment step, `reset` restarts the episodes of `ids` from their state at
    rest, and `read` gives the readings as the policy receives them."""

    def __init__(
        self,
        cfg: SensorCfg,
        num_envs: int,
        num_joints: int,
        num_feet: int,
        dt: float,
        device: torch.device,
        generator: torch.Generator,
    ) -> None:
        self.cfg = cfg
        self.dt = dt
        self.device = device
        self.generator = generator
        n = num_envs

        def zeros(*shape):
            return torch.zeros(n, *shape, device=device)

        self.gyro_bias = zeros(3)
        self.accel_bias = zeros(3)
        self.tilt = zeros(3)
        self.delay = zeros(1)
        self.velocity = zeros(3)
        self.variance = zeros(3)
        self.last_linear = zeros(3)
        self.contacts = torch.zeros(
            n, num_feet, dtype=torch.bool, device=device
        )
        sizes = {
            "ang_vel": 3,
            "gravity": 3,
            "lin_vel": 3,
            "joint_q": num_joints,
            "joint_v": num_joints,
        }
        self.current = {name: zeros(sizes[name]) for name in READINGS}
        self.previous = {name: zeros(sizes[name]) for name in READINGS}
        self.gravity = torch.tensor((0.0, 0.0, -GRAVITY), device=device)

    def _normal(self, shape, std: float) -> torch.Tensor:
        return std * torch.randn(
            shape, device=self.device, generator=self.generator
        )

    def _uniform(self, shape, bound: float) -> torch.Tensor:
        return bound * (
            2.0
            * torch.rand(shape, device=self.device, generator=self.generator)
            - 1.0
        )

    def _encoders(self, q: torch.Tensor, v: torch.Tensor):
        encoders = self.cfg.encoders
        if encoders.resolution > 0.0:
            q = torch.round(q / encoders.resolution) * encoders.resolution
        return (
            q + self._normal(q.shape, encoders.position_noise),
            v + self._normal(v.shape, encoders.velocity_noise),
        )

    def _attitude(self, ids) -> torch.Tensor:
        """The attitude estimate's error this reading, as a rotation vector along the base's axes: the estimate is the
        base's rotation followed by it."""
        tilt = self.tilt[ids]
        return tilt + self._normal(tilt.shape, self.cfg.imu.tilt_noise)

    def _readings(self, ids, truth: Truth, error: torch.Tensor) -> dict:
        """The readings of worlds `ids` but the gyro's and the filter's, which carry state."""
        rotation = truth.rotation[ids]
        down = torch.zeros_like(truth.linear[ids])
        down[:, 2] = -1.0
        joint_q, joint_v = self._encoders(
            truth.joint_q[ids], truth.joint_v[ids]
        )
        return {
            "gravity": turn(-error, rotate_inverse(rotation, down)),
            "lin_vel": turn(
                -error, rotate_inverse(rotation, self.velocity[ids])
            ),
            "joint_q": joint_q,
            "joint_v": joint_v,
        }

    def reset(self, ids: torch.Tensor, truth: Truth) -> None:
        """Restarts the episodes of worlds `ids`, whose sensors and filter start from their state as it is."""
        count = ids.numel()
        if count == 0:
            return
        imu = self.cfg.imu
        self.gyro_bias[ids] = self._uniform((count, 3), imu.gyro_bias)
        self.accel_bias[ids] = self._uniform((count, 3), imu.accel_bias)
        self.tilt[ids] = self._uniform((count, 3), imu.tilt_bias)
        if self.cfg.latency is not None:
            low, high = self.cfg.latency
            if high > self.dt:
                raise ValueError(
                    "a sensor latency is at most one environment step"
                )
            latency = low + (high - low) * torch.rand(
                count, 1, device=self.device, generator=self.generator
            )
            self.delay[ids] = latency / self.dt
        self.velocity[ids] = truth.linear[ids].float()
        self.variance[ids] = self.cfg.estimator.leg**2
        self.last_linear[ids] = truth.linear[ids].float()
        self.contacts[ids] = False
        readings = self._readings(ids, truth, self._attitude(ids))
        readings["ang_vel"] = (
            rotate_inverse(truth.rotation[ids], truth.angular[ids])
            + self.gyro_bias[ids]
            + self._normal((count, 3), imu.gyro_noise)
        )
        for name in READINGS:
            self.current[name][ids] = readings[name]
            self.previous[name][ids] = readings[name]

    def update(self, truth: Truth) -> None:
        """Senses every world once, an environment step after the last."""
        cfg, imu, dt = self.cfg, self.cfg.imu, self.dt
        rotation = truth.rotation.float()
        linear = truth.linear.float()
        n = linear.shape[0]
        everything = slice(None)
        error = self._attitude(everything)

        self.gyro_bias += self._normal((n, 3), imu.gyro_bias_walk * dt**0.5)
        gyro = (
            rotate_inverse(rotation, truth.angular.float())
            + self.gyro_bias
            + self._normal((n, 3), imu.gyro_noise)
        )
        acceleration = (linear - self.last_linear) / dt
        self.last_linear = linear.clone()
        specific = (
            rotate_inverse(rotation, acceleration - self.gravity)
            + self.accel_bias
            + self._normal((n, 3), imu.accel_noise)
        )

        # Predict with the specific force along the estimate's axes, then correct with the stance feet's odometry.
        estimate = rotate(rotation, turn(error, specific)) + self.gravity
        self.velocity += estimate * dt
        self.variance += (cfg.estimator.process * dt) ** 2
        contact = cfg.contacts
        forces = truth.foot_forces.float()
        sensed = forces + self._normal(forces.shape, contact.force_noise)
        missed = (
            torch.rand(
                forces.shape, device=self.device, generator=self.generator
            )
            < contact.miss
        )
        self.contacts = (sensed > contact.threshold) & ~missed
        odometry = linear[:, None, :] - truth.foot_velocities.float()
        odometry = rotate(
            rotation[:, None, :],
            turn(
                error[:, None, :],
                rotate_inverse(rotation[:, None, :], odometry),
            ),
        ) + self._normal(odometry.shape, cfg.estimator.leg)
        stance = self.contacts.float().sum(dim=1, keepdim=True)
        mean = (odometry * self.contacts[..., None]).sum(dim=1) / stance.clamp(
            min=1.0
        )
        noise = cfg.estimator.leg**2 / stance.clamp(min=1.0)
        gain = torch.where(
            stance > 0.0, self.variance / (self.variance + noise), 0.0
        )
        self.velocity += gain * (mean - self.velocity)
        self.variance *= 1.0 - gain

        readings = self._readings(everything, truth, error)
        readings["ang_vel"] = gyro
        for name in READINGS:
            self.previous[name] = self.current[name]
            self.current[name] = readings[name]

    def read(self) -> dict[str, torch.Tensor]:
        """The readings as the policy receives them, `latency` after they were taken."""
        return {
            name: self.current[name]
            + self.delay * (self.previous[name] - self.current[name])
            for name in READINGS
        }
