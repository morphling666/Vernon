import math

import pytest
import torch
from legged_lab.vernon.sensors import (
    ContactCfg,
    EncoderCfg,
    EstimatorCfg,
    ImuCfg,
    Sensing,
    SensorCfg,
    Truth,
    rotate,
    rotate_inverse,
    turn,
)

DT = 0.02
QUIET = SensorCfg(
    imu=ImuCfg(
        gyro_noise=0.0,
        gyro_bias=0.0,
        gyro_bias_walk=0.0,
        accel_noise=0.0,
        accel_bias=0.0,
        tilt_bias=0.0,
        tilt_noise=0.0,
    ),
    encoders=EncoderCfg(resolution=0.0, position_noise=0.0, velocity_noise=0.0),
    contacts=ContactCfg(force_noise=0.0, miss=0.0),
    estimator=EstimatorCfg(leg=1e-4),
    latency=None,
    heights=None,
)


def _sensing(cfg: SensorCfg, n: int, joints: int = 2, feet: int = 4) -> Sensing:
    return Sensing(
        cfg,
        n,
        joints,
        feet,
        DT,
        torch.device("cpu"),
        torch.Generator().manual_seed(0),
    )


def _truth(n: int, joints: int = 2, feet: int = 4, **values) -> Truth:
    yaw = values.pop("yaw", 0.0)
    rotation = torch.zeros(n, 4)
    rotation[:, 0] = math.cos(0.5 * yaw)
    rotation[:, 3] = math.sin(0.5 * yaw)
    state = dict(
        rotation=rotation,
        angular=torch.zeros(n, 3),
        linear=torch.zeros(n, 3),
        joint_q=torch.zeros(n, joints),
        joint_v=torch.zeros(n, joints),
        foot_forces=torch.full((n, feet), 50.0),
        foot_velocities=torch.zeros(n, feet, 3),
    )
    state.update(values)
    return Truth(**state)


def test_rotations_turn_vectors_both_ways():
    angle = torch.tensor([[0.3, -0.2, 0.5]])
    vector = torch.tensor([[1.0, 2.0, -0.5]])
    turned = turn(angle, vector)
    assert torch.allclose(turned.norm(), vector.norm())
    assert torch.allclose(turn(-angle, turned), vector, atol=1e-6)
    theta = angle.norm()
    quaternion = torch.cat(
        [
            torch.cos(0.5 * theta)[None, None],
            torch.sin(0.5 * theta) * angle / theta,
        ],
        dim=1,
    )
    assert torch.allclose(rotate(quaternion, vector), turned, atol=1e-6)
    assert torch.allclose(rotate_inverse(quaternion, turned), vector, atol=1e-6)


def test_a_quiet_sensor_reads_the_state_along_the_bases_axes():
    sensing = _sensing(QUIET, 3)
    truth = _truth(
        3,
        yaw=0.5 * math.pi,
        angular=torch.tensor([[0.0, 0.0, 1.0]]).expand(3, 3),
        linear=torch.tensor([[1.0, 0.0, 0.0]]).expand(3, 3),
        joint_q=torch.tensor([[0.1, -0.2]]).expand(3, 2),
    )
    sensing.reset(torch.arange(3), truth)
    sensing.update(truth)
    read = sensing.read()
    assert torch.allclose(
        read["ang_vel"], torch.tensor([0.0, 0.0, 1.0]).expand(3, 3), atol=1e-6
    )
    assert torch.allclose(
        read["gravity"], torch.tensor([0.0, 0.0, -1.0]).expand(3, 3), atol=1e-6
    )
    # The base heads along world y; its velocity along world x is to its right.
    assert torch.allclose(
        read["lin_vel"], torch.tensor([0.0, -1.0, 0.0]).expand(3, 3), atol=1e-3
    )
    assert torch.allclose(read["joint_q"], truth.joint_q)


def test_the_gyro_bias_is_drawn_per_episode_and_walks():
    imu = ImuCfg(gyro_noise=0.0, gyro_bias=0.02, gyro_bias_walk=0.05)
    sensing = _sensing(SensorCfg(imu=imu, latency=None), 4096)
    truth = _truth(4096)
    sensing.reset(torch.arange(4096), truth)
    start = sensing.read()["ang_vel"].clone()
    assert start.abs().max() <= 0.02
    # A bias uniform in +-b has variance b^2 / 3.
    assert start.var().item() == pytest.approx(0.02**2 / 3.0, rel=0.1)
    steps = 100
    for _ in range(steps):
        sensing.update(truth)
    walked = sensing.read()["ang_vel"] - start
    assert walked.var().item() == pytest.approx(0.05**2 * steps * DT, rel=0.1)


def test_encoders_quantize_and_blur_the_joints():
    resolution = 0.01
    cfg = SensorCfg(
        encoders=EncoderCfg(
            resolution=resolution, position_noise=0.0, velocity_noise=0.3
        ),
        latency=None,
    )
    sensing = _sensing(cfg, 2048, joints=3)
    q = torch.rand(2048, 3)
    truth = _truth(2048, joints=3, joint_q=q, joint_v=torch.ones(2048, 3))
    sensing.reset(torch.arange(2048), truth)
    sensing.update(truth)
    read = sensing.read()
    steps = read["joint_q"] / resolution
    assert torch.allclose(steps, steps.round(), atol=1e-3)
    assert (read["joint_q"] - q).abs().max() <= 0.5 * resolution + 1e-6
    assert (read["joint_v"] - 1.0).std().item() == pytest.approx(0.3, rel=0.1)


def test_contacts_threshold_the_feet_forces_and_miss_some():
    cfg = SensorCfg(
        contacts=ContactCfg(threshold=10.0, force_noise=0.0, miss=0.1),
        latency=None,
    )
    sensing = _sensing(cfg, 4096, feet=2)
    forces = torch.tensor([[50.0, 5.0]]).expand(4096, 2)
    truth = _truth(4096, feet=2, foot_forces=forces)
    sensing.reset(torch.arange(4096), truth)
    sensing.update(truth)
    assert not sensing.contacts[:, 1].any()
    assert sensing.contacts[:, 0].float().mean().item() == pytest.approx(
        0.9, abs=0.02
    )


def test_latency_interpolates_the_last_two_readings():
    cfg = SensorCfg(
        imu=QUIET.imu,
        encoders=QUIET.encoders,
        contacts=QUIET.contacts,
        latency=(0.25 * DT, 0.25 * DT),
    )
    sensing = _sensing(cfg, 1, joints=1)
    sensing.reset(torch.arange(1), _truth(1, joints=1))
    sensing.update(_truth(1, joints=1, joint_q=torch.ones(1, 1)))
    assert sensing.read()["joint_q"].item() == pytest.approx(0.75)
    with pytest.raises(ValueError, match="at most one environment step"):
        cfg = SensorCfg(latency=(0.0, 2.0 * DT))
        _sensing(cfg, 1).reset(torch.arange(1), _truth(1))


def test_the_filter_tracks_an_accelerating_base_on_planted_feet():
    """With the feet planted, odometry reads the base's velocity; the filter follows it as it accelerates."""
    cfg = SensorCfg(
        imu=ImuCfg(gyro_bias_walk=0.0),
        contacts=ContactCfg(miss=0.0),
        estimator=EstimatorCfg(leg=0.1),
        latency=None,
    )
    n = 512
    sensing = _sensing(cfg, n)
    sensing.reset(torch.arange(n), _truth(n))
    errors = []
    for step in range(1, 151):
        speed = min(step * DT, 1.0)
        truth = _truth(n, linear=torch.tensor([[speed, 0.0, 0.0]]).expand(n, 3))
        sensing.update(truth)
        errors.append(sensing.velocity[:, 0] - speed)
    late = torch.stack(errors[-50:])
    assert late.mean().abs().item() < 0.02
    assert late.std().item() < 0.06


def test_without_contacts_the_filter_drifts_on_the_accelerometers_bias():
    imu = ImuCfg(
        gyro_noise=0.0,
        accel_noise=0.0,
        accel_bias=0.1,
        tilt_bias=0.0,
        tilt_noise=0.0,
    )
    cfg = SensorCfg(imu=imu, latency=None)
    n = 1024
    sensing = _sensing(cfg, n)
    truth = _truth(n, foot_forces=torch.zeros(n, 4))
    sensing.reset(torch.arange(n), truth)
    for _ in range(50):
        sensing.update(truth)
    # The velocity integrates the bias over the second; nothing corrects it.
    assert torch.allclose(
        sensing.velocity, sensing.accel_bias * 50 * DT, atol=1e-5
    )


def test_a_slipping_foot_biases_the_odometry():
    cfg = SensorCfg(
        imu=QUIET.imu,
        encoders=QUIET.encoders,
        contacts=QUIET.contacts,
        estimator=EstimatorCfg(leg=1e-3),
        latency=None,
    )
    sensing = _sensing(cfg, 1, feet=1)
    slipping = torch.tensor([[[0.2, 0.0, 0.0]]])
    truth = _truth(1, feet=1, foot_velocities=slipping)
    sensing.reset(torch.arange(1), truth)
    for _ in range(20):
        sensing.update(truth)
    assert sensing.velocity[0, 0].item() == pytest.approx(-0.2, abs=1e-3)


def test_the_attitude_error_tilts_the_gravity_read():
    imu = ImuCfg(tilt_bias=0.02, tilt_noise=0.0)
    sensing = _sensing(SensorCfg(imu=imu, latency=None), 4096)
    truth = _truth(4096)
    sensing.reset(torch.arange(4096), truth)
    gravity = sensing.read()["gravity"]
    tilt = torch.acos((-gravity[:, 2]).clamp(max=1.0))
    assert tilt.max().item() <= 0.02 * math.sqrt(2.0) + 1e-4
    assert tilt.mean().item() > 0.005
