"""The MuJoCo twin of the Go2 environment against the environment, before any policy: the same settings and terrain,
and the same motion under open-loop servo targets."""

import mujoco
import numpy as np
import pytest
import torch
from engine.physics.template import (
    ACT_EFFORT,
    ACT_FLAGS,
    ACT_HAS_DC,
    ACT_SATURATION,
    ACT_VELOCITY_LIMIT,
    MAT_ROLLING,
    MAT_SOLIMP,
    MAT_SOLREF,
    MAT_TORSIONAL,
)
from legged_lab.vernon import sim2sim
from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.mujoco_go2 import DEFAULT_SOLIMP, MujocoGo2, motor_limits
from legged_lab.vernon.sensors import SensorCfg
from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import RandomizationCfg, VernonVecEnv


def _pair(app, proportions, matched_contacts=False, latency=None, sensors=None):
    cfg = go2_cfg(
        1,
        terrain=TerrainCfg(
            levels=1, columns=1, start_levels=1, proportions=proportions
        ),
        randomization=RandomizationCfg(
            friction=None,
            added_base_mass=None,
            latency=None if latency is None else (latency, latency),
        ),
        sensors=sensors,
        spawn_spread=0.0,
        spawn_yaw=0.0,
    )
    env = VernonVecEnv(cfg, app)
    if matched_contacts:
        # The feet are the robot's only soft materials; the twin's take MuJoCo's default impedance too.
        materials = torch.from_dlpack(env.worlds.storage("materials"))
        soft = materials[:, MAT_SOLREF] != 0.0
        assert soft.sum() == 1
        materials[soft, MAT_SOLIMP : MAT_SOLIMP + 5] = torch.tensor(
            DEFAULT_SOLIMP, dtype=materials.dtype
        )
    return env, MujocoGo2(
        cfg,
        env.terrain,
        friction=cfg.terrain.friction,
        matched_contacts=matched_contacts,
        latency=latency or 0.0,
    )


def test_the_twin_steps_the_environments_robot_at_its_settings(app):
    env, twin = _pair(app, (("flat", 1.0),))
    model = twin.model
    assert model.opt.timestep == pytest.approx(env.cfg.dt / env.cfg.substeps)
    assert model.opt.gravity == pytest.approx((0.0, 0.0, -9.80665))
    assert model.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    assert [
        name.removesuffix("_joint") for name in twin.joint_names
    ] == env.link_names[1:]
    assert np.allclose(twin.stance, env.stance.numpy())
    assert np.allclose(model.actuator_gainprm[:, 0], env.cfg.kp)
    assert np.allclose(
        model.actuator_biasprm[:, 1:3], (-env.cfg.kp, -env.cfg.kv)
    )
    assert np.allclose(model.actuator_forcerange[:, 1], env.effort.numpy())


def test_the_ground_flex_is_the_environments_terrain(app):
    """The twin's terrain triangles, their tops a radius above them, lie on Vernon's: points inside them sit at the
    terrain's height, which they would not across a cell split along the other diagonal."""
    env, twin = _pair(app, (("stairs_up", 0.5), ("obstacles", 0.5)))
    model = twin.model
    assert model.nflex == 1 and model.flex_dim[0] == 2
    vertices = model.flex_vert.reshape(-1, 3)
    elements = model.flex_elem.reshape(-1, 3)
    rng = np.random.default_rng(0)
    chosen = elements[rng.integers(0, len(elements), 400)]
    weights = rng.dirichlet(np.ones(3), len(chosen))
    points = np.einsum("ek,ekd->ed", weights, vertices[chosen])
    tops = points[:, 2] + model.flex_radius[0]
    # Single-precision heights.
    assert (
        np.abs(tops - env.terrain.height_at(points[:, 0], points[:, 1])).max()
        < 1e-5
    )


def _swing(env, twin, hold_base=False, amplitude=0.15, hertz=2.0):
    """A second of the same targets swinging `amplitude` rad at `hertz` about the stance, from one state; with
    `hold_base` the base is held in the air, so only the servos and the legs' dynamics act."""
    env.reset()
    if hold_base:
        env.q[0, 6] += 1.0
    held_q, held_v = env.q[0, 0:7].clone(), env.v[0, 0:6].clone()
    twin.set_state(env.q[0].numpy(), env.v[0].numpy())
    held_qpos, held_qvel = (
        twin.data.qpos[0:7].copy(),
        twin.data.qvel[0:6].copy(),
    )
    phase = np.random.default_rng(1).uniform(0.0, 2.0 * np.pi, env.num_actions)
    for step in range(50):
        actions = (
            amplitude
            / env.cfg.action_scale
            * np.sin(2.0 * np.pi * hertz * step * env.cfg.dt + phase)
        )
        env.step(torch.tensor(actions[None], dtype=torch.float32))
        twin.step(actions)
        if hold_base:
            env.q[0, 0:7], env.v[0, 0:6] = held_q, held_v
            twin.data.qpos[0:7], twin.data.qvel[0:6] = held_qpos, held_qvel
    q, _ = twin.state()
    return env.q[0].numpy(), q


def test_open_loop_servo_targets_move_the_legs_alike_in_the_air(app):
    """The servos agree to a few milliradians; Vernon's servo damps by its position error at the step's end, and
    MuJoCo's joints' friction loss is a soft constraint."""
    vernon, q = _swing(*_pair(app, (("flat", 1.0),)), hold_base=True)
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.01


def test_a_target_step_runs_the_legs_up_their_motors_torque_speed_curves_alike_in_both(
    app,
):
    """Thighs stepped 1.5 rad and calves 1.1 rad in the air accelerate until the DC curve takes the torque the speed
    costs: the thighs peak near 28% of their motors' no-load speed and the calves near 59%, against 39% and 73% at
    the effort limit alone, and MuJoCo's bounded forces peak where Vernon's do."""
    env, twin = _pair(app, (("flat", 1.0),))
    assert torch.all(env.actuators[..., ACT_FLAGS].int() & ACT_HAS_DC != 0)
    limits = env.actuators[
        0, :, [ACT_EFFORT, ACT_SATURATION, ACT_VELOCITY_LIMIT]
    ]
    assert np.allclose(limits.numpy(), motor_limits(twin.joint_names))
    calf = twin.joint_names.index("FL_calf_joint")
    assert limits[calf].tolist() == pytest.approx([45.43, 45.43, 15.7])

    env.reset()
    env.q[0, 6] += 1.0
    held_q, held_v = env.q[0, 0:7].clone(), env.v[0, 0:6].clone()
    twin.set_state(env.q[0].numpy(), env.v[0].numpy())
    held_qpos, held_qvel = (
        twin.data.qpos[0:7].copy(),
        twin.data.qvel[0:6].copy(),
    )
    actions = np.zeros(env.num_actions)
    for k, name in enumerate(twin.joint_names):
        if "thigh" in name:
            actions[k] = 1.5 / env.cfg.action_scale
        elif "calf" in name:
            actions[k] = -1.1 / env.cfg.action_scale
    peaks = np.zeros((2, env.num_actions))
    for _ in range(15):
        env.step(torch.tensor(actions[None], dtype=torch.float32))
        twin.step(actions)
        env.q[0, 0:7], env.v[0, 0:6] = held_q, held_v
        twin.data.qpos[0:7], twin.data.qvel[0:6] = held_qpos, held_qvel
        speeds = np.abs([env.v[0, 6:].numpy(), twin.data.qvel[6:]])
        peaks = np.maximum(peaks, speeds / twin.no_load_speed)
    vernon, mujoco_peak = peaks
    driven = actions != 0.0
    assert np.abs(vernon - mujoco_peak)[driven].max() < 0.03
    thighs = ["thigh" in name for name in twin.joint_names]
    assert vernon[thighs].max() < 0.33
    assert 0.5 < vernon[~np.array(thighs) & driven].min() < 0.65


def test_a_commands_latency_delays_both_alike(app):
    """A 10 ms latency holds each step's targets back two 5 ms substeps in both, which agree to 4 mrad where the legs
    lag the undelayed swing by 8."""
    vernon, q = _swing(
        *_pair(app, (("flat", 1.0),), latency=0.01), hold_base=True
    )
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.006
    prompt, _ = _swing(*_pair(app, (("flat", 1.0),)), hold_base=True)
    assert np.sqrt(((vernon[7:] - prompt[7:]) ** 2).mean()) > 0.006


def test_open_loop_servo_targets_move_both_alike_on_the_ground_on_menageries_soft_feet(
    app,
):
    """Standing, the bases stay within centimeters and the joints within a few hundredths of a radian over the second.
    Menagerie's foot `solimp` sinks the feet a centimeter or more into the ground, and Vernon's feet, taking it as
    their soft constraint, sink alike: the bases stand at one height."""
    env, twin = _pair(app, (("flat", 1.0),))
    vernon, q = _swing(env, twin)
    assert np.linalg.norm(vernon[4:6] - q[4:6]) < 0.03
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.03
    depth = -min(c.dist for c in twin.data.contact[: twin.data.ncon])
    assert 0.008 < depth < 0.02
    assert abs(vernon[6] - q[6]) < 0.004


def test_the_sensors_read_a_standing_robot_alike_in_both(app):
    """The feet's force sensors carry the robot's weight in both, read stance, and both estimates hold still."""
    env, twin = _pair(app, (("flat", 1.0),), sensors=SensorCfg())
    env.reset()
    twin.set_state(env.q[0].numpy(), env.v[0].numpy())
    stance = np.zeros(env.num_actions)
    for _ in range(50):
        env.step(torch.tensor(stance[None], dtype=torch.float32))
        twin.step(stance)
    weight = float(twin.model.body_subtreemass[twin.base]) * 9.80665
    vernon_forces = env._truth().foot_forces[0].numpy()
    mujoco_forces = twin._truth().foot_forces[0].numpy()
    assert vernon_forces.sum() == pytest.approx(weight, rel=0.05)
    assert mujoco_forces.sum() == pytest.approx(weight, rel=0.05)
    assert np.abs(vernon_forces - mujoco_forces).max() < 0.1 * weight
    for sensing in (env.sensing, twin.sensing):
        assert sensing.contacts.all()
        assert sensing.velocity.norm() < 0.1
    assert np.abs(twin._truth().foot_velocities.numpy()).max() < 0.02


def test_the_gate_fails_a_twins_fall_a_missed_velocity_and_a_drifting_replay():
    walked = {
        "fell_at_s": None,
        "velocity": [0.5, 0.0, 0.0],
        "tracking_rms": 0.1,
    }
    replay = {"0.25s": {"position_m": 0.005}}
    run = {"vernon": walked}
    for sim in sim2sim.TWINS:
        run[sim], run[f"{sim}_open_loop"] = dict(walked), dict(replay)
    command = str(sim2sim.COMMANDS[0])
    report = {"terrains": {"flat": {command: run}}}
    assert sim2sim.gate(report) == []
    run["mujoco"] = dict(walked, fell_at_s=2.0, velocity=[0.1, 0.0, 0.0])
    run["matched_open_loop"] = {"0.25s": {"position_m": 0.05}}
    failures = sim2sim.gate(report)
    assert len(failures) == 3
    assert all(f.startswith("transfer: ") for f in failures)
    assert any("fell at 2.0 s" in f for f in failures)
    assert any("0.40 off Vernon's" in f for f in failures)
    assert any("5.0 cm apart" in f for f in failures)


def test_the_gate_tells_a_policy_that_tracks_poorly_in_both_from_one_that_does_not_transfer():
    slow = {"fell_at_s": None, "velocity": [0.2, 0.0, 0.0], "tracking_rms": 0.4}
    replay = {"0.25s": {"position_m": 0.005}}
    run = {"vernon": slow}
    for sim in sim2sim.TWINS:
        run[sim] = dict(slow, velocity=[0.25, 0.0, 0.0], tracking_rms=0.45)
        run[f"{sim}_open_loop"] = dict(replay)
    report = {"terrains": {"flat": {str(sim2sim.COMMANDS[0]): run}}}
    failures = sim2sim.gate(report)
    assert len(failures) == 2
    assert all(f.startswith("policy: ") for f in failures)
    assert any("0.30 off the command" in f for f in failures)


def test_matched_contacts_give_the_feet_mujocos_default_impedance_and_keep_the_torsional_friction_vernon_has(
    app,
):
    env, twin = _pair(app, (("flat", 1.0),), matched_contacts=True)
    model = twin.model
    assert model.opt.impratio == 1.0
    materials = torch.from_dlpack(env.worlds.storage("materials"))
    (foot_material,) = torch.nonzero(materials[:, MAT_SOLREF] != 0.0)[
        :, 0
    ].tolist()
    for foot in twin.feet:
        assert model.geom_condim[foot] == 6
        assert np.allclose(model.geom_solimp[foot], DEFAULT_SOLIMP)
        assert float(materials[foot_material, MAT_TORSIONAL]) == pytest.approx(
            model.geom_friction[foot, 1]
        )
        assert float(materials[foot_material, MAT_ROLLING]) == pytest.approx(
            model.geom_friction[foot, 2]
        )


def test_matched_contacts_keep_both_alike_on_the_ground(app):
    """With the feet at MuJoCo's default impedance in both, near-rigid, the bases stand at one height; they drift
    apart as far as with Menagerie's contacts, which the second's shuffling feet slipping differently sets."""
    env, twin = _pair(app, (("flat", 1.0),), matched_contacts=True)
    vernon, q = _swing(env, twin)
    assert abs(vernon[6] - q[6]) < 0.002
    assert np.linalg.norm(vernon[4:6] - q[4:6]) < 0.03
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.03


def test_both_stand_alike_on_the_top_step_of_box_stairs(app):
    """Box stairs are colliders in both: on a pyramid's top slab the swinging robots stand at one height above it."""
    env, twin = _pair(app, (("stairs_up", 1.0),), matched_contacts=True)
    assert len(env.terrain.boxes) == 8
    stairs = [
        g
        for g in range(twin.model.ngeom)
        if twin.model.geom(g).name.startswith("stair")
    ]
    assert len(stairs) == 8
    top = float(env.terrain.origins[0, 0, 2])
    assert top == pytest.approx(8 * 0.18)
    vernon, q = _swing(env, twin)
    assert abs(vernon[6] - q[6]) < 0.002
    assert 0.2 < vernon[6] - top < 0.35


def test_braced_feet_creep_as_mujocos_soft_friction_lets_them(app):
    """Thighs swung toward each other press the feet inward against the ground. MuJoCo's soft friction rows yield
    to a held load at a speed their regularization sets, so Menagerie's feet creep a few millimeters over two
    seconds; Vernon's, on the same soft constraint, creep as far."""
    env, twin = _pair(app, (("flat", 1.0),))
    env.reset()
    twin.set_state(env.q[0].numpy(), env.v[0].numpy())
    brace = np.zeros(env.num_actions)
    for name, sign in (("FL", -1.0), ("FR", -1.0), ("RL", 1.0), ("RR", 1.0)):
        brace[twin.joint_names.index(f"{name}_thigh_joint")] = (
            sign * 0.6 / env.cfg.action_scale
        )
    posed = MujocoGo2(env.cfg, env.terrain, friction=env.cfg.terrain.friction)

    def feet(data):
        return np.array([data.geom_xpos[foot][:2].copy() for foot in twin.feet])

    def vernon_feet():
        posed.set_state(env.q[0].numpy(), np.zeros(env.v.shape[1]))
        return feet(posed.data)

    for _ in range(50):
        env.step(torch.tensor(brace[None], dtype=torch.float32))
        twin.step(brace)
    start, expected_start = vernon_feet(), feet(twin.data)
    for _ in range(100):
        env.step(torch.tensor(brace[None], dtype=torch.float32))
        twin.step(brace)
    crept = np.linalg.norm(vernon_feet() - start, axis=1)
    expected = np.linalg.norm(feet(twin.data) - expected_start, axis=1)
    assert expected.max() < 5e-3
    assert np.abs(crept - expected).max() < 1.5e-3
