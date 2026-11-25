"""The MuJoCo twin of the Go2 environment against the environment, before any policy: the same settings and terrain,
and the same motion under open-loop servo targets."""

import mujoco
import numpy as np
import pytest
import torch
from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.mujoco_go2 import DEFAULT_SOLIMP, MujocoGo2
from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import RandomizationCfg, VernonVecEnv


def _pair(proportions, matched_contacts=False):
    cfg = go2_cfg(
        1,
        terrain=TerrainCfg(
            levels=1, columns=1, start_levels=1, proportions=proportions
        ),
        randomization=RandomizationCfg(friction=None, added_base_mass=None),
        noise=None,
        spawn_spread=0.0,
        spawn_yaw=0.0,
    )
    env = VernonVecEnv(cfg, device="cpu")
    return env, MujocoGo2(
        cfg,
        env.terrain,
        friction=cfg.terrain.friction,
        matched_contacts=matched_contacts,
    )


def test_the_twin_steps_the_environments_robot_at_its_settings():
    env, twin = _pair((("flat", 1.0),))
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


def test_the_height_field_is_the_environments_terrain():
    env, twin = _pair((("stairs_up", 0.5), ("obstacles", 0.5)))
    terrain = env.terrain
    mujoco.mj_forward(twin.model, twin.data)
    points = np.random.default_rng(0).uniform(
        0.2, np.asarray(terrain.size) - 0.2, (200, 2)
    )
    found = np.zeros(1, dtype=np.int32)
    heights = [
        5.0
        - mujoco.mj_ray(
            twin.model,
            twin.data,
            np.array([x, y, 5.0]),
            np.array([0.0, 0.0, -1.0]),
            None,
            1,
            -1,
            found,
        )
        for x, y in points
    ]
    # Single-precision heights; the cells across a block's wall split along the same diagonal in both.
    assert (
        np.abs(
            np.array(heights) - terrain.height_at(points[:, 0], points[:, 1])
        ).max()
        < 1e-5
    )


def _swing(env, twin, hold_base=False):
    """A second of the same targets swinging 0.15 rad about the stance, from one state; with `hold_base` the base is
    held in the air, so only the servos and the legs' dynamics act."""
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
            0.15
            / env.cfg.action_scale
            * np.sin(2.0 * np.pi * 2.0 * step * env.cfg.dt + phase)
        )
        env.step(torch.tensor(actions[None], dtype=torch.float32))
        twin.step(actions)
        if hold_base:
            env.q[0, 0:7], env.v[0, 0:6] = held_q, held_v
            twin.data.qpos[0:7], twin.data.qvel[0:6] = held_qpos, held_qvel
    q, _ = twin.state()
    return env.q[0].numpy(), q


def test_open_loop_servo_targets_move_the_legs_alike_in_the_air():
    """The servos agree to a few milliradians; Vernon's servo damps by its position error at the step's end, and
    MuJoCo's joints' friction loss is a soft constraint."""
    vernon, q = _swing(*_pair((("flat", 1.0),)), hold_base=True)
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.01


def test_open_loop_servo_targets_move_both_alike_on_the_ground_but_for_mujocos_soft_feet():
    """Standing, the bases stay within centimeters and the joints within a few hundredths of a radian over the second.
    MuJoCo's Go2 stands lower by its feet's depth in the ground: Menagerie's foot `solimp` makes them soft, where
    Vernon's contacts are near-rigid, which a stiffer servo pressing the feet makes the larger gap."""
    env, twin = _pair((("flat", 1.0),))
    vernon, q = _swing(env, twin)
    assert np.linalg.norm(vernon[4:6] - q[4:6]) < 0.03
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.03
    depth = -min(c.dist for c in twin.data.contact[: twin.data.ncon])
    assert 0.008 < depth < 0.02
    assert vernon[6] - q[6] == pytest.approx(depth, abs=0.004)


def test_matched_contacts_give_the_feet_mujocos_default_impedance_and_sliding_friction_alone():
    _, twin = _pair((("flat", 1.0),), matched_contacts=True)
    model = twin.model
    assert model.opt.impratio == 1.0
    for foot in twin.feet:
        assert model.geom_condim[foot] == 3
        assert np.allclose(model.geom_solimp[foot], DEFAULT_SOLIMP)


def test_matched_contacts_keep_both_alike_on_the_ground():
    """With the feet near-rigid in both, the bases stand at one height, where Menagerie's feet put MuJoCo's 9 mm lower;
    they drift apart as far as with Menagerie's contacts, which the second's shuffling feet slipping differently
    sets."""
    env, twin = _pair((("flat", 1.0),), matched_contacts=True)
    vernon, q = _swing(env, twin)
    assert abs(vernon[6] - q[6]) < 0.002
    assert np.linalg.norm(vernon[4:6] - q[4:6]) < 0.03
    assert np.sqrt(((vernon[7:] - q[7:]) ** 2).mean()) < 0.03


def test_braced_feet_hold_where_they_stand():
    """Thighs swung toward each other press the feet inward against the ground; for two seconds no foot slides a
    millimeter, as rubber on concrete holds."""
    env, twin = _pair((("flat", 1.0),))
    env.reset()
    brace = np.zeros(env.num_actions)
    for name, sign in (("FL", -1.0), ("FR", -1.0), ("RL", 1.0), ("RR", 1.0)):
        brace[twin.joint_names.index(f"{name}_thigh_joint")] = (
            sign * 0.6 / env.cfg.action_scale
        )

    def feet():
        twin.set_state(env.q[0].numpy(), np.zeros(env.v.shape[1]))
        return np.array(
            [twin.data.geom_xpos[foot][:2].copy() for foot in twin.feet]
        )

    for _ in range(50):
        env.step(torch.tensor(brace[None], dtype=torch.float32))
    start = feet()
    for _ in range(100):
        env.step(torch.tensor(brace[None], dtype=torch.float32))
    assert np.linalg.norm(feet() - start, axis=1).max() < 1e-3
