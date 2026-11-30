import numpy as np
import pytest
import torch
from engine.physics.template import (
    ACT_EFFORT,
    ACT_KP,
    ACT_KV,
    MAT_DISSIPATION,
    MAT_STIFFNESS,
    ShapeKind,
)
from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.terrain import TerrainCfg
from legged_lab.vernon.vec_env import RandomizationCfg, VernonVecEnv

TERRAIN = TerrainCfg(
    levels=3,
    columns=2,
    tile=4.0,
    border=1.0,
    start_levels=3,
    proportions=(("stairs_up", 0.5), ("slope", 0.5)),
)


@pytest.fixture(scope="module")
def env(app):
    env = VernonVecEnv(
        go2_cfg(4, terrain=TERRAIN, spawn_spread=0.0, sensors=None),
        app,
    )
    yield env
    env.close()


def _still(env, steps):
    for _ in range(steps):
        result = env.step(torch.zeros(env.num_envs, env.num_actions))
    return result


def test_go2_stands_on_the_platform_of_its_tile(env):
    env.reset()
    _, _, dones, _ = _still(env, 25)
    assert not dones.any()
    origins = env.origins[env.levels, env.columns]
    assert torch.allclose(env.q[:, 4:6], origins[:, 0:2], atol=0.05)
    standing = env.q[:, 6] - origins[:, 2]
    assert torch.all((standing > 0.24) & (standing < 0.31)), standing
    assert (env.gravity_b[:, 2] < -0.99).all()


def test_a_steps_reward_is_clipped_at_zero_but_its_terms_are_logged_as_they_are(
    env,
):
    env.reset()
    sums = []
    for _ in range(5):
        before = {
            name: value.clone() for name, value in env.episode_sums.items()
        }
        # Flailing targets make the penalties outweigh the tracking reward.
        _, rewards, _, _ = env.step(
            5.0 * torch.randn(env.num_envs, env.num_actions)
        )
        assert (rewards >= 0.0).all()
        sums.append(
            sum(env.episode_sums[name] - before[name] for name in before)
        )
    assert (torch.stack(sums) < 0.0).any()


def test_the_scan_reads_the_platform_under_the_base_and_the_critic_alone_sees_it(
    env,
):
    env.reset()
    observations, _, _, _ = _still(env, 2)
    origins = env.origins[env.levels, env.columns]
    # Every ray of the 1.6 m by 1 m grid lands on the 3 m platform of the robot's tile.
    assert torch.allclose(
        env.heights, origins[:, 2:3].expand_as(env.heights), atol=1e-5
    )
    rays = env.cfg.scan.rays().shape[0]
    # The policy observes the base's linear velocity, so the critic adds only the scan.
    assert observations["policy"].shape == (4, 48)
    assert observations["critic"].shape == (4, 48 + rays)
    assert torch.equal(observations["critic"][:, :48], observations["policy"])
    assert torch.allclose(observations["policy"][:, 0:3], env.lin_vel_b * 2.0)
    expected = (env.q[:, 6:7] - env.cfg.base_height - origins[:, 2:3]).clamp(
        -1, 1
    ) * 5.0
    assert torch.allclose(
        observations["critic"][:, -rays:],
        expected.float().expand(4, rays),
        atol=1e-4,
    )


def test_the_curriculum_moves_robots_by_how_far_they_walked(env):
    env.reset()
    _still(env, 2)
    env.levels[:] = torch.tensor((0, 1, 2, 1))
    env.commands[:] = torch.tensor((1.0, 0.0, 0.0))
    env.commands[3] = 0.0
    # Robots 0 and 2 walked past their tile's edge, robot 1 stood where it was sent to walk, robot 3 was sent nowhere.
    env.spawn_xy[0, 0] -= 3.0
    env.spawn_xy[2, 1] -= 3.0
    env.episode_length_buf[:] = env.max_episode_length - 1
    _, _, dones, extras = env.step(torch.zeros(4, env.num_actions))
    assert dones.all()
    assert env.levels[0] == 1
    assert env.levels[1] == 0
    assert 0 <= int(env.levels[2]) < TERRAIN.levels
    assert env.levels[3] == 1
    assert extras["log"]["Curriculum/terrain_level"] == pytest.approx(
        env.levels.float().mean()
    )
    origins = env.origins[env.levels, env.columns]
    assert torch.allclose(
        env.q[:, 4:7],
        origins + torch.tensor((0.0, 0.0, env.cfg.base_height)).double(),
        atol=0.05,
    )


def test_a_robot_leaving_the_grid_times_out_unfailed(env):
    env.reset()
    _still(env, 2)
    env.q[2, 4] = 0.3
    _, _, dones, extras = env.step(torch.zeros(4, env.num_actions))
    assert dones.tolist() == [0, 0, 1, 0]
    assert extras["time_outs"].tolist() == [False, False, True, False]
    assert extras["log"]["Episode/terminated"] == 0.0


def test_gains_are_drawn_per_joint_and_the_torques_stay_within_the_motors_limits(
    env,
):
    low, high = env.cfg.randomization.gain_scale
    for gains, nominal, field in (
        (env.kp, env.cfg.kp, ACT_KP),
        (env.kv, env.cfg.kv, ACT_KV),
    ):
        assert torch.all((gains >= low * nominal) & (gains <= high * nominal))
        assert gains.std() > 0.0
        assert torch.allclose(env.actuators[..., field].float(), gains)
    assert sorted(
        set(env.actuators[0, :, ACT_EFFORT].tolist())
    ) == pytest.approx([23.7, 45.43])
    env.command_storage[:, 6:] += 10.0
    assert torch.all(env.torques().abs() <= env.effort + 1e-6)
    env.reset()


def test_each_worlds_feet_take_their_stiffness_damped_critically_and_the_rest_stays_rigid(
    env,
):
    def storage(name):
        return torch.from_dlpack(env.worlds.storage(name))

    low, high = env.cfg.randomization.foot_stiffness
    assert torch.all((env.foot_stiffness >= low) & (env.foot_stiffness <= high))
    shape_world = storage("shapes.world").long()
    shape_body = storage("shapes.body").long()
    material = storage("shapes.material").long()
    materials = storage("materials").double()
    robots = sorted(
        env.worlds.articulations(), key=lambda robot: robot["world"]
    )
    row = robots[0]["row"]
    # Base mass randomization comes after: the feet share the robot's nominal weight.
    nominal = float(
        storage("parameters.inertia")[row, : len(env.link_names), 0].sum()
    ) - float(env.added_base_mass[0])
    for w, robot in enumerate(robots):
        feet = {robot["links"][k]["body"] for k in env.feet.tolist()}
        bodies = {link["body"] for link in robot["links"]}
        mine = (shape_world == w) & (storage("shapes.active") != 0)
        on_feet = mine & torch.tensor(
            [int(b) in feet for b in shape_body.tolist()]
        )
        on_feet &= storage("shapes.kind") == int(ShapeKind.SPHERE)
        others = mine & torch.tensor(
            [int(b) in bodies - feet for b in shape_body.tolist()]
        )
        assert on_feet.sum() == 4 and others.any()
        k = env.foot_stiffness[w].double()
        assert torch.allclose(
            materials[material[on_feet], MAT_STIFFNESS], k.expand(4)
        )
        tau = 2.0 * np.sqrt(nominal / 4.0 / float(k))
        assert torch.allclose(
            materials[material[on_feet], MAT_DISSIPATION],
            torch.tensor(tau, dtype=torch.float64).expand(4),
            rtol=1e-4,
        )
        assert torch.all(materials[material[others], MAT_STIFFNESS] == 0.0)


def test_pushes_throw_the_bases_and_sensors_blur_only_the_policy(app):
    cfg = go2_cfg(
        2,
        terrain=TERRAIN,
        randomization=RandomizationCfg(push_seconds=0.04, push_speed=1.0),
    )
    env = VernonVecEnv(cfg, app)
    observations, _, _, _ = env.step(torch.zeros(2, env.num_actions))
    assert env.v[:, 3:5].abs().max() < 0.3
    clean = observations["critic"][:, :48]
    blur = (observations["policy"] - clean).abs()
    assert blur.max() > 0.0
    # The estimate and the gyro read near the state, as they are scaled; the commands and actions are exact.
    assert torch.all(blur[:, 0:3] < 0.3 * 2.0)
    assert torch.all(blur[:, 3:6] < 0.4 * 0.25)
    assert torch.all(blur[:, 9:12] == 0.0)
    assert torch.all(blur[:, 36:48] == 0.0)
    env.step(torch.zeros(2, env.num_actions))
    assert env.v[:, 3:5].abs().max() > 0.3


def test_the_estimator_follows_a_standing_and_pushed_base(app):
    """Standing, the feet's centers hold still and their sensors read stance; pushed, the base slides and the
    estimate follows it from the IMU and the feet that hold."""
    flat = TerrainCfg(
        proportions=(("flat", 1.0),), levels=1, columns=1, start_levels=1
    )
    env = VernonVecEnv(
        go2_cfg(4, terrain=flat, spawn_spread=0.0, spawn_yaw=0.0),
        app,
    )
    stance = torch.zeros(4, env.num_actions)
    for _ in range(50):
        env.step(stance)
    truth = env._truth()
    assert truth.foot_velocities.norm(dim=2).max() < 0.05
    assert env.sensing.contacts.float().mean() > 0.9
    assert (env.sensing.velocity - env.v[:, 3:6].float()).abs().max() < 0.1
    env.v[:, 3] = 0.5
    errors = []
    for _ in range(10):
        env.step(stance)
        errors.append(
            (env.sensing.velocity - env.v[:, 3:6].float()).norm(dim=1).max()
        )
    assert max(errors) < 0.25


def test_a_heightmap_is_placed_before_the_worlds_are_held(env):
    with pytest.raises(ValueError, match="before holding"):
        env.worlds.add_heightmap(
            "late",
            np.zeros((2, 2), dtype=np.float32),
            (1.0, 1.0),
            (0.0, 0.0, 0.0),
            1.0,
        )
