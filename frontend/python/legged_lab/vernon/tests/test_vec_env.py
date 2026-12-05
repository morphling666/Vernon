import math

import pytest
import torch
from engine.physics.template import MAT_FRICTION
from legged_lab.vernon.littledog import littledog_cfg
from legged_lab.vernon.vec_env import RandomizationCfg, VernonVecEnv


@pytest.fixture(scope="module")
def env(app):
    env = VernonVecEnv(littledog_cfg(4), app)
    yield env
    env.close()


def _still(env, steps):
    for _ in range(steps):
        observations, rewards, dones, extras = env.step(
            torch.zeros(env.num_envs, env.num_actions)
        )
    return observations, rewards, dones, extras


def test_observations_cover_the_policy_and_the_privileged_critic(env):
    observations = env.reset()
    assert observations["policy"].shape == (4, 45)
    assert observations["critic"].shape == (4, 48)
    assert torch.equal(observations["critic"][:, 3:], observations["policy"])


def test_zero_actions_hold_the_stance_without_ending_an_episode(env):
    env.reset()
    observations, rewards, dones, _ = _still(env, 50)
    assert not dones.any()
    assert torch.isfinite(observations["policy"]).all()
    assert (env.q[:, 6] > 0.12).all()
    assert (env.gravity_b[:, 2] < -0.99).all()
    assert torch.equal(env.episode_length_buf, torch.full((4,), 50))


def test_a_tipped_robot_ends_its_episode_and_restarts_at_rest(env):
    env.reset()
    _still(env, 5)
    q = env.q.clone()
    half = math.pi / 4
    q[1, 0:4] = torch.tensor((math.cos(half), math.sin(half), 0.0, 0.0))
    env.q.copy_(q)
    _, rewards, dones, extras = env.step(torch.zeros(4, env.num_actions))
    assert dones.tolist() == [0, 1, 0, 0]
    assert not extras["time_outs"].any()
    assert rewards[1] < rewards[0]
    assert env.episode_length_buf[1] == 0
    assert env.q[1, 0:4].tolist() == [1.0, 0.0, 0.0, 0.0]
    assert env.q[1, 6] == pytest.approx(env.cfg.base_height)
    assert extras["log"]["Episode/terminated"] == 1.0


def test_an_episode_times_out_at_its_length(env):
    env.reset()
    env.episode_length_buf[2] = env.max_episode_length - 1
    _, _, dones, extras = env.step(torch.zeros(4, env.num_actions))
    assert dones.tolist() == [0, 0, 1, 0]
    assert extras["time_outs"].tolist() == [False, False, True, False]
    assert env.episode_length_buf[2] == 0


def test_each_world_draws_its_friction_into_material_rows_of_its_own_and_its_mass_into_both_inertia_rows(
    env,
):
    def storage(name):
        return torch.from_dlpack(env.worlds.storage(name))

    shape_world = storage("shapes.world")
    robot = (storage("shapes.active") != 0) & (storage("shapes.body") >= 0)
    rows = storage("shapes.material")[robot].long()
    worlds = shape_world[robot].long()
    materials = storage("materials")
    for w in range(4):
        mine = rows[worlds == w].unique()
        assert not set(mine.tolist()) & set(rows[worlds != w].tolist())
        assert torch.allclose(
            materials[mine, MAT_FRICTION],
            env.friction[w].double().expand(mine.numel()),
        )
    ground = storage("shapes.material")[
        ~robot & (storage("shapes.active") != 0)
    ].long()
    assert torch.all(materials[ground, MAT_FRICTION] == 0.5)
    low, high = env.cfg.randomization.friction
    assert torch.all((env.friction >= low) & (env.friction <= high))

    robots = sorted(
        env.worlds.articulations(), key=lambda robot: robot["world"]
    )
    bases = torch.tensor([robot["links"][0]["body"] for robot in robots])
    tree = storage("parameters.inertia")[[robot["row"] for robot in robots], 0]
    expected = 1.8 + env.added_base_mass.double()
    assert torch.allclose(tree[:, 0], expected)
    assert torch.equal(storage("model.inertia")[bases], tree)


def test_a_world_slides_by_its_own_friction(app):
    cfg = littledog_cfg(
        2,
        randomization=RandomizationCfg(
            friction=(0.05, 1.5), added_base_mass=None
        ),
        seed=5,
    )
    env = VernonVecEnv(cfg, app)
    assert abs(float(env.friction[0] - env.friction[1])) > 0.3
    _still(env, 10)
    start = env.q[:, 4].clone()
    env.v[:, 3] = 0.6
    _still(env, 25)
    slid = env.q[:, 4] - start
    assert int(slid.argmax()) == int(env.friction.argmin())
    assert float(slid.max() - slid.min()) > 0.01
