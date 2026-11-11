import math

import pytest
import torch
from legged_lab.vernon.littledog import littledog_cfg
from legged_lab.vernon.vec_env import VernonVecEnv


@pytest.fixture(scope="module")
def env():
    return VernonVecEnv(littledog_cfg(4), device="cpu")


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
