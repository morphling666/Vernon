"""The quadruped reward terms (`rewards.py`) on made-up gaits, and the Go2 environment feeding them."""

import numpy as np
import pytest
import torch
from legged_lab.vernon import gait, mujoco_go2
from legged_lab.vernon import rewards as terms
from legged_lab.vernon.go2 import go2_cfg
from legged_lab.vernon.terrain import HeightLookup, TerrainCfg, generate
from legged_lab.vernon.vec_env import VernonVecEnv

DT = 0.02
DIAGONALS = ((0, 3), (1, 2))


def _walk(pattern, steps):
    """Feet phases after `steps` steps of a gait whose step k contacts are `pattern(k)` (four bools)."""
    phases = terms.FeetPhases(1, 4, torch.device("cpu"))
    rewards = []
    for k in range(steps):
        contact = torch.tensor([pattern(k)])
        phases.update(contact, torch.zeros(1, 4), DT)
        rewards.append(float(terms.trot(phases, DIAGONALS)))
    return phases, np.asarray(rewards)


def _trot(k):
    # 0.4 s cycles: FL and RR down for 0.2 s, then FR and RL.
    first = (k // 10) % 2 == 0
    return [first, not first, not first, first]


def _pace(k):
    left = (k // 10) % 2 == 0
    return [left, not left, left, not left]


def test_a_trot_keeps_its_diagonals_in_step_and_a_pace_does_not():
    phases, trot = _walk(_trot, 100)
    _, pace = _walk(_pace, 100)
    # The contact filter holds a lifted foot down one step, so a diagonal's phase times trail the other's by a step.
    assert trot[40:].mean() > 0.9
    assert pace[40:].mean() < trot[40:].mean() - 0.3
    # The filter's step moves from each swing to its stance.
    assert torch.allclose(phases.last_air_time, torch.full((1, 4), 9 * DT))
    assert torch.allclose(phases.last_contact_time, torch.full((1, 4), 11 * DT))
    assert float(terms.air_time_variance(phases)) == pytest.approx(
        0.0, abs=1e-9
    )


def test_a_landing_swing_earns_its_time_past_the_threshold_up_to_the_cap():
    phases = terms.FeetPhases(1, 1, torch.device("cpu"))
    earned = 0.0
    for k in range(40):
        phases.update(torch.tensor([[k >= 20]]), torch.zeros(1, 1), DT)
        earned += float(terms.feet_air_time(phases, 0.15, 0.25))
    # One landing after a 0.4 s swing, capped at 0.25.
    assert earned == pytest.approx(0.25 - 0.15)


def test_a_2_hz_trot_runs_no_phase_over_its_bound_and_a_1_hz_one_does():
    fast, _ = _walk(_trot, 100)
    overrun = []
    phases = terms.FeetPhases(1, 4, torch.device("cpu"))
    for k in range(100):
        first = (k // 25) % 2 == 0
        phases.update(
            torch.tensor([[first, not first, not first, first]]),
            torch.zeros(1, 4),
            DT,
        )
        overrun.append(float(terms.phase_overrun(phases, 0.25)))
    assert float(terms.phase_overrun(fast, 0.25)) == 0.0
    # Each 0.5 s phase runs 0.25 s over; the step the filter moves from a swing to a stance cancels over the feet.
    assert max(overrun) == pytest.approx(4 * (25 * DT - 0.25), abs=1e-5)


def test_the_swing_apex_is_the_highest_a_foot_cleared_over_its_swing():
    phases = terms.FeetPhases(1, 1, torch.device("cpu"))
    heights = [0.0] * 5 + [0.02, 0.06, 0.09, 0.05, 0.01] + [0.0] * 5
    for k, h in enumerate(heights):
        phases.update(torch.tensor([[h == 0.0]]), torch.tensor([[h]]), DT)
    assert float(phases.last_apex) == pytest.approx(0.09)


def test_a_planted_foot_is_not_held_to_the_swing_height_and_a_swinging_one_is():
    clearance = torch.tensor([[0.0, 0.08, 0.0]])
    velocity = torch.tensor(
        [[[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 0.0, 0.0]]]
    )
    penalty = terms.swing_clearance(clearance, velocity, 0.08)
    assert float(penalty) == pytest.approx(0.08**2 * np.tanh(2.0))


def test_a_foot_pushed_sideways_stumbles_and_a_shin_on_the_ground_counts():
    forces = torch.tensor([[[10.0, 0.0, 100.0], [60.0, 0.0, 10.0]]])
    assert terms.feet_stumble(forces).tolist() == [1.0]
    assert terms.feet_stumble(forces[:, :1]).tolist() == [0.0]
    clearance = torch.tensor([[0.0, 0.05]])
    assert terms.shin_contact(forces, clearance, 1.0).tolist() == [1.0]


def test_the_device_height_lookup_is_the_terrains():
    terrain = generate(
        TerrainCfg(levels=2, columns=2, tile=4.0, border=1.0, start_levels=1)
    )
    rng = np.random.default_rng(0)
    width, depth = terrain.size
    x, y = rng.uniform(0.0, width, 500), rng.uniform(0.0, depth, 500)
    lookup = HeightLookup(terrain, torch.device("cpu"))
    assert np.allclose(
        lookup(torch.tensor(x), torch.tensor(y)).numpy(),
        terrain.height_at(x, y),
        atol=1e-5,
    )


def test_gait_metrics_read_a_trot():
    steps = 200
    feet = np.array([_trot(k) for k in range(steps)])
    swing = np.sin(np.pi * ((np.arange(steps) % 10) + 0.5) / 10.0) * 0.08
    clearance = np.where(feet, 0.0, swing[:, None])
    q = np.zeros((steps, 19))
    q[:, 0] = 1.0
    metrics = gait.gait_metrics(
        feet,
        clearance,
        np.full(steps, 0.3),
        q,
        np.tile([0.5, 0.0, 0.0], (steps, 1)),
        np.full(steps, 50.0),
        np.full(steps, 40.0),
        15.0,
        DT,
    )
    assert metrics["footfalls_per_s"] == pytest.approx(2.5, rel=0.05)
    assert metrics["duty_factor"] == pytest.approx(0.5)
    assert metrics["diagonal_sync"] == 1.0
    assert metrics["clearance_m"] == pytest.approx(0.08, abs=0.002)
    assert metrics["cost_of_transport"] == pytest.approx(
        50.0 / (15.0 * 9.80665 * 0.5), rel=1e-3
    )
    assert metrics["passive_w"] == pytest.approx(40.0)
    assert gait.misses(metrics) == []


def test_passive_power_prices_the_mjcfs_joint_losses():
    damping, frictionloss = mujoco_go2.joint_losses()
    assert damping.shape == (12,) and np.allclose(damping, 2.0)
    assert np.allclose(frictionloss, 0.2)
    v = np.full((3, 12), -2.0)
    assert np.allclose(
        gait.passive_power(v, damping, frictionloss),
        12 * (2.0 * 4.0 + 0.2 * 2.0),
    )


@pytest.fixture(scope="module")
def env(app):
    flat = TerrainCfg(
        proportions=(("flat", 1.0),), levels=1, columns=1, start_levels=1
    )
    env = VernonVecEnv(
        go2_cfg(4, terrain=flat, spawn_spread=0.0, spawn_yaw=0.0, sensors=None),
        app,
    )
    yield env
    env.close()


def test_the_feet_are_their_spheres_and_a_standing_go2_rests_on_them(env):
    assert torch.allclose(env.foot_radius, torch.full((4,), 0.022))
    assert torch.allclose(
        env.foot_center,
        torch.tensor([-0.002, 0.0, -0.213]).expand(4, 3),
        atol=1e-6,
    )
    assert env.diagonals == DIAGONALS
    assert len(env.hips) == 4
    env.reset()
    env.set_commands(torch.zeros(4, 3))
    for _ in range(25):
        _, _, _, extras = env.step(torch.zeros(4, env.num_actions))
    # Menagerie's soft feet sink a little under the standing robot.
    assert torch.all((env.clearance > -0.02) & (env.clearance < 0.005))
    assert env.phases.contact.all()
    assert 0.24 < float(extras["log"]["Gait/base_height_m"]) < 0.31
    assert float(extras["log"]["Gait/duty"]) == 1.0


def test_every_step_logs_every_weighted_term_and_only_those(env):
    env.reset()
    _, _, _, extras = env.step(torch.zeros(4, env.num_actions))
    weighted = {name for name, scale in vars(env.cfg.rewards).items() if scale}
    logged = {
        key.split("/")[1]
        for key in extras["log"]
        if key.startswith("Episode_Reward/")
    }
    assert logged == weighted
    # No episode ended this step, so the episodes' keys hold no values.
    assert extras["log"]["Episode_Reward/trot"].numel() == 0


def test_a_share_of_commands_asks_the_robot_to_stand(env):
    still = []
    for _ in range(100):
        env.resample_commands(torch.arange(4))
        still.append((env.commands.norm(dim=1) == 0.0).float())
    share = float(torch.cat(still).mean())
    assert share == pytest.approx(env.cfg.still_fraction, abs=0.05)
