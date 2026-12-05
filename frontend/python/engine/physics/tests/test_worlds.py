"""The engine's scene batch (`libvcore.physics.Worlds`) on the CPU: LittleDog spawned from its scene stands under
position control on its feet, and the worlds of one batch step independently."""

from pathlib import Path

import numpy as np
import pytest
from engine import libvcore
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    GRAVITY,
    MotorControl,
)

SCENE = (
    Path(__file__).resolve().parents[5]
    / "assets"
    / "builtin"
    / "robotics"
    / "scenes"
    / "littledog_flat.scene.json"
)
STEP = 0.005
STANCE = {"hip_pitch": 0.6, "knee": -1.2}


def _standing(app, count: int):
    """`count` worlds of the scene held at STEP, each robot commanded to STANCE; per world its robot's row and
    layout."""
    worlds = libvcore.physics.Worlds(app, str(SCENE), count)
    worlds.hold(STEP)
    robots = sorted(worlds.articulations(), key=lambda robot: robot["world"])
    actuators = np.asarray(worlds.storage("parameters.actuators"))
    command = np.asarray(worlds.storage("control.command"))
    for robot in robots:
        for link in robot["links"]:
            if not link["actuated"]:
                continue
            dof = (robot["row"], link["dof"])
            actuators[dof + (ACT_CONTROL,)] = MotorControl.POSITION
            actuators[dof + (ACT_KP,)] = 20.0
            actuators[dof + (ACT_KV,)] = 0.5
            command[dof] = next(
                (
                    angle
                    for suffix, angle in STANCE.items()
                    if link["joint"].endswith(suffix)
                ),
                0.0,
            )
    return worlds, robots


def test_littledog_stands_on_its_four_feet(app):
    worlds, (robot,) = _standing(app, 1)
    worlds.step(240)
    row, links = robot["row"], robot["links"]
    q = np.asarray(worlds.storage("tree_state.q"))[row, : robot["configs"]]
    v = np.asarray(worlds.storage("tree_state.v"))[row, : robot["dofs"]]
    rotation_zz = 1.0 - 2.0 * (q[1] ** 2 + q[2] ** 2)
    assert 0.12 < q[6] < 0.2
    assert rotation_zz > 0.99
    assert np.abs(q[4:6]).max() < 0.05
    assert np.abs(v).max() < 0.1

    masses = np.asarray(worlds.storage("parameters.inertia"))[
        row, : len(links), 0
    ]
    weight = GRAVITY * masses.sum()
    forces = np.asarray(worlds.storage("sensors.contact_forces"))[
        row, : len(links)
    ]
    np.testing.assert_allclose(forces[:, 2].sum(), weight, rtol=2e-2)
    assert np.abs(forces[:, 0:2].sum(axis=0)).max() < 0.05 * weight
    loaded = [links[i]["name"] for i in np.flatnonzero(forces[:, 2] > 1e-6)]
    assert len(loaded) == 4
    assert all(name.endswith("lower_leg") for name in loaded)
    worlds.release()


def test_a_height_scan_and_scene_queries_read_the_ground(app):
    worlds = libvcore.physics.Worlds(app, str(SCENE), 2)
    worlds.hold(STEP)
    base = worlds.articulations()[0]["links"][0]["name"]
    worlds.release()
    grid = np.stack(np.meshgrid([-0.2, 0.0, 0.2], [-0.1, 0.1]), axis=-1)
    rays = np.concatenate([grid.reshape(-1, 2), np.zeros((6, 1))], axis=1)
    worlds.height_scan(base, rays)
    worlds.hold(STEP)
    worlds.step(4)
    robots = worlds.articulations()
    heights = np.asarray(worlds.storage("sensors.heights"))
    assert heights.shape[1] == 6
    for robot in robots:
        np.testing.assert_allclose(heights[robot["row"]], 0.0, atol=1e-9)

    n = 2
    hits = worlds.query(
        kinds=np.array([-1, 0], dtype=np.int32),
        worlds=np.array([0, 1], dtype=np.uint32),
        sizes=np.array([[0.0, 0.0, 0.0], [0.05, 0.0, 0.0]]),
        origins=np.array([[2.0, 2.0, 1.0], [2.0, 2.0, 1.0]]),
        rotations=np.tile([1.0, 0.0, 0.0, 0.0], (n, 1)),
        directions=np.tile([0.0, 0.0, -1.0], (n, 1)),
        distances=np.full(n, 5.0),
        masks=np.full(n, -1, dtype=np.int32),
    )
    assert hits["hit"].all()
    np.testing.assert_allclose(hits["distance"], [1.0, 0.95], atol=1e-9)
    np.testing.assert_allclose(hits["normal"], [[0.0, 0.0, 1.0]] * n, atol=1e-9)
    assert (hits["triangle"] == -1).all()
    worlds.release()


def test_a_pair_budget_holds_the_worlds_in_a_tier_with_room_for_it(app):
    rows = {}
    for pairs in (0, 300):
        worlds = libvcore.physics.Worlds(app, str(SCENE), 1)
        worlds.hold(STEP, pairs=pairs)
        rows[pairs] = np.asarray(worlds.storage("model.wrench")).shape[0]
        worlds.release()
    assert rows[300] > rows[0]

    worlds = libvcore.physics.Worlds(app, str(SCENE), 1)
    with pytest.raises(Exception, match="5000 candidate pairs"):
        worlds.hold(STEP, pairs=5000)
    worlds.hold(STEP)
    worlds.release()


def test_a_delayed_command_acts_after_its_latency_as_one_written_then_would(
    app,
):
    worlds, robots = _standing(app, 2)
    command = np.asarray(worlds.storage("control.command"))
    previous = np.asarray(worlds.storage("control.previous"))
    delay = np.asarray(worlds.storage("control.delay"))
    worlds.step(40)
    late, delayed = (robot["row"] for robot in robots)
    bent = command[late].copy()
    knees = [
        link["dof"]
        for link in robots[0]["links"]
        if link["joint"].endswith("knee")
    ]
    bent[knees] -= 0.3
    # Written now 2.4 steps delayed, which rounds to 2, and written 2 steps later to act at once.
    previous[delayed] = command[delayed]
    command[delayed] = bent
    delay[delayed] = 2.4 * STEP
    worlds.step(1)
    assert abs(delay[delayed] - 1.4 * STEP) < 1e-12
    worlds.step(1)
    command[late] = bent
    worlds.step(20)
    q = np.asarray(worlds.storage("tree_state.q"))
    configs = robots[0]["configs"]
    np.testing.assert_array_equal(q[late, :configs], q[delayed, :configs])
    assert delay[delayed] == 0.0
    worlds.release()


def test_worlds_of_a_batch_step_independently(app):
    alone, (robot,) = _standing(app, 1)
    alone.step(40)
    expected = np.asarray(alone.storage("tree_state.q"))[
        robot["row"], : robot["configs"]
    ].copy()

    batch, robots = _standing(app, 3)
    q = np.asarray(batch.storage("tree_state.q"))
    q[robots[1]["row"], 6] += 0.3
    batch.step(40)
    for w in (0, 2):
        np.testing.assert_array_equal(
            q[robots[w]["row"], : robot["configs"]], expected
        )
    assert (
        np.abs(q[robots[1]["row"], : robot["configs"]] - expected).max() > 1e-2
    )
