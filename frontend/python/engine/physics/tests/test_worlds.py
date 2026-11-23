"""The engine's scene batch (`libvcore.physics.Worlds`) on the CPU: LittleDog spawned from its scene stands under
position control on its feet, and the worlds of one batch step independently."""

from pathlib import Path

import numpy as np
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


def _standing(count: int):
    """`count` worlds of the scene held at STEP, each robot commanded to STANCE; per world its robot's row and
    layout."""
    worlds = libvcore.physics.Worlds(str(SCENE), count, "cpu")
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


def test_littledog_stands_on_its_four_feet():
    worlds, (robot,) = _standing(1)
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


def test_worlds_of_a_batch_step_independently():
    alone, (robot,) = _standing(1)
    alone.step(40)
    expected = np.asarray(alone.storage("tree_state.q"))[
        robot["row"], : robot["configs"]
    ].copy()

    batch, robots = _standing(3)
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
