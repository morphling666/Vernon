"""LittleDog cooked from its manifest, standing under position control in f64 and f32, and worlds of one batch
stepping independently."""

import numpy as np
import vernon_dsl as vd
from engine.physics import reference
from engine.physics.cook import add_robot
from engine.physics.template import (
    ACT_CONTROL,
    ACT_KP,
    ACT_KV,
    GRAVITY,
    MotorControl,
    TemplateBuilder,
)
from physics_harness import ASSETS, Runner

LITTLEDOG = (
    ASSETS
    / "builtin"
    / "robotics"
    / "urdf"
    / "littledog"
    / "littledog.robot.json"
)
STEPS = 60


def _standing(worlds, real):
    builder = TemplateBuilder()
    robot = add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 0.2))
    template = builder.build()
    runner = Runner(template, worlds, dt=0.02, substeps=4, real=real)
    actuators = runner.model.parameter_arrays["actuators"].copy()
    actuated = actuators[:, :, ACT_CONTROL] == MotorControl.TORQUE
    actuators[:, :, ACT_CONTROL][actuated] = MotorControl.POSITION
    actuators[:, :, ACT_KP][actuated] = 5.0
    actuators[:, :, ACT_KV][actuated] = 0.1
    runner.write_parameter("actuators", actuators)
    stand = np.zeros(template.dof_count)
    for name, link in robot.joints.items():
        if name.endswith("hip_pitch"):
            stand[template.dof_starts[link]] = 0.6
        elif name.endswith("knee"):
            stand[template.dof_starts[link]] = -1.2
    runner.set_command(stand)
    return runner, stand


def test_littledog_stands_on_its_feet_in_f64_and_f32():
    runner, stand = _standing(1, vd.f64)
    runner.run(STEPS)
    q, v = runner.q[0], runner.v[0]
    template = runner.template
    weight = GRAVITY * sum(link.mass for link in template.links)

    np.testing.assert_allclose(q[6], 0.1557, atol=2e-3)
    # The soft gains let the back knees sag, so the trunk pitches and walks a little while the legs fold.
    assert np.abs(q[4:6]).max() < 0.05
    assert reference.quaternion_matrix(q[0:4])[2, 2] > 0.99
    np.testing.assert_allclose(q[7:], stand[6:], atol=0.25)
    assert np.abs(v).max() < 0.1
    forces = runner.model.sensors.contact_forces.to_numpy()[0]
    np.testing.assert_allclose(forces[:, 2].sum(), weight, rtol=1e-2)
    assert np.abs(forces[:, 0:2].sum(axis=0)).max() < 0.05 * weight
    loaded = [
        template.links[link].name
        for link in np.flatnonzero(forces[:, 2] > 1e-6)
    ]
    assert len(loaded) == 4
    assert all(name.endswith("lower_leg") for name in loaded)

    single, _ = _standing(1, vd.f32)
    single.run(STEPS)
    np.testing.assert_allclose(single.q[0], q, atol=1e-3)
    np.testing.assert_allclose(
        single.model.sensors.contact_forces.to_numpy()[0], forces, atol=1e-2
    )


def test_worlds_of_a_batch_step_independently():
    alone, stand = _standing(1, vd.f64)
    alone.run(10)

    batch, _ = _standing(3, vd.f64)
    q = np.tile(batch.q[0], (3, 1))
    q[1, 6] = 0.5
    batch.set_state(q=q)
    command = np.tile(stand, (3, 1))
    command[1, 6:] = 0.0
    batch.set_command(command)
    batch.run(10)

    np.testing.assert_array_equal(batch.q[0], alone.q[0])
    np.testing.assert_array_equal(batch.q[2], alone.q[0])
    assert np.abs(batch.q[1] - alone.q[0]).max() > 1e-2
