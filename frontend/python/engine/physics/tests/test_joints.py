"""Joints against analytic motion: a pendulum's period, joint stops, dry friction, implicit damping and actuators, in
f64."""

import numpy as np
from engine.physics.template import (
    GRAVITY,
    Actuator,
    JointDynamics,
    JointType,
    Motor,
    MotorControl,
    TemplateBuilder,
)
from physics_harness import Runner
from scipy.integrate import solve_ivp

LENGTH = 0.5
MASS = 1.0
SPIN = 1e-3  # the arm's inertia about its center


def _pendulum(center, **joint):
    """A point-like mass on an arm about the world's y axis, at `center` from the pivot."""
    builder = TemplateBuilder()
    builder.add_link(
        "arm",
        -1,
        JointType.REVOLUTE,
        mass=MASS,
        inertia=(SPIN, SPIN, SPIN),
        center=center,
        axis=(0, 1, 0),
        **joint,
    )
    return builder.build()


def _slider(mass=2.0, gravity=(0.0, 0.0, 0.0), **joint):
    builder = TemplateBuilder()
    builder.add_link(
        "slider",
        -1,
        JointType.PRISMATIC,
        mass=mass,
        inertia=(0.01, 0.01, 0.01),
        axis=(1, 0, 0),
        **joint,
    )
    return builder.build(gravity=gravity)


def test_pendulum_swings_at_its_small_angle_period():
    runner = Runner(_pendulum((0.0, 0.0, -LENGTH)), dt=0.001)
    runner.set_state(q=[0.05])
    angles = []
    runner.run(3500, each=lambda _: angles.append(runner.q[0, 0]))
    angles = np.array(angles)
    crossings = np.flatnonzero(np.sign(angles[1:]) != np.sign(angles[:-1]))
    # Interpolated zero crossings, half a period apart.
    times = (
        crossings
        + angles[crossings] / (angles[crossings] - angles[crossings + 1])
    ) * runner.h
    period = 2.0 * np.mean(np.diff(times))
    inertia = SPIN + MASS * LENGTH * LENGTH
    np.testing.assert_allclose(
        period,
        2.0 * np.pi * np.sqrt(inertia / (MASS * GRAVITY * LENGTH)),
        rtol=5e-3,
    )
    assert np.abs(angles).max() < 0.0505


def test_joint_stop_holds_a_falling_arm_at_its_limit():
    runner = Runner(_pendulum((LENGTH, 0.0, 0.0), limit=(-0.3, 0.3)), dt=0.005)
    angles = []
    runner.run(200, each=lambda _: angles.append(runner.q[0, 0]))
    assert max(angles) < 0.3 + 2e-3
    assert abs(angles[-1] - 0.3) < 2e-3
    assert abs(runner.v[0, 0]) < 1e-2


def test_dry_friction_holds_a_load_below_it_and_slips_above_it():
    load = MASS * GRAVITY * LENGTH
    held = Runner(
        _pendulum(
            (LENGTH, 0.0, 0.0), dynamics=JointDynamics(frictionloss=2.0 * load)
        ),
        dt=0.005,
    )
    held.run(100)
    assert abs(held.q[0, 0]) < 1e-3

    friction = 0.4 * load
    slipping = Runner(
        _pendulum(
            (LENGTH, 0.0, 0.0), dynamics=JointDynamics(frictionloss=friction)
        ),
        dt=0.001,
    )
    steps = 100
    slipping.run(steps)
    acceleration = (load - friction) / (SPIN + MASS * LENGTH * LENGTH)
    np.testing.assert_allclose(
        slipping.q[0, 0],
        0.5 * acceleration * (steps * slipping.h) ** 2,
        rtol=3e-2,
    )


def test_implicit_damping_slows_the_velocity_geometrically():
    mass, armature, damping = 2.0, 0.5, 40.0
    runner = Runner(
        _slider(
            mass, dynamics=JointDynamics(armature=armature, damping=damping)
        ),
        dt=0.01,
    )
    runner.set_state(v=[1.0])
    steps = 20
    runner.run(steps)
    inertia = mass + armature
    np.testing.assert_allclose(
        runner.v[0, 0],
        (inertia / (inertia + runner.h * damping)) ** steps,
        rtol=1e-12,
    )


def test_position_actuator_settles_on_its_command():
    motor = Motor(control=MotorControl.POSITION, kp=100.0, kv=20.0)
    runner = Runner(_slider(1.0, actuator=Actuator(motor)), dt=0.01)
    runner.set_command([0.2])
    runner.run(300)
    assert abs(runner.q[0, 0] - 0.2) < 1e-4


def test_stiff_drive_on_a_light_link_is_implicit_and_does_not_chatter():
    # h kv / m = 100 and h^2 kp / m = 400: an explicit drive diverges within a few steps.
    mass, kp, kv = 1e-3, 4000.0, 10.0
    motor = Motor(control=MotorControl.POSITION, kp=kp, kv=kv)
    runner = Runner(_slider(mass, actuator=Actuator(motor)), dt=0.01)
    runner.set_command([0.2])
    q, v = [], []
    runner.run(
        50, each=lambda _: (q.append(runner.q[0, 0]), v.append(runner.v[0, 0]))
    )
    q, v = np.array(q), np.array(v)
    # Backward Euler of m v' = kp (c - q') - kv v': each step's velocity is its position's change.
    np.testing.assert_allclose(v[1:], np.diff(q) / runner.h, atol=1e-9)
    assert np.all(np.diff(q) >= -1e-12) and q.max() < 0.2 + 1e-9
    assert abs(q[-1] - 0.2) < 1e-6


def test_actuator_force_is_clamped_by_its_range_and_effort_limit():
    motor = Motor(control=MotorControl.POSITION, kp=1000.0, effort_limit=5.0)
    runner = Runner(
        _slider(
            1.0, actuator=Actuator(motor, gear=2.0, control_range=(-0.1, 0.1))
        ),
        dt=0.01,
    )
    runner.set_command([1.0])
    runner.run()
    # Through a gear of 2, the effort limit is the motor's, and the joint sees twice it.
    np.testing.assert_allclose(runner.dynamics("applied")[0, 0], 10.0)

    weak = Motor(control=MotorControl.POSITION, kp=10.0, effort_limit=5.0)
    runner = Runner(
        _slider(1.0, actuator=Actuator(weak, control_range=(-0.1, 0.1))),
        dt=0.01,
    )
    runner.set_command([1.0])
    runner.run()
    np.testing.assert_allclose(runner.dynamics("applied")[0, 0], 10.0 * 0.1)


def test_dc_motor_loses_torque_with_speed():
    motor = Motor(
        control=MotorControl.TORQUE,
        effort_limit=10.0,
        saturation=8.0,
        velocity_limit=20.0,
    )
    runner = Runner(_slider(1.0, actuator=Actuator(motor)), dt=0.01)
    runner.set_state(v=[10.0])
    runner.set_command([10.0])
    runner.run()
    np.testing.assert_allclose(
        runner.dynamics("applied")[0, 0],
        8.0 * (1.0 - 10.0 / 20.0),
    )


def _double_pendulum_rates(_, state):
    """Absolute angles from the downward vertical of two unit point masses on unit massless arms."""
    a, b, da, db = state
    gap = a - b
    mass = np.array([[2.0, np.cos(gap)], [np.cos(gap), 1.0]])
    force = np.array(
        [
            -db * db * np.sin(gap) - 2.0 * GRAVITY * np.sin(a),
            da * da * np.sin(gap) - GRAVITY * np.sin(b),
        ]
    )
    return [da, db, *np.linalg.solve(mass, force)]


def test_double_pendulum_follows_its_equations_of_motion():
    builder = TemplateBuilder()
    point = (1e-8, 1e-8, 1e-8)
    upper = builder.add_link(
        "upper",
        -1,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=point,
        center=(0.0, 0.0, -1.0),
        axis=(0, 1, 0),
    )
    builder.add_link(
        "lower",
        upper,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=point,
        center=(0.0, 0.0, -1.0),
        axis=(0, 1, 0),
        position=(0.0, 0.0, -1.0),
    )
    runner = Runner(builder.build(), dt=1e-4)
    start = np.array([0.6, -0.4])
    runner.set_state(q=start)
    steps = 5000
    runner.run(steps)

    # The joints' angles are the upper arm's from the vertical and the lower's from the upper.
    exact = solve_ivp(
        _double_pendulum_rates,
        (0.0, steps * runner.h),
        [start[0], start[0] + start[1], 0.0, 0.0],
        rtol=1e-10,
        atol=1e-12,
    ).y[:, -1]
    np.testing.assert_allclose(
        runner.q[0], (exact[0], exact[1] - exact[0]), atol=2e-3
    )
    np.testing.assert_allclose(
        runner.v[0], (exact[2], exact[3] - exact[2]), atol=1e-2
    )
