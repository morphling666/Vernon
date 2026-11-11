"""Closed loops against their analytic solutions: a planar four-bar's coupler curve and holding torque, and a delta
robot's forward kinematics, in f64."""

import numpy as np
from engine.physics import reference
from engine.physics.template import (
    GRAVITY,
    Actuator,
    JointDynamics,
    JointType,
    LoopKind,
    Motor,
    MotorControl,
    TemplateBuilder,
)
from physics_harness import Runner

# A crank-rocker (Grashof: the crank is the shortest bar): ground pivots A at the origin and D at (GROUND, 0), the crank
# AB, the coupler BC and the rocker DC, all turning about z.
CRANK, COUPLER, ROCKER, GROUND = 0.2, 0.6, 0.5, 0.7
BAR_MASS = 0.5


def _circles(first, first_radius, second, second_radius):
    """The intersection of two circles left of the line from `first` to `second`."""
    gap = second - first
    distance = np.linalg.norm(gap)
    along = (first_radius**2 - second_radius**2 + distance**2) / (
        2.0 * distance
    )
    height = np.sqrt(first_radius**2 - along**2)
    unit = gap / distance
    return first + along * unit + height * np.array([-unit[1], unit[0]])


def four_bar(theta):
    """The coupler and rocker joint angles at crank angle `theta`, and the bars' ends B and C."""
    b = CRANK * np.array([np.cos(theta), np.sin(theta)])
    c = _circles(b, COUPLER, np.array([GROUND, 0.0]), ROCKER)
    coupler = np.arctan2(*(c - b)[::-1]) - theta
    rocker = np.arctan2(*(c - np.array([GROUND, 0.0]))[::-1])
    return coupler, rocker, b, c


def _bar(builder, name, parent, length, position, angle):
    spin = BAR_MASS * length * length / 12.0
    return builder.add_link(
        name,
        parent,
        JointType.REVOLUTE,
        mass=BAR_MASS,
        inertia=(1e-4, spin, spin),
        center=(length / 2.0, 0.0, 0.0),
        position=position,
        initial=[angle],
        dynamics=JointDynamics(),
    )


def _four_bar_template(theta, gravity):
    coupler, rocker, _, _ = four_bar(theta)
    builder = TemplateBuilder()
    crank = _bar(builder, "crank", -1, CRANK, (0.0, 0.0, 0.0), theta)
    link = _bar(builder, "coupler", crank, COUPLER, (CRANK, 0.0, 0.0), coupler)
    right = _bar(builder, "rocker", -1, ROCKER, (GROUND, 0.0, 0.0), rocker)
    builder.add_loop(
        LoopKind.REVOLUTE,
        link,
        right,
        position_a=(COUPLER, 0.0, 0.0),
        position_b=(ROCKER, 0.0, 0.0),
    )
    return builder.build(gravity=gravity)


def _closure(template, q):
    kinematics = reference.forward_kinematics(template, q)
    return np.concatenate(
        [
            reference.loop_error(template, kinematics, loop)
            for loop in template.loops
        ]
    )


def test_four_bar_coasts_along_its_analytic_coupler_curve():
    theta = np.pi / 2
    template = _four_bar_template(theta, gravity=(0.0, 0.0, 0.0))
    runner = Runner(template, dt=0.002)
    step = 1e-6
    rates = (
        np.array(four_bar(theta + step)[:2])
        - np.array(four_bar(theta - step)[:2])
    ) / (2.0 * step)
    spin = 4.0
    runner.set_state(v=spin * np.array([1.0, *rates]))
    energy = reference.kinetic_energy(template, runner.q[0], runner.v[0])
    cranks, errors, energies = [], [], []

    def record(_):
        q, v = runner.q[0], runner.v[0]
        coupler, rocker, _, _ = four_bar(q[0])
        cranks.append(q[0])
        errors.append(
            max(
                abs(q[1] - coupler),
                abs(q[2] - rocker),
                np.abs(_closure(template, q)).max(),
            )
        )
        energies.append(reference.kinetic_energy(template, q, v))

    runner.run(1000, each=record)
    # The crank turns a full revolution, through both of the rocker's dead points, with no force doing work.
    assert cranks[-1] - cranks[0] > 2.0 * np.pi
    assert max(errors) < 5e-4
    np.testing.assert_allclose(energies, energy, rtol=2e-2)


def _holding_torque(theta, gravity):
    """The crank torque balancing gravity, by virtual work on the bars' centers."""

    def energy(angle):
        _, _, b, c = four_bar(angle)
        d = np.array([GROUND, 0.0])
        centers = (b / 2.0, (b + c) / 2.0, (c + d) / 2.0)
        return -BAR_MASS * sum(
            np.append(center, 0.0) @ gravity for center in centers
        )

    step = 1e-6
    return (energy(theta + step) - energy(theta - step)) / (2.0 * step)


def test_four_bar_is_held_still_by_its_analytic_crank_torque():
    gravity = np.array([0.0, -GRAVITY, 0.0])
    theta = 1.0
    template = _four_bar_template(theta, gravity=tuple(gravity))
    torque = _holding_torque(theta, gravity)

    held = Runner(template, dt=0.005)
    held.set_force([torque, 0.0, 0.0])
    held.run(100)
    assert abs(held.q[0, 0] - theta) < 1e-3

    loose = Runner(template, dt=0.005)
    loose.set_force([0.9 * torque, 0.0, 0.0])
    loose.run(100)
    assert abs(loose.q[0, 0] - theta) > 1e-2


# A delta robot: three arms about horizontal axes on a base of radius BASE, each carrying a rod on a ball joint; the
# rods' far ends meet at the effector, closed by two ball loops onto the first rod's end.
BASE, ARM, ROD = 0.2, 0.25, 0.5
DIRECTIONS = [
    np.array([np.cos(a), np.sin(a), 0.0])
    for a in np.radians([0.0, 120.0, 240.0])
]


def _elbows(angles):
    """Each arm's elbow at its angle below the horizontal."""
    return [
        BASE * u + ARM * (np.cos(t) * u - np.sin(t) * np.array([0, 0, 1.0]))
        for u, t in zip(DIRECTIONS, angles, strict=True)
    ]


def delta_effector(angles):
    """The point below the base at distance ROD from the three elbows: trilateration."""
    p1, p2, p3 = _elbows(angles)
    ex = (p2 - p1) / np.linalg.norm(p2 - p1)
    i = ex @ (p3 - p1)
    ey = p3 - p1 - i * ex
    ey /= np.linalg.norm(ey)
    ez = np.cross(ex, ey)
    d = np.linalg.norm(p2 - p1)
    j = ey @ (p3 - p1)
    x = d / 2.0
    y = (i * i + j * j - 2.0 * i * x) / (2.0 * j)
    z = np.sqrt(ROD * ROD - x * x - y * y)
    point = p1 + x * ex + y * ey
    return min(point + z * ez, point - z * ez, key=lambda p: p[2])


def _delta_template(targets):
    builder = TemplateBuilder()
    motor = Motor(control=MotorControl.POSITION, kp=200.0, kv=5.0)
    rods = []
    start = delta_effector(targets)
    for index, (u, elbow) in enumerate(
        zip(DIRECTIONS, _elbows(targets), strict=True)
    ):
        tangent = np.cross(np.array([0.0, 0.0, 1.0]), u)
        arm = builder.add_link(
            f"arm{index}",
            -1,
            JointType.REVOLUTE,
            mass=0.3,
            inertia=(1e-3, 1e-3, 1e-3),
            center=ARM / 2.0 * u,
            position=BASE * u,
            axis=tangent,
            actuator=Actuator(motor),
            initial=[targets[index]],
        )
        # The rod hangs along its link's -z; its ball joint starts it pointing at the effector.
        down = (start - elbow) / ROD
        rotation = reference.matrix_quaternion(_frame_with_z(-down))
        arm_rotation = reference.axis_angle_matrix(tangent, targets[index])
        rods.append(
            builder.add_link(
                f"rod{index}",
                arm,
                JointType.BALL,
                mass=0.1,
                inertia=(2e-3, 2e-3, 1e-4),
                center=(0.0, 0.0, -ROD / 2.0),
                position=ARM * u,
                dynamics=JointDynamics(damping=0.05),
                initial=reference.matrix_quaternion(
                    arm_rotation.T @ reference.quaternion_matrix(rotation)
                ),
            )
        )
    for rod in rods[1:]:
        builder.add_loop(
            LoopKind.BALL,
            rod,
            rods[0],
            position_a=(0.0, 0.0, -ROD),
            position_b=(0.0, 0.0, -ROD),
        )
    return builder.build(), rods


def _frame_with_z(z):
    x = np.cross(np.array([0.0, 1.0, 0.0]), z)
    if np.linalg.norm(x) < 1e-6:
        x = np.cross(np.array([1.0, 0.0, 0.0]), z)
    x /= np.linalg.norm(x)
    return np.column_stack([x, np.cross(z, x), z])


def test_delta_effector_matches_its_forward_kinematics():
    targets = np.array([0.6, 0.8, 1.0])
    template, rods = _delta_template(np.array([0.7, 0.7, 0.7]))
    runner = Runner(template, dt=0.005)
    arms = [
        int(template.dof_starts[index])
        for index in range(len(template.links))
        if template.links[index].name.startswith("arm")
    ]
    command = np.zeros(template.dof_count)
    command[arms] = targets
    runner.set_command(command)
    runner.run(400)
    q = runner.q[0]
    angles = q[
        [
            int(template.config_starts[template.link_index(f"arm{i}")])
            for i in range(3)
        ]
    ]
    np.testing.assert_allclose(angles, targets, atol=5e-2)
    kinematics = reference.forward_kinematics(template, q)
    tip = kinematics.positions[rods[0]] + kinematics.rotations[
        rods[0]
    ] @ np.array([0.0, 0.0, -ROD])
    np.testing.assert_allclose(tip, delta_effector(angles), atol=1e-4)
    assert np.abs(_closure(template, q)).max() < 1e-4
