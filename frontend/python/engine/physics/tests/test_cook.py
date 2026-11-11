"""The cooker against the URDFs it reads, and a cooked double pendulum against its equations of motion."""

from xml.etree import ElementTree

import numpy as np
from engine.physics.cook import add_robot
from engine.physics.template import (
    ACT_CONTROL,
    ACT_EFFORT,
    DOF_ARMATURE,
    DOF_LIMITED,
    DOF_LOWER,
    DOF_UPPER,
    GRAVITY,
    JointType,
    MotorControl,
    TemplateBuilder,
)
from physics_harness import ASSETS, Runner
from scipy.integrate import solve_ivp

URDF = ASSETS / "builtin" / "robotics" / "urdf"
LITTLEDOG = URDF / "littledog" / "littledog.robot.json"


def test_littledog_cooks_its_links_joints_motors_and_collisions():
    builder = TemplateBuilder()
    robot = add_robot(builder, LITTLEDOG, position=(0.0, 0.0, 0.3))
    template = builder.build()
    urdf = ElementTree.parse(URDF / "littledog" / "LittleDog.urdf").getroot()
    for element in urdf.iter():
        element.tag = element.tag.split("}")[-1]

    assert robot.warnings == []
    assert template.link_count == len(urdf.findall("link"))
    assert template.dof_count == 6 + 12
    assert len(robot.actuated) == 12
    assert len(template.shapes) == len(urdf.findall("link/collision"))
    total = sum(
        float(mass.get("value")) for mass in urdf.findall("link/inertial/mass")
    )
    np.testing.assert_allclose(sum(link.mass for link in template.links), total)

    base = template.links[robot.links["body"]]
    assert base.joint is JointType.FREE
    np.testing.assert_allclose(
        template.rest_configuration()[4:7], (0.0, 0.0, 0.3)
    )

    dofs = template.dof_parameters()
    actuators = template.actuators()
    for joint in urdf.findall("joint"):
        name = joint.get("name")
        d = template.joint_dof(name)
        limit = joint.find("limit")
        assert dofs[d, DOF_LIMITED] == 1.0
        np.testing.assert_allclose(
            dofs[d, [DOF_LOWER, DOF_UPPER]],
            (float(limit.get("lower")), float(limit.get("upper"))),
        )
        assert actuators[d, ACT_CONTROL] == MotorControl.TORQUE
        assert actuators[d, ACT_EFFORT] == 3.0
        np.testing.assert_allclose(dofs[d, DOF_ARMATURE], 0.0005)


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


def test_cooked_double_pendulum_follows_its_equations_of_motion():
    builder = TemplateBuilder()
    robot = add_robot(
        builder, URDF / "double_pendulum" / "double_pendulum.robot.json"
    )
    template = builder.build()
    assert template.dof_count == 2
    shoulder, elbow = (
        template.joint_dof("shoulder"),
        template.joint_dof("elbow"),
    )

    runner = Runner(template, dt=1e-4)
    start = np.array([0.6, -0.4])
    q = runner.q[0]
    q[template.config_starts[robot.joints["shoulder"]]] = start[0]
    q[template.config_starts[robot.joints["elbow"]]] = start[1]
    runner.set_state(q=q)
    steps = 5000
    runner.run(steps)

    exact = solve_ivp(
        _double_pendulum_rates,
        (0.0, steps * runner.h),
        [start[0], start[0] + start[1], 0.0, 0.0],
        rtol=1e-10,
        atol=1e-12,
    ).y[:, -1]
    v = runner.v[0]
    np.testing.assert_allclose(
        runner.q[0, [shoulder, elbow]],
        (exact[0], exact[1] - exact[0]),
        atol=2e-3,
    )
    np.testing.assert_allclose(
        v[[shoulder, elbow]], (exact[2], exact[3] - exact[2]), atol=1e-2
    )
