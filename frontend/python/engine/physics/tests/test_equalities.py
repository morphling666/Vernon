"""MuJoCo's equality constraints and fixed tendons against MuJoCo itself, each on MuJoCo's default soft constraint:
coupled joints, a limited, sprung and damped tendon, a four-bar closed by a connect, and a body held by a weld."""

import mujoco
import numpy as np
import pytest
from engine.physics.reference import reference_weights
from engine.physics.template import (
    GRAVITY,
    CouplingKind,
    JointDynamics,
    JointType,
    LoopKind,
    TemplateBuilder,
)
from physics_harness import Runner

H = 0.002
SOLREF = (0.02, 1.0)
SOLIMP = (0.9, 0.95, 0.001, 0.5, 2.0)
# Two pendulums hanging from hinges about y a meter apart: per pendulum its mass and its center's depth.
PENDULUMS = ((1.0, 0.5), (0.5, 0.3))


def _pendulums(builder: TemplateBuilder, initial) -> list[int]:
    links = []
    for index, ((mass, depth), angle) in enumerate(
        zip(PENDULUMS, initial, strict=True)
    ):
        links.append(
            builder.add_link(
                f"p{index}",
                -1,
                JointType.REVOLUTE,
                mass=mass,
                inertia=(0.01, 0.01, 0.002),
                center=(0.0, 0.0, -depth),
                axis=(0.0, 1.0, 0.0),
                position=(float(index), 0.0, 0.0),
                initial=(angle,),
            )
        )
    return links


def _mujoco_pendulums(body: str = "", option: str = "") -> str:
    bodies = "".join(
        f"""<body name="p{index}" pos="{index} 0 0"><joint name="p{index}" axis="0 1 0"/>
        <inertial pos="0 0 {-depth}" mass="{mass}" diaginertia="0.01 0.01 0.002"/></body>"""
        for index, (mass, depth) in enumerate(PENDULUMS)
    )
    return f"""<mujoco><option timestep="{H}" gravity="0 0 {-GRAVITY}" integrator="implicitfast"/>
    <worldbody>{bodies}</worldbody>{body}</mujoco>"""


def _rollout(model: mujoco.MjModel, qpos, steps: int, qvel=None) -> np.ndarray:
    data = mujoco.MjData(model)
    data.qpos[:] = qpos
    if qvel is not None:
        data.qvel[:] = qvel
    trajectory = []
    for _ in range(steps):
        mujoco.mj_step(model, data)
        trajectory.append(data.qpos.copy())
    return np.array(trajectory)


def _vernon(runner: Runner, steps: int) -> np.ndarray:
    trajectory = []
    runner.run(steps, each=lambda _: trajectory.append(runner.q[0].copy()))
    return np.array(trajectory)


def test_a_joint_coupling_holds_the_second_pendulum_at_half_the_first_as_mujocos_does():
    """`p1 = 0.5 p0` couples two pendulums of different lengths, so the coupling carries the torque between them."""
    builder = TemplateBuilder()
    first, second = _pendulums(builder, (0.6, 0.3))
    builder.add_coupling(
        CouplingKind.JOINT,
        second,
        first,
        polynomial=(0.0, 0.5, 0.0, 0.0, 0.0),
        solref=SOLREF,
        solimp=SOLIMP,
    )
    runner = Runner(builder.build(), dt=H, ground=None)
    vernon = _vernon(runner, 500)
    model = mujoco.MjModel.from_xml_string(
        _mujoco_pendulums(
            '<equality><joint joint1="p1" joint2="p0" polycoef="0 0.5 0 0 0"/></equality>'
        )
    )
    expected = _rollout(model, (0.6, 0.3), 500)
    assert np.abs(expected[:, 1] - 0.5 * expected[:, 0]).max() > 1e-4
    np.testing.assert_allclose(vernon, expected, atol=1e-9)


def _tendon_rollouts(limited: bool, damping: float, steps: int = 500):
    builder = TemplateBuilder()
    first, second = _pendulums(builder, (0.6, 0.0))
    builder.add_tendon(
        ((first, 1.0), (second, -1.0)),
        limit=(-0.1, 0.1) if limited else None,
        stiffness=5.0,
        damping=damping,
        solref=SOLREF,
        solimp=SOLIMP,
    )
    vernon = _vernon(Runner(builder.build(), dt=H, ground=None), steps)
    limit = 'limited="true" range="-0.1 0.1"' if limited else ""
    model = mujoco.MjModel.from_xml_string(
        _mujoco_pendulums(
            f"""<tendon><fixed {limit} stiffness="5" springlength="0" damping="{damping}">
            <joint joint="p0" coef="1"/><joint joint="p1" coef="-1"/></fixed></tendon>"""
        )
    )
    return vernon, _rollout(model, (0.6, 0.0), steps)


def test_a_limited_sprung_tendon_stops_two_pendulums_as_mujocos_does():
    """The tendon `p0 - p1`, sprung toward 0, starts 0.5 rad past its 0.1 rad limit, which pulls the pendulums back
    within it on the limit's soft row, weighed by the tendon's reference weight as MuJoCo's is."""
    vernon, expected = _tendon_rollouts(limited=True, damping=0.0)
    spread = expected[:, 0] - expected[:, 1]
    assert spread.max() > 0.1 and np.abs(spread[-50:]).max() < 0.1
    np.testing.assert_allclose(vernon, expected, atol=1e-9)


def test_a_damped_tendon_damps_two_pendulums_as_mujocos_implicit_damper_does():
    vernon, expected = _tendon_rollouts(limited=False, damping=0.5)
    np.testing.assert_allclose(vernon, expected, atol=1e-9)


def test_a_damped_tendon_at_its_limit_stays_within_the_solves_metric_of_mujocos():
    """MuJoCo solves its constraints on M alone and integrates on `M + h D`; Vernon solves them on the matrix it
    integrates on, so a damped tendon at its limit differs by about `h b / M` of the limit's force."""
    vernon, expected = _tendon_rollouts(limited=True, damping=0.5)
    assert np.abs(vernon - expected).max() < 2e-3


def _parallelogram_mujoco() -> mujoco.MjModel:
    return mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{H}" gravity="0 0 {-GRAVITY}" integrator="implicitfast"/><worldbody>
        <body name="crank"><joint axis="0 1 0" armature="0.02"/>
          <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/>
          <body name="coupler" pos="0 0 -0.5"><joint axis="0 1 0"/>
            <inertial pos="0.5 0 0" mass="1" diaginertia="0.001 0.08 0.08"/></body></body>
        <body name="follower" pos="1 0 0"><joint axis="0 1 0"/>
          <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/></body>
        </worldbody><equality><connect body1="coupler" body2="follower" anchor="1 0 0"/></equality></mujoco>"""
    )


def test_the_reference_weights_are_mujocos_invweight0():
    """Per link MuJoCo's `body_invweight0` and per dof its `dof_invweight0`, the armature on the mass matrix, with
    the links' initial angles not moving them off the reference configuration."""
    builder = TemplateBuilder()
    crank = builder.add_link(
        "crank",
        -1,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=(0.01, 0.01, 0.001),
        center=(0.0, 0.0, -0.25),
        axis=(0.0, 1.0, 0.0),
        initial=(0.4,),
        dynamics=JointDynamics(armature=0.02),
    )
    builder.add_link(
        "coupler",
        crank,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=(0.001, 0.08, 0.08),
        center=(0.5, 0.0, 0.0),
        axis=(0.0, 1.0, 0.0),
        position=(0.0, 0.0, -0.5),
        initial=(-0.4,),
    )
    builder.add_link(
        "follower",
        -1,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=(0.01, 0.01, 0.001),
        center=(0.0, 0.0, -0.25),
        axis=(0.0, 1.0, 0.0),
        position=(1.0, 0.0, 0.0),
    )
    weights = reference_weights(builder.build())
    model = _parallelogram_mujoco()
    np.testing.assert_allclose(
        weights.links, model.body_invweight0[1:], rtol=1e-12
    )
    np.testing.assert_allclose(
        [weights.row(np.eye(3)[e]) for e in range(3)],
        model.dof_invweight0,
        rtol=1e-12,
    )


def test_a_parallelogram_closed_by_a_connect_swings_as_mujocos_does():
    """Two cranks half a meter long hang a meter apart, a coupler from the first's end connected to the second's,
    released from 0.4 rad."""
    builder = TemplateBuilder()
    crank = builder.add_link(
        "crank",
        -1,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=(0.01, 0.01, 0.001),
        center=(0.0, 0.0, -0.25),
        axis=(0.0, 1.0, 0.0),
        initial=(0.4,),
    )
    coupler = builder.add_link(
        "coupler",
        crank,
        JointType.REVOLUTE,
        mass=1.0,
        inertia=(0.001, 0.08, 0.08),
        center=(0.5, 0.0, 0.0),
        axis=(0.0, 1.0, 0.0),
        position=(0.0, 0.0, -0.5),
        initial=(-0.4,),
    )
    follower = builder.add_link(
        "follower",
        -1,
        JointType.REVOLUTE,
        mass=0.5,
        inertia=(0.01, 0.01, 0.001),
        center=(0.0, 0.0, -0.25),
        axis=(0.0, 1.0, 0.0),
        position=(1.0, 0.0, 0.0),
        initial=(0.4,),
    )
    builder.add_loop(
        LoopKind.BALL,
        coupler,
        follower,
        position_a=(1.0, 0.0, 0.0),
        position_b=(0.0, 0.0, -0.5),
        solref=SOLREF,
        solimp=SOLIMP,
    )
    runner = Runner(builder.build(), dt=H, ground=None)
    vernon = _vernon(runner, 500)
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{H}" gravity="0 0 {-GRAVITY}" integrator="implicitfast"/><worldbody>
        <body name="crank"><joint axis="0 1 0"/>
          <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/>
          <body name="coupler" pos="0 0 -0.5"><joint axis="0 1 0"/>
            <inertial pos="0.5 0 0" mass="1" diaginertia="0.001 0.08 0.08"/></body></body>
        <body name="follower" pos="1 0 0"><joint axis="0 1 0"/>
          <inertial pos="0 0 -0.25" mass="0.5" diaginertia="0.01 0.01 0.001"/></body>
        </worldbody><equality><connect body1="coupler" body2="follower" anchor="1 0 0"/></equality></mujoco>"""
    )
    expected = _rollout(model, (0.4, -0.4, 0.4), 500)
    assert expected[:, 0].min() < -0.3
    np.testing.assert_allclose(vernon, expected, atol=1e-5)


def test_a_weld_springs_a_pushed_box_back_as_mujocos_soft_weld_does():
    """A free box welded to the world where it starts, pushed along x and turned about z, rings down on the weld's
    soft constraint as MuJoCo's does."""
    builder = TemplateBuilder()
    box = builder.add_link(
        "box",
        -1,
        JointType.FREE,
        mass=2.0,
        inertia=(0.02, 0.03, 0.04),
        initial=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
    )
    # MuJoCo welds at body2's frame, here the world's origin, a metre below the box.
    builder.add_loop(
        LoopKind.WELD,
        box,
        -1,
        position_a=(0.0, 0.0, -1.0),
        solref=SOLREF,
        solimp=SOLIMP,
    )
    runner = Runner(builder.build(), dt=H, ground=None)
    start = np.array([0.0, 0.0, 0.5, 0.3, 0.0, 0.0])
    runner.set_state(v=start)
    vernon = _vernon(runner, 250)
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{H}" gravity="0 0 {-GRAVITY}" integrator="implicitfast"/><worldbody>
        <body name="box" pos="0 0 1"><freejoint/><inertial pos="0 0 0" mass="2" diaginertia="0.02 0.03 0.04"/>
        </body></worldbody><equality><weld body1="box"/></equality></mujoco>"""
    )
    # MuJoCo's free joint takes the position and quaternion, then the linear and the (body-axis) angular velocity.
    expected = _rollout(
        model,
        (0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0),
        250,
        qvel=(*start[3:6], *start[0:3]),
    )
    assert np.abs(expected[:, 0]).max() > 1e-3
    # MuJoCo's rotation error is the relative quaternion's, Vernon's its axes' products: alike to second order.
    np.testing.assert_allclose(vernon[:, 4:7], expected[:, 0:3], atol=5e-5)
    np.testing.assert_allclose(
        np.abs(vernon[:, 0:4] @ np.array([0.0, 0.0, 0.0, 1.0])),
        np.abs(expected[:, 6]),
        atol=1e-6,
    )


@pytest.mark.parametrize(
    "settings, message",
    [
        ({"joints": ((0, 1.0),), "limit": (0.2, 0.1)}, "lower side"),
        ({"joints": ((5, 1.0),)}, "one-dof"),
        ({"joints": ((0, 1.0),), "damping": -1.0}, "negative"),
    ],
)
def test_a_tendon_that_no_mechanism_can_follow_is_refused(settings, message):
    builder = TemplateBuilder()
    _pendulums(builder, (0.0, 0.0))
    joints = settings.pop("joints")
    builder.add_tendon(joints, **settings)
    with pytest.raises(ValueError, match=message):
        builder.build()
