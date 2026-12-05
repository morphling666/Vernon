"""Free bodies on the ground against analytic motion: resting, sliding, rolling, bouncing and compliant contact, on a
plane and on heightmaps, and a hinged bar the plane leaves alone, in f64."""

import mujoco
import numpy as np
import pytest
from engine.physics.ground import Heightmap, Plane
from engine.physics.template import (
    GRAVITY,
    JointType,
    Material,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import Runner

# A free joint's configuration is its rotation (w, x, y, z), then its position; its velocity is the angular velocity,
# then the linear velocity of its origin, both along world axes.
ANGULAR = slice(0, 3)
LINEAR = slice(3, 6)
POSITION = slice(4, 7)


def _ball(
    radius=0.1,
    mass=1.0,
    height=0.5,
    material=None,
    ground=None,
    rotation=(1.0, 0.0, 0.0, 0.0),
):
    builder = TemplateBuilder(ground_material=ground)
    i = 0.4 * mass * radius * radius
    link = builder.add_link(
        "ball",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=(i, i, i),
        initial=(*rotation, 0.0, 0.0, height),
    )
    builder.add_shape(link, ShapeKind.SPHERE, (radius,), material=material)
    return builder.build()


def _box(
    half=(0.1, 0.1, 0.1), mass=1.0, height=0.1, material=None, ground=None
):
    builder = TemplateBuilder(ground_material=ground)
    x, y, z = half
    inertia = (
        mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])
    )
    link = builder.add_link(
        "box",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=inertia,
        initial=(1, 0, 0, 0, 0, 0, height),
    )
    builder.add_shape(link, ShapeKind.BOX, half, material=material)
    return builder.build()


def test_ball_and_box_come_to_rest_on_the_plane_holding_their_weight():
    for template, rest in ((_ball(height=0.3), 0.1), (_box(height=0.15), 0.1)):
        runner = Runner(template, dt=0.01)
        runner.run(150)
        q, v = runner.q[0], runner.v[0]
        assert abs(q[6] - rest) < 1e-3
        assert np.abs(v).max() < 1e-3
        force = runner.sensor("contact_forces")[0, 0]
        np.testing.assert_allclose(
            force, (0.0, 0.0, GRAVITY), atol=1e-2 * GRAVITY
        )


def test_sliding_box_decelerates_at_the_kinetic_friction():
    friction = Material(friction=0.4)
    runner = Runner(_box(material=friction, ground=friction), dt=0.005)
    speed = 2.0
    runner.set_state(v=np.array([0.0, 0.0, 0.0, speed, 0.0, 0.0]))
    steps = 60
    runner.run(steps)
    # SAP's convex cone lifts a sliding contact at `mu |v_t|` (Anitescu's gliding), so the box hops off its first
    # step; the friction impulse is still `mu` times the normal one, which over the run is its weight's.
    expected = speed - 0.4 * GRAVITY * steps * runner.h
    assert abs(runner.v[0, 3] - expected) < 2e-2


def test_ball_rolls_down_an_incline_without_slipping():
    angle = np.radians(20.0)
    normal = np.array([-np.sin(angle), 0.0, np.cos(angle)])
    template = _ball(height=0.0)
    runner = Runner(template, dt=0.005, ground=Plane(normal=tuple(normal)))
    q = runner.q[0]
    q[POSITION] = 0.1 * normal
    runner.set_state(q=q)
    steps = 100
    runner.run(steps)
    downhill = -np.array([np.cos(angle), 0.0, np.sin(angle)])
    t = steps * runner.h
    v = runner.v[0]
    np.testing.assert_allclose(
        v[LINEAR] @ downhill, 5.0 / 7.0 * GRAVITY * np.sin(angle) * t, rtol=2e-2
    )
    # Rolling: the contact point does not slide.
    contact_velocity = v[LINEAR] + np.cross(v[ANGULAR], -0.1 * normal)
    assert np.linalg.norm(contact_velocity) < 1e-2 * np.linalg.norm(v[LINEAR])


def test_a_box_on_an_incline_sticks_below_its_friction_angle_and_slides_above_it():
    """At 0.9 of the friction angle's tangent the box holds to a tenth of a millimeter over two seconds; at 1.1 it
    slides at `g (sin a - mu cos a)`."""
    mu = 0.5
    friction = Material(friction=mu)
    for share, sticks in ((0.9, True), (1.1, False)):
        angle = np.arctan(share * mu)
        normal = np.array([-np.sin(angle), 0.0, np.cos(angle)])
        runner = Runner(
            _box(material=friction, ground=friction),
            dt=0.005,
            ground=Plane(normal=tuple(normal)),
        )
        q = runner.q[0]
        q[0:4] = (np.cos(angle / 2.0), 0.0, -np.sin(angle / 2.0), 0.0)
        q[POSITION] = 0.1 * normal
        runner.set_state(q=q)
        runner.run(20)
        downhill = -np.array([np.cos(angle), 0.0, np.sin(angle)])
        start = runner.q[0, POSITION].copy()
        speed = runner.v[0, LINEAR] @ downhill
        steps = 400
        runner.run(steps)
        moved = (runner.q[0, POSITION] - start) @ downhill
        if sticks:
            assert abs(moved) < 1e-4, moved
        else:
            t = steps * runner.h
            acceleration = GRAVITY * (np.sin(angle) - mu * np.cos(angle))
            gained = runner.v[0, LINEAR] @ downhill - speed
            np.testing.assert_allclose(gained, acceleration * t, rtol=3e-2)


def test_restitution_returns_its_share_of_the_approach_speed():
    bouncy = Material(restitution=0.5)
    runner = Runner(_ball(height=1.0, material=bouncy, ground=bouncy), dt=0.002)
    vertical = []
    runner.run(450, each=lambda _: vertical.append(runner.v[0, 5]))
    vertical = np.array(vertical)
    impact = int(np.argmax(vertical > 0.0))
    approach = -vertical[impact - 1]
    assert approach > 4.0
    np.testing.assert_allclose(vertical[impact], 0.5 * approach, rtol=5e-2)


def test_compliant_contact_rests_at_its_static_deflection():
    stiffness = 2000.0
    soft = Material(stiffness=stiffness, damping=100.0)
    runner = Runner(_ball(height=0.1, material=soft), dt=0.005)
    runner.run(600)
    depth = 0.1 - runner.q[0, 6]
    np.testing.assert_allclose(depth, GRAVITY / stiffness, rtol=5e-2)


def _mujoco_drop(solref, solimp, mass, height, h, steps):
    """A frictionless ball of radius 0.1 dropped from `height` onto MuJoCo's plane, its softness the ball's."""
    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{h}" gravity="0 0 {-GRAVITY}"/><worldbody>
        <geom type="plane" size="5 5 0.1" condim="1"/>
        <body pos="0 0 {height}"><freejoint/>
          <geom type="sphere" size="0.1" mass="{mass}" condim="1" priority="1"
                solref="{solref[0]} {solref[1]}" solimp="{" ".join(map(str, solimp))}"/>
        </body></worldbody></mujoco>"""
    )
    data = mujoco.MjData(model)
    heights = []
    for _ in range(steps):
        mujoco.mj_step(model, data)
        heights.append(data.qpos[2])
    return np.array(heights)


@pytest.mark.parametrize(
    "solref, solimp",
    [
        # Menagerie's Go2 feet: an impedance rising over 22 mm, which stiffens the contact as it sinks.
        ((0.02, 1.0), (0.015, 1.0, 0.022, 0.5, 2.0)),
        ((0.02, 1.0), (0.9, 0.95, 0.001, 0.5, 2.0)),
        ((-2e4, -100.0), (0.9, 0.95, 0.001, 0.5, 2.0)),
    ],
)
def test_a_soft_constraint_drops_and_rests_as_mujocos_does_whatever_the_mass(
    solref, solimp
):
    """A ball dropped 5 cm lands, rings down and rests in MuJoCo's soft contact: the heights agree to a tenth of a
    millimeter, a light and a heavy ball alike."""
    h, steps = 0.002, 500
    soft = Material(friction=0.0, solref=solref, solimp=solimp)
    for mass in (1.0, 8.0):
        runner = Runner(_ball(height=0.15, mass=mass, material=soft), dt=h)
        heights = []
        runner.run(steps, each=lambda _: heights.append(runner.q[0, 6]))
        expected = _mujoco_drop(solref, solimp, mass, 0.15, h, steps)
        assert expected[-1] < 0.1
        assert np.abs(np.array(heights) - expected).max() < 1e-4


def test_a_soft_constraint_takes_both_of_mujocos_parameters_and_no_stiffness():
    with pytest.raises(ValueError, match="both a solref and a solimp"):
        Material(solref=(0.02, 1.0))
    with pytest.raises(ValueError, match="not both"):
        Material(
            stiffness=1e3,
            solref=(0.02, 1.0),
            solimp=(0.9, 0.95, 0.001, 0.5, 2.0),
        )
    with pytest.raises(ValueError, match="solref"):
        Material(solref=(0.02, -1.0), solimp=(0.9, 0.95, 0.001, 0.5, 2.0))


def test_ball_rests_on_a_raised_heightmap():
    heights = np.full((6, 6), 0.25)
    runner = Runner(
        _ball(height=0.6),
        dt=0.01,
        ground=Heightmap(heights=heights, cell=(0.5, 0.5)),
    )
    runner.run(150)
    assert abs(runner.q[0, 6] - 0.35) < 1e-3
    assert np.abs(runner.v[0]).max() < 1e-3


@pytest.mark.parametrize("mass", [6.0, 10.0])
def test_a_soft_ball_sunk_past_its_center_rests_in_a_heightmap(mass):
    """A ground is solid under its triangles: a ball whose soft contact deflects it past its center, below the
    face's plane, rests at the deflection, as on the plane, rather than being drawn down through the face."""
    stiffness, radius, surface = 2000.0, 0.02, 0.25
    soft = Material(stiffness=stiffness, damping=300.0)
    deflection = mass * GRAVITY / stiffness
    assert deflection > radius
    builder = TemplateBuilder()
    i = 0.4 * mass * radius * radius
    link = builder.add_link(
        "ball",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=(i, i, i),
        initial=(1.0, 0.0, 0.0, 0.0, 0.12, 0.07, surface + radius),
    )
    builder.add_shape(link, ShapeKind.SPHERE, (radius,), material=soft)
    runner = Runner(
        builder.build(),
        dt=0.005,
        ground=Heightmap(heights=np.full((6, 6), surface), cell=(0.5, 0.5)),
    )
    runner.run(600)
    np.testing.assert_allclose(
        surface + radius - runner.q[0, 6], deflection, rtol=5e-2
    )
    assert np.abs(runner.v[0]).max() < 1e-3


def test_ball_rolls_down_a_heightmap_ramp_like_the_plane():
    slope = 0.2
    columns = np.arange(21) * 0.5 - 5.0
    heights = np.tile(slope * columns, (21, 1))
    runner = Runner(
        _ball(height=0.0),
        dt=0.005,
        ground=Heightmap(heights=heights, cell=(0.5, 0.5)),
    )
    normal = np.array([-slope, 0.0, 1.0]) / np.hypot(slope, 1.0)
    q = runner.q[0]
    q[POSITION] = 0.1 * normal
    runner.set_state(q=q)
    steps = 100
    runner.run(steps)
    angle = np.arctan(slope)
    downhill = -np.array([np.cos(angle), 0.0, np.sin(angle)])
    np.testing.assert_allclose(
        runner.v[0, LINEAR] @ downhill,
        5.0 / 7.0 * GRAVITY * np.sin(angle) * steps * runner.h,
        rtol=2e-2,
    )


def test_torsional_friction_stops_a_spinning_ball():
    material = Material(friction=0.5, torsional_friction=0.01)
    runner = Runner(
        _ball(height=0.1, material=material, ground=material), dt=0.005
    )
    assert runner.cone_size == 4
    spin = 5.0
    runner.set_state(v=np.array([0.0, 0.0, spin, 0.0, 0.0, 0.0]))
    steps = 40
    runner.run(steps)
    # The spin torque is mu_t * N about the normal: I dw/dt = -0.01 * m g.
    expected = spin - 0.01 * GRAVITY / (0.4 * 0.1 * 0.1) * steps * runner.h
    np.testing.assert_allclose(runner.v[0, 2], expected, atol=5e-2)


def test_rolling_friction_stops_a_rolling_ball():
    material = Material(friction=0.5, rolling_friction=0.002)
    runner = Runner(
        _ball(height=0.1, material=material, ground=material), dt=0.005
    )
    assert runner.cone_size == 5
    speed = 1.0
    runner.set_state(v=np.array([0.0, speed / 0.1, 0.0, speed, 0.0, 0.0]))
    steps = 60
    runner.run(steps)
    # The rolling torque mu_r * N slows the rolling ball, whose inertia about the contact is 7/5 m r^2.
    deceleration = 0.002 * GRAVITY * 0.1 / (1.4 * 0.1 * 0.1)
    np.testing.assert_allclose(
        runner.v[0, 3], speed - deceleration * steps * runner.h, atol=1e-2
    )


def test_a_spinning_rolling_ball_slows_as_mujocos_condim_6_slows_it():
    """MuJoCo's elliptic cone of condim 6, its friction rows' regularization cut by `impratio` 100 as Menagerie's Go2
    sets it, against the engine's on MuJoCo's default soft contact: spin and roll share the sliding friction's cone
    and wind down alike, their speeds agreeing to 2% of the start over the second."""
    h, steps = 0.002, 500
    friction = (0.8, 0.02, 0.01)
    solref, solimp = (0.02, 1.0), (0.9, 0.95, 0.001, 0.5, 2.0)
    spin, speed = 8.0, 1.0
    ball = Material(
        friction=friction[0],
        torsional_friction=friction[1],
        rolling_friction=friction[2],
        solref=solref,
        solimp=solimp,
        impratio=100.0,
        priority=1,
    )
    runner = Runner(_ball(height=0.1, material=ball), dt=h)
    assert runner.cone_size == 6
    start = np.array([0.0, speed / 0.1, spin, speed, 0.0, 0.0])
    runner.set_state(v=start)
    vernon = []
    runner.run(steps, each=lambda _: vernon.append(runner.v[0].copy()))

    model = mujoco.MjModel.from_xml_string(
        f"""<mujoco><option timestep="{h}" gravity="0 0 {-GRAVITY}" cone="elliptic" impratio="100"/>
        <worldbody><geom type="plane" size="5 5 0.1"/>
        <body pos="0 0 0.1"><freejoint/>
          <geom type="sphere" size="0.1" mass="1" condim="6" priority="1" friction="{" ".join(map(str, friction))}"
                solref="{solref[0]} {solref[1]}" solimp="{" ".join(map(str, solimp))}"/>
        </body></worldbody></mujoco>"""
    )
    data = mujoco.MjData(model)
    # MuJoCo's free joint takes the linear velocity, then the angular one along the body's axes, the world's only
    # until the ball turns.
    data.qvel[:] = (*start[3:6], *start[0:3])
    expected = []
    angular = np.zeros(3)
    for _ in range(steps):
        mujoco.mj_step(model, data)
        mujoco.mju_rotVecQuat(angular, data.qvel[3:6], data.qpos[3:7])
        expected.append(np.concatenate([angular, data.qvel[0:3]]))
    vernon, expected = np.array(vernon), np.array(expected)
    assert expected[-1, 2] < 0.5 * spin and expected[-1, 3] < 0.9 * speed
    assert np.abs(vernon[:, 2] - expected[:, 2]).max() < 0.02 * spin
    assert np.abs(vernon[:, 3] - expected[:, 3]).max() < 0.02 * speed


def test_a_bar_hinged_about_the_normal_swings_freely_just_above_the_plane():
    """The bar's corners sit within the speculative margin, but no dof moves
    them along the normal, so they make no contact and leave its swing alone."""
    half, mass = (0.3, 0.03, 0.05), 2.0
    builder = TemplateBuilder()
    bar = builder.add_link(
        "bar",
        -1,
        JointType.REVOLUTE,
        mass=mass,
        inertia=mass / 3.0 * np.array([0.0034, 0.0925, 0.0909]),
        center=(0.3, 0.0, 0.0),
        axis=(0.0, 0.0, 1.0),
        position=(0.0, 0.0, 0.1),
    )
    builder.add_shape(bar, ShapeKind.BOX, half, position=(0.3, 0.0, 0.0))
    runner = Runner(builder.build(), dt=1.0 / 60.0)
    runner.set_force([1.0])
    steps = 10
    runner.run(steps)
    moment = mass / 3.0 * 0.0909 + mass * 0.3**2
    np.testing.assert_allclose(
        runner.v[0, 0], steps * runner.dt / moment, rtol=1e-9
    )
    assert runner.contacts() == 0
