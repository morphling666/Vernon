"""Mixed MPM's step on the device (`mixed_step.py`) against its NumPy reference (`mixed_mpm.py`): free fall is
exact, a bed on the ground moves and stresses as the reference's does, warm-started, and so does a bed under a box
collider responding in the solve, which takes the reference's push; and a free box link coupled through
`PoolCoupling` settles on sand."""

import numpy as np
import pytest
import vernon_dsl as vd
from engine.physics.continuum_cook import (
    ContinuumBody,
    Sand,
    box_points,
    cook_continuum,
)
from engine.physics.coupling import MixedContinuum, PoolCoupling
from engine.physics.deformable_contact import box_collider
from engine.physics.ground import Plane
from engine.physics.mixed_mpm import (
    Frame,
    MixedOptions,
    MixedWorld,
    Shape,
    System,
)
from engine.physics.mixed_step import MixedContinuumOptions, MixedContinuumWorld
from engine.physics.template import (
    GRAVITY,
    JointType,
    Material,
    ShapeKind,
    TemplateBuilder,
)
from physics_harness import Runner

SPACING = 0.03
STEP = 0.01
G = 9.81
FLOOR = SPACING / 4


def _cooked(low, high, velocity=(0.0, 0.0, 0.0)):
    return cook_continuum(
        [ContinuumBody(box_points(low, high, SPACING), Sand(), velocity)],
        SPACING,
    )


def _options(
    iterations, anderson, ground=True, gravity=(0.0, 0.0, -G), tolerance=0.0
):
    return MixedContinuumOptions(
        gravity=gravity,
        ground=Plane(offset=FLOOR) if ground else None,
        ground_friction=0.5,
        iterations=iterations,
        anderson=anderson,
        tolerance=tolerance,
    )


def _pair(
    cooked,
    iterations,
    anderson=5,
    ground=True,
    gravity=(0.0, 0.0, -G),
    tolerance=0.0,
):
    device = MixedContinuumWorld(
        cooked,
        vd.f64,
        _options(iterations, anderson, ground, gravity, tolerance),
    )
    reference = MixedWorld(
        cooked,
        MixedOptions(
            gravity=gravity,
            iterations=iterations,
            anderson=anderson,
            tolerance=tolerance,
        ),
        origin=cooked.origin,
    )
    return device, reference


def _assert_steps_alike(device, reference, report, iterations):
    scale = G * STEP
    np.testing.assert_allclose(
        device.velocities, reference.velocities, atol=1e-12 * scale
    )
    np.testing.assert_allclose(
        device.positions, reference.positions, atol=1e-12 * scale * STEP
    )
    np.testing.assert_allclose(device.stress, reference.stress, atol=1e-9)
    np.testing.assert_allclose(
        device.residuals[:iterations], report.history, rtol=1e-9, atol=1e-15
    )


def test_free_fall_is_exact():
    cooked = _cooked(
        (0.0, 0.0, 0.0), (0.12, 0.12, 0.12), velocity=(0.3, -0.2, 1.0)
    )
    device, _ = _pair(cooked, 5, ground=False)
    start = device.positions
    n = 10
    for _ in range(n):
        device.step(STEP)
    gravity = np.array([0.0, 0.0, -G])
    expected = (
        start
        + n * STEP * np.array([0.3, -0.2, 1.0])
        + 0.5 * n * (n + 1) * STEP**2 * gravity
    )
    np.testing.assert_allclose(device.positions, expected, atol=1e-12)
    np.testing.assert_allclose(device.stress, 0.0, atol=1e-9)


def test_a_loaded_box_in_the_solve_steps_as_the_reference():
    """A box collider on a 1-dof vertical articulation pressing a bed, its mesh against the reference's analytic
    box: the bed, the box's change of velocity and the push on it agree."""
    half, load, iterations = 0.09, 2.0, 20
    cooked = _cooked((-half, -half, 0.0), (half, half, 0.09))
    reference = MixedWorld(
        cooked,
        MixedOptions(gravity=(0.0, 0.0, -G), iterations=iterations, anderson=0),
        cooked.origin,
    )
    size = (0.045, 0.045, 0.05)
    device = MixedContinuumWorld(
        cooked,
        vd.f64,
        _options(iterations, 0),
        [box_collider(size)],
        [0.5],
        [[0]],
        articulations=[[0]],
        dofs=1,
    )
    center = np.array([0.0, 0.0, 0.088 + size[2]])
    plate = Frame(
        position=center.copy(),
        system=0,
        jacobian=np.array([[0, 0, 1, 0, 0, 0]], float).T,
    )
    system = System(inertia=np.array([[load]]), velocity=np.zeros(1))
    shapes = [
        Shape("plane", position=np.array([0.0, 0.0, FLOOR]), friction=0.5),
        Shape("box", size, frame=0, friction=0.5),
    ]
    tables = device.system_solve
    jacobian = np.zeros((1, 6, device.width))
    jacobian[0, 5, 0] = 1.0
    for _ in range(8):
        system.velocity = system.velocity - STEP * np.array([G])
        speed = float(system.velocity[0])
        device.set_collider_pose(0, plate.position, linear=(0.0, 0.0, speed))
        device.set_body(0, load, np.eye(3), plate.position, (0.0, 0.0, speed))
        tables.dofs[0:1] = np.array([1], dtype=np.int32)
        tables.mass[0:1, 0:1] = np.array([[load]])
        tables.inverse[0:1, 0:1] = np.array([[1.0 / np.sqrt(load)]])
        tables.jacobian[0:1] = jacobian
        device.step(STEP)
        report = reference.step(STEP, shapes, [plate], [system])
        _assert_steps_alike(device, reference, report, iterations)
        change = tables.taken.to_numpy()[0, 0]
        np.testing.assert_allclose(
            speed + change, system.velocity[0], atol=1e-12 * G * STEP
        )
        np.testing.assert_allclose(
            device.reactions.to_numpy()[0, 3:],
            report.impulses[1],
            atol=1e-12 * load * G * STEP,
        )
        plate.position = (
            plate.position + STEP * plate.jacobian[:3, 0] * system.velocity[0]
        )
    assert report.impulses[1, 2] > 0.5 * load * G * STEP, (
        "the bed pushed the box up"
    )


def test_an_articulated_box_rests_on_sand():
    """A free box link coupled through `PoolCoupling`, its 6 dofs unknowns of the solve, settles on a bed at 10 ms
    steps, within a spacing of the sand around it as the unwalled bed slumps."""
    half, depth, box = 0.09, 0.09, 0.045
    cooked = _cooked((-half, -half, 0.0), (half, half, depth))
    mass = 3000.0 * (2 * box) ** 3
    inertia = mass * (2 * box) ** 2 / 6.0
    builder = TemplateBuilder()
    link = builder.add_link(
        "box",
        -1,
        JointType.FREE,
        mass=mass,
        inertia=(inertia, inertia, inertia),
        initial=(1.0, 0.0, 0.0, 0.0, 0.0, 0.0, depth + box + 0.005),
    )
    builder.add_shape(
        link, ShapeKind.BOX, np.full(3, box), material=Material(friction=0.5)
    )
    runner = Runner(builder.build(), 1, dt=STEP, substeps=1, real=vd.f64)
    options = MixedContinuumOptions(
        gravity=(0.0, 0.0, -GRAVITY), ground_friction=0.5, iterations=30
    )
    coupling = PoolCoupling(
        runner.scene, runner.shapes[0], MixedContinuum(cooked, options)
    )
    speeds = []
    for step in range(40):
        coupling.step(STEP)
        if step >= 35:
            speeds.append(runner.v[0, :6].copy())
    q = runner.q[0]
    x = coupling.solver.positions
    away = ~(np.abs(x[:, :2]) < box + SPACING).all(axis=1)
    assert abs(q[6] - box - x[away, 2].max()) < SPACING
    assert np.linalg.norm(q[4:6]) < 0.01
    assert np.linalg.norm(np.mean(speeds, axis=0)) < 0.05


@pytest.mark.parametrize("iterations, anderson", [(20, 0), (3, 5)])
def test_a_bed_on_the_ground_steps_as_the_reference(iterations, anderson):
    """Warm-started over 3 steps. Anderson's least squares grow rounding by about 1e6 over 20 sweeps, so the mixed
    solve is compared over a few."""
    half = 0.09
    cooked = _cooked((-half, -half, 0.0), (half, half, 0.09))
    device, reference = _pair(cooked, iterations, anderson)
    floor = [Shape("plane", position=np.array([0.0, 0.0, FLOOR]), friction=0.5)]
    for _ in range(3):
        device.step(STEP)
        report = reference.step(STEP, floor)
        _assert_steps_alike(device, reference, report, iterations)


def test_a_bed_stops_on_the_sweep_the_reference_does():
    """With a tolerance, each step's sweeps stop where the reference's do, short of the cap."""
    half, cap = 0.09, 200
    cooked = _cooked((-half, -half, 0.0), (half, half, 0.09))
    device, reference = _pair(cooked, cap, 0, tolerance=2e-3)
    floor = [Shape("plane", position=np.array([0.0, 0.0, FLOOR]), friction=0.5)]
    sweeps = []
    for _ in range(3):
        device.step(STEP)
        report = reference.step(STEP, floor)
        assert 1 < len(report.history) < cap
        assert len(device.residuals) == len(report.history)
        _assert_steps_alike(device, reference, report, cap)
        sweeps.append(len(report.history))
    assert device.stats()["iterations"] == max(sweeps)
