"""Mixed MPM's NumPy reference step (`mixed_mpm.py`): the local Coulomb solve meets its law in 3 and 6 dimensions,
free fall is exact, internal stress keeps momentum, a walled bed carries its weight on the ground and stays still,
a 25° heap stops above that friction angle and flows below it, repeats are bit-identical, the warm start shortens the
solve, Anderson mixing reaches the plain sweeps' solution in fewer sweeps, a loaded body in the solve rests on the
bed at its weight, cells count the volume colliders fill, and drives stiffen their dofs in the solve."""

import numpy as np
import pytest
from engine.physics.continuum_cook import (
    ContinuumBody,
    Sand,
    box_points,
    cook_continuum,
)
from engine.physics.mixed_mpm import (
    BASIS,
    Frame,
    MixedOptions,
    MixedWorld,
    Shape,
    System,
    cone_slope,
    drive_inertia,
    local_step,
    step_sizes,
)
from engine.physics.template import (
    ACT_CONTROL,
    ACT_FIELDS,
    ACT_GEAR,
    ACT_KP,
    ACT_KV,
    MotorControl,
)

SPACING = 0.03
STEP = 0.01
G = 9.81


def _world(
    low,
    high,
    spacing=SPACING,
    velocity=(0.0, 0.0, 0.0),
    friction_angle=30.0,
    **options,
) -> MixedWorld:
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points(low, high, spacing),
                Sand(friction_angle=friction_angle),
                velocity,
            )
        ],
        spacing,
    )
    return MixedWorld(cooked, MixedOptions(**options), origin=np.zeros(3))


def _wall(axis: int, sign: float, at: float, friction: float = 0.0) -> Shape:
    """A plane at `sign * at` along `axis` facing the origin."""
    z = np.zeros(3)
    z[axis] = -sign
    x = np.cross([0.0, 0.0, 1.0] if abs(z[2]) < 0.9 else [1.0, 0.0, 0.0], z)
    x /= np.linalg.norm(x)
    position = np.zeros(3)
    position[axis] = sign * at
    return Shape(
        "plane",
        position=position,
        rotation=np.stack([x, np.cross(z, x), z], axis=1),
        friction=friction,
    )


def _floor(at: float = SPACING / 4, friction: float = 0.5) -> Shape:
    """The ground under sand filled from z = 0: cones measure from point centers, a quarter spacing up."""
    return Shape("plane", position=np.array([0.0, 0.0, at]), friction=friction)


def _box_walls(half: float, spacing: float = SPACING) -> list[Shape]:
    """Frictionless walls around sand filling `|x|, |y| <= half`, at its outermost point centers."""
    return [
        _wall(axis, sign, half - spacing / 4)
        for axis in range(2)
        for sign in (1.0, -1.0)
    ]


def test_stress_basis_is_orthonormal_and_the_cone_matches_drucker_prager():
    gram = np.einsum("rij,qij->rq", BASIS, BASIS)
    np.testing.assert_allclose(gram, np.eye(6), atol=1e-15)
    np.testing.assert_allclose(np.einsum("rii->r", BASIS[1:]), 0.0, atol=1e-15)
    # A stress on the cone: sqrt(J2) = sin(phi) p, Mohr-Coulomb in plane strain without dilation.
    mu_hat = np.sin(np.radians(30.0))
    coordinates = np.array([1.0, cone_slope(30.0), 0.0, 0.0, 0.0, 0.0])
    tensor = np.einsum("r,rij->ij", coordinates, BASIS)
    p = np.trace(tensor) / 3.0
    deviator = tensor - p * np.eye(3)
    np.testing.assert_allclose(
        np.sqrt(0.5 * np.sum(deviator**2)), mu_hat * p, rtol=1e-12
    )


@pytest.mark.parametrize("d", [3, 6])
def test_the_local_step_converges_to_coulombs_law(d):
    # Blocks conditioned up to 4, past the cells' (below 2) and the cones'.
    rng = np.random.default_rng(d)
    b = 2000
    q, _ = np.linalg.qr(rng.normal(size=(b, d, d)))
    w = np.einsum("bij,bj,bkj->bik", q, rng.uniform(1.0, 4.0, size=(b, d)), q)
    u0 = rng.normal(size=(b, d))
    mu = rng.uniform(0.0, 1.2, size=b)
    rho = step_sizes(w)
    r = np.zeros((b, d))
    for _ in range(3000):
        r = local_step(u0 + np.einsum("bij,bj->bi", w, r), r, mu, rho)
    u = u0 + np.einsum("bij,bj->bi", w, r)
    tol = 1e-7
    tangent = np.linalg.norm(r[:, 1:], axis=1)
    slip = np.linalg.norm(u[:, 1:], axis=1)
    assert np.all(r[:, 0] >= 0.0)
    assert np.all(u[:, 0] >= -tol)
    assert np.all(np.abs(r[:, 0] * u[:, 0]) <= tol)
    assert np.all(tangent <= mu * r[:, 0] * (1 + 1e-9) + 1e-12)
    loaded = (slip > 1e-4) & (r[:, 0] > 1e-4)
    np.testing.assert_allclose(
        tangent[loaded], mu[loaded] * r[loaded, 0], rtol=1e-6, atol=tol
    )
    cosine = -np.einsum("bi,bi->b", r[loaded, 1:], u[loaded, 1:]) / (
        tangent[loaded] * slip[loaded] + 1e-300
    )
    assert np.all(cosine[mu[loaded] > 1e-2] > 1.0 - 1e-5)
    # Separating, sticking and sliding blocks all occur.
    sticking = (slip < tol) & (r[:, 0] > 1e-4)
    assert (
        (r[:, 0] == 0).sum() > 100
        and sticking.sum() > 20
        and loaded.sum() > 100
    )


def test_a_bilateral_block_holds_its_normal_velocity():
    w = np.array([[[2.0, 0.3, 0.0], [0.3, 1.0, 0.0], [0.0, 0.0, 1.0]]])
    gamma = np.array([[0.5, 0.2, -0.1]])
    r = local_step(
        gamma,
        np.zeros((1, 3)),
        np.array([0.5]),
        step_sizes(w),
        np.array([True]),
        1.0 / w[:, 0, 0],
    )
    np.testing.assert_allclose(r, [[-0.25, 0.0, 0.0]])


def test_free_fall_is_exact():
    world = _world(
        (0.0, 0.0, 0.0),
        (0.12, 0.12, 0.12),
        velocity=(0.3, -0.2, 1.0),
        iterations=5,
    )
    start = world.positions.copy()
    for _ in range(10):
        world.step(STEP)
    n = 10
    gravity = np.array([0.0, 0.0, -G])
    expected = (
        start
        + n * STEP * np.array([0.3, -0.2, 1.0])
        + 0.5 * n * (n + 1) * STEP**2 * gravity
    )
    np.testing.assert_allclose(world.positions, expected, atol=1e-12)
    np.testing.assert_allclose(world.stress, 0.0, atol=1e-9)


def test_internal_stress_keeps_momentum():
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points((0.0, 0.0, 0.0), (0.09, 0.09, 0.09), SPACING),
                Sand(),
                (1.0, 0.2, 0.0),
            ),
            ContinuumBody(
                box_points((0.12, 0.0, 0.0), (0.21, 0.09, 0.09), SPACING),
                Sand(),
                (-1.0, 0.0, 0.1),
            ),
        ],
        SPACING,
    )
    world = MixedWorld(
        cooked,
        MixedOptions(gravity=(0.0, 0.0, 0.0), iterations=50),
        origin=np.zeros(3),
    )
    momentum = (cooked.mass[:, None] * world.velocities).sum(axis=0)
    for _ in range(8):
        world.step(STEP)
    assert np.abs(world.stress).max() > 1.0
    np.testing.assert_allclose(
        (cooked.mass[:, None] * world.velocities).sum(axis=0),
        momentum,
        atol=1e-12,
    )


def test_a_walled_bed_carries_its_weight_and_stays_still():
    half = 0.12
    world = _world(
        (-half, -half, 0.0), (half, half, 0.12), iterations=400, tolerance=1e-5
    )
    shapes = [_floor()] + _box_walls(half)
    weight = world.cooked.mass.sum() * G
    start = world.positions.copy()
    for _ in range(10):
        report = world.step(STEP, shapes)
    assert report.iterations < 400
    np.testing.assert_allclose(-report.impulses[0, 2] / STEP, weight, rtol=1e-3)
    assert np.abs(world.velocities).max() < 1e-3
    assert np.abs(world.positions - start).max() < 1e-3


def _heap_drop(friction_angle: float) -> tuple[float, float]:
    """How far the mean height of a 25° wedge of sand between frictionless walls drops in 1.5 s, and its fastest
    point's speed then. Its apex settles by about half a cell either way, as points fill the partly filled cells
    there, for about 1.2 s, and the rough floor holds its toe."""
    spacing, half, slope = 0.02, 0.16, np.tan(np.radians(25.0))
    points = box_points((-half, 0.0, 0.0), (half, 0.04, half * slope), spacing)
    points = points[points[:, 2] <= half * slope - slope * np.abs(points[:, 0])]
    cooked = cook_continuum(
        [ContinuumBody(points, Sand(friction_angle=friction_angle))], spacing
    )
    world = MixedWorld(
        cooked, MixedOptions(iterations=300, tolerance=1e-4), origin=np.zeros(3)
    )
    inset = spacing / 4
    shapes = [
        _floor(inset, 0.8),
        _wall(1, -1.0, -inset),
        _wall(1, 1.0, 0.04 - inset),
    ]
    start = world.positions.copy()
    for _ in range(150):
        world.step(STEP, shapes)
    x = world.positions
    assert x[:, 2].min() > inset - 1e-9
    return float(start[:, 2].mean() - x[:, 2].mean()), float(
        np.abs(world.velocities).max()
    )


def test_a_heap_holds_below_its_friction_angle_and_flows_above_it():
    drop, speed = _heap_drop(35.0)
    assert drop < 0.005 and speed < 0.01
    drop, _ = _heap_drop(15.0)
    assert drop > 0.008


def test_repeats_are_bit_identical():
    runs = []
    for _ in range(2):
        world = _world(
            (0.0, 0.0, 0.03),
            (0.09, 0.09, 0.12),
            velocity=(0.2, 0.0, -0.5),
            iterations=30,
        )
        for _ in range(5):
            world.step(STEP, [Shape("plane")])
        runs.append(
            (
                world.positions.copy(),
                world.velocities.copy(),
                world.stress.copy(),
            )
        )
    for a, b in zip(*runs, strict=True):
        assert np.array_equal(a, b)


def test_the_warm_start_shortens_the_solve():
    half = 0.09
    world = _world(
        (-half, -half, 0.0), (half, half, 0.09), iterations=1000, tolerance=1e-5
    )
    shapes = [_floor()] + _box_walls(half)
    cold = world.step(STEP, shapes).iterations
    warm = world.step(STEP, shapes).iterations
    assert warm < cold / 2


def test_anderson_mixing_reaches_the_plain_sweeps_solution_in_fewer_sweeps():
    half = 0.12
    solved = []
    for anderson in (0, 5):
        world = _world(
            (-half, -half, 0.0),
            (half, half, 0.09),
            iterations=20000,
            tolerance=1e-8,
            anderson=anderson,
        )
        plate = Frame(
            position=np.array([0.0, 0.0, 0.09 + 0.05]),
            system=0,
            jacobian=np.array([[0, 0, 1, 0, 0, 0]], float).T,
        )
        system = System(inertia=np.array([[2.0]]), velocity=np.array([-0.3]))
        shapes = (
            [_floor()]
            + _box_walls(half)
            + [Shape("box", (0.045, 0.045, 0.05), frame=0, friction=0.5)]
        )
        report = world.step(STEP, shapes, [plate], [system])
        solved.append((report.iterations, world.velocities, system.velocity))
    (plain, plain_v, plain_body), (mixed, mixed_v, mixed_body) = solved
    assert mixed < plain / 3
    np.testing.assert_allclose(mixed_v, plain_v, atol=1e-3 * G * STEP)
    np.testing.assert_allclose(mixed_body, plain_body, atol=1e-3 * G * STEP)


def test_a_loaded_body_in_the_solve_rests_at_its_weight():
    half = 0.12
    world = _world(
        (-half, -half, 0.0), (half, half, 0.09), iterations=400, tolerance=1e-5
    )
    load = 2.0
    plate = Frame(
        position=np.array([0.0, 0.0, 0.09 + 0.05]),
        system=0,
        jacobian=np.array([[0, 0, 1, 0, 0, 0]], float).T,
    )
    system = System(inertia=np.array([[load]]), velocity=np.zeros(1))
    shapes = (
        [_floor()]
        + _box_walls(half)
        + [Shape("box", (0.045, 0.045, 0.05), frame=0, friction=0.5)]
    )
    pushes = []
    for _ in range(30):
        system.velocity = system.velocity + STEP * np.array([-G])
        report = world.step(STEP, shapes, [plate], [system])
        plate.position = (
            plate.position + STEP * plate.jacobian[:3, 0] * system.velocity[0]
        )
        pushes.append(report.impulses[-1, 2] / STEP)
    assert abs(system.velocity[0]) < 1e-3
    np.testing.assert_allclose(np.mean(pushes[-5:]), load * G, rtol=1e-2)
    assert plate.position[2] - 0.05 > 0.09 - 2 * SPACING


def test_cells_count_the_volume_colliders_fill():
    world = _world((0.0, 0.0, 0.0), (0.06, 0.06, 0.06))
    point_cell, cell_coords, *_ = world._grid()
    filled = (
        world._collider_volume(
            cell_coords, [_floor(SPACING / 2), _wall(0, 1.0, 0.06, 0.0)], []
        )
        / SPACING**3
    )
    lowest = cell_coords[:, 2] == cell_coords[:, 2].min()
    np.testing.assert_allclose(filled[lowest], 0.5)
    np.testing.assert_allclose(filled[~lowest], 0.0)


def test_drives_stiffen_their_dofs_by_the_implicit_linearization():
    actuators = np.zeros((4, ACT_FIELDS))
    actuators[:, ACT_CONTROL] = [
        MotorControl.POSITION,
        MotorControl.VELOCITY,
        MotorControl.TORQUE,
        MotorControl.NONE,
    ]
    actuators[:, ACT_GEAR] = 2.0
    actuators[:, ACT_KP] = 20.0
    actuators[:, ACT_KV] = 0.5
    np.testing.assert_allclose(
        drive_inertia(actuators, STEP),
        [4.0 * (STEP * 0.5 + STEP**2 * 20.0), 4.0 * STEP * 0.5, 0.0, 0.0],
    )
