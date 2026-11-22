"""Soft solids promoted into the pools' islands (`solids.py`): the tets' Newton terms against their energy, a solid's
particles as one island that keeps its shape in free fall, a squeeze that shortens it by the load over its stiffness,
and a solid resting on the ground as linear elements predict, its contacts carrying its weight."""

from dataclasses import dataclass
from typing import Annotated

import numpy as np
import vernon_dsl as vd
from deformable_harness import NO_GRAVITY, grid_solid, solid, spawned
from engine.physics.bodies import Scene, SleepOptions
from engine.physics.deformable_pool import (
    DeformableBlock,
    DeformableMaterial,
    DeformablePool,
)
from engine.physics.elements import (
    TET_FIELDS,
    TET_INVERSE,
    TET_LAMBDA,
    TET_MU,
    TET_VOLUME,
    tet_directional,
    tet_hessian_times,
)
from engine.physics.islands import (
    STAT_ITERATIONS,
    STAT_ITERATIVE,
    STAT_LARGEST,
    ContactStep,
)
from engine.physics.template import GRAVITY, Material, ShapeKind
from engine.physics.vbd import TETS

SIDE = 0.1
RADIUS = 0.005


@vd.kernel(workgroup_size=(1, 1, 1))
def _tet_newton_terms(
    x: vd.TensorView[vd.f64, (4, 3), vd.read],
    d: vd.TensorView[vd.f64, (4, 3), vd.read],
    record: vd.TensorView[vd.f64, (TET_FIELDS,), vd.read],
    lines: vd.TensorView[vd.f64, (2,), vd.write],
    products: vd.TensorView[vd.f64, (4, 3), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    if gid[0] == 0:
        slope, curvature = tet_directional(
            x[0], x[1], x[2], x[3], d[0], d[1], d[2], d[3], record
        )
        lines[0] = slope
        lines[1] = curvature
        for corner in vd.static(range(4)):
            products[corner] = tet_hessian_times(
                x[0], x[1], x[2], x[3], d[0], d[1], d[2], d[3], record, corner
            )


def _tet_energy(x, record):
    inverse = record[TET_INVERSE : TET_INVERSE + 9].reshape(3, 3)
    f = (x[1:] - x[0]).T @ inverse
    mu, lam = record[TET_MU], record[TET_LAMBDA]
    j = np.linalg.det(f)
    return record[TET_VOLUME] * (
        0.5 * mu * (np.sum(f * f) - 3.0) + 0.5 * lam * (j - 1.0 - mu / lam) ** 2
    )


def _corner_jacobian(record):
    """`dF/dx` (9 x 12, `F` row-major) of a tet from its record."""
    inverse = record[TET_INVERSE : TET_INVERSE + 9].reshape(3, 3)
    weights = np.vstack([-inverse.sum(axis=0), inverse])
    return np.einsum("ik,cj->ijck", np.eye(3), weights).reshape(9, 12)


@dataclass
class _Spawned:
    """A cube spawned into a pool to promote, with its rows as the pool derived them."""

    pool: DeformablePool
    handle: DeformableBlock
    positions: np.ndarray
    tets: np.ndarray
    records: np.ndarray
    inverse_mass: np.ndarray


def _solid(cells=(2, 2, 2), material=None, position=(0.0, 0.0, 0.0)):
    positions, tets = grid_solid(
        (SIDE, SIDE, SIDE),
        cells,
        origin=(-0.5 * SIDE, -0.5 * SIDE, -0.5 * SIDE),
    )
    spawn = solid(
        positions,
        tets,
        material or DeformableMaterial.solid(1e3, 1e4, 0.3),
        position=position,
    )
    pool, (handle,) = spawned(spawn, gravity=NO_GRAVITY)
    return _Spawned(
        pool,
        handle,
        pool.positions(handle),
        pool.corners(handle, TETS),
        pool.records(handle, TETS)[:, :TET_FIELDS],
        pool.inverse_masses(handle),
    )


def _promote(scene: Scene, cube: _Spawned, **kw):
    return scene.promote_solid(0, cube.pool, cube.handle, radius=RADIUS, **kw)


def _box_inertia(mass, half):
    x, y, z = half
    return mass / 3.0 * np.array([y * y + z * z, x * x + z * z, x * x + y * y])


class _Runner:
    def __init__(self, scene: Scene, dt: float, substeps: int) -> None:
        scene.write_settings(dt, substeps)
        self.scene = scene
        self.step = ContactStep.for_scene(scene, substeps)
        self.arguments = scene.step_arguments()

    def run(self, steps: int) -> None:
        for _ in range(steps):
            self.step(*self.arguments)

    def positions(self, solid) -> np.ndarray:
        q = self.scene.bodies.storages["q"].to_numpy().astype(np.float64)
        return q[
            [self.scene.bodies.row(particle) for particle in solid.particles],
            4:7,
        ]


def test_the_tets_newton_terms_are_the_energys_derivative_and_gauss_newton_hessian():
    rng = np.random.default_rng(3)
    cube = _solid((1, 1, 1))
    tet = cube.tets[0]
    record = cube.records[0]
    x = cube.positions[tet] + 0.02 * rng.standard_normal((4, 3))
    d = rng.standard_normal((4, 3))
    lines = vd.storage.zeros(dtype=vd.f64, shape=(2,))
    products = vd.storage.zeros(dtype=vd.f64, shape=(4, 3))
    _tet_newton_terms(
        vd.storage.from_numpy(x),
        vd.storage.from_numpy(d),
        vd.storage.from_numpy(record),
        lines,
        products,
        grid=(1, 1, 1),
    )
    slope, curvature = lines.to_numpy()
    step = 1e-6
    numeric = (
        _tet_energy(x + step * d, record) - _tet_energy(x - step * d, record)
    ) / (2.0 * step)
    np.testing.assert_allclose(slope, numeric, rtol=1e-7)
    # The Gauss-Newton Hessian `V (mu B^T B + lambda c c^T)`, with `B = dF/dx` and `c = dJ/dx`.
    b = _corner_jacobian(record)
    f = (x[1:] - x[0]).T @ record[TET_INVERSE : TET_INVERSE + 9].reshape(3, 3)
    cofactor = np.linalg.det(f) * np.linalg.inv(f).T
    c = b.T @ cofactor.reshape(9)
    hessian = record[TET_VOLUME] * (
        record[TET_MU] * b.T @ b + record[TET_LAMBDA] * np.outer(c, c)
    )
    np.testing.assert_allclose(
        products.to_numpy().reshape(12), hessian @ d.reshape(12), rtol=1e-10
    )
    np.testing.assert_allclose(
        curvature, d.reshape(12) @ hessian @ d.reshape(12), rtol=1e-10
    )


def test_a_solid_in_free_fall_is_one_island_and_keeps_its_shape():
    cube = _solid(position=(0.0, 0.0, 1.0))
    cube.pool.set_velocities(cube.handle, (0.3, 0.0, 0.0))
    scene = Scene(1, capacity=64, pair_capacity=64)
    promoted = _promote(scene, cube)
    cube.pool.validate()
    runner = _Runner(scene, 0.01, 2)
    steps = 20
    runner.run(steps)
    stats = scene.contact_stats.to_numpy()
    assert stats[STAT_LARGEST] == cube.positions.shape[0]
    assert stats[STAT_ITERATIVE] == 2
    # Semi-implicit Euler: after n substeps of h the fall is g h^2 n (n + 1) / 2.
    h = 0.005
    n = 2 * steps
    moved = runner.positions(promoted) - cube.positions
    expected = np.array(
        [0.3 * h * n, 0.0, -GRAVITY * h * h * n * (n + 1) / 2.0]
    )
    np.testing.assert_allclose(
        moved, np.broadcast_to(expected, moved.shape), atol=1e-12
    )
    scene.validate(device=True)


def test_a_squeezed_solid_shortens_by_the_load_over_its_stiffness():
    """A frictionless plate pushed with a force `F` presses a cube against a fixed wall, in zero gravity. The plate
    imposes a uniform shortening the linear tets represent exactly, so the cube settles at the strain `F / (E A)` to
    the second order in the strain. (Two pushed plates would not settle: forces fixed in the world turn the pressed
    pair further once it tilts.)"""
    young, force = 1e4, 1.0
    cube = _solid(material=DeformableMaterial.solid(1e3, young, 0.3, 0.01))
    scene = Scene(1, capacity=64, pair_capacity=128, gravity=(0.0, 0.0, 0.0))
    scene.sleep = SleepOptions(time=0.0)
    slick = scene.add_material(Material(friction=0.0))
    promoted = _promote(scene, cube, material=slick)
    half = (0.02, 0.1, 0.1)
    offset = 0.5 * SIDE + RADIUS + half[0]
    scene.attach_shape(
        None,
        ShapeKind.BOX,
        half,
        world=0,
        position=(-offset, 0.0, 0.0),
        material=slick,
    )
    plate = scene.spawn_body(
        0,
        mass=0.5,
        inertia=_box_inertia(0.5, half),
        position=(offset, 0.0, 0.0),
    )
    scene.attach_shape(plate, ShapeKind.BOX, half, material=slick)
    scene.set_wrench(plate, force=(-force, 0.0, 0.0))
    runner = _Runner(scene, 0.01, 4)
    runner.run(200)
    x = runner.positions(promoted)
    expected = force / (young * SIDE * SIDE)
    np.testing.assert_allclose(
        1.0 - np.ptp(x[:, 0]) / SIDE, expected, rtol=0.02
    )
    # Free of friction, the sides bulge by the Poisson ratio.
    np.testing.assert_allclose(
        np.ptp(x[:, 1:], axis=0) / SIDE - 1.0, 0.3 * expected, rtol=0.05
    )
    assert (
        scene.contact_stats.to_numpy()[STAT_ITERATIONS]
        < scene.solver.newton_iterations
    )
    scene.validate(device=True)


def _linear_sag(cube: _Spawned, young, poisson):
    """The vertices' displacements under gravity on a frictionless floor by linear elements on the tets: the floor
    holds the bottom vertices' heights, and the bottom center's sideways motion and a bottom edge vertex's `y` hold
    the rigid motions, which the symmetric load leaves without reactions."""
    mu, lam = (
        young / (2.0 * (1.0 + poisson)),
        young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson)),
    )
    n = cube.positions.shape[0]
    stiffness = np.zeros((3 * n, 3 * n))
    transpose = np.eye(9).reshape(3, 3, 9).transpose(1, 0, 2).reshape(9, 9)
    for tet, record in zip(cube.tets, cube.records, strict=True):
        b = _corner_jacobian(record)
        trace = b.T @ np.eye(3).reshape(9)
        block = record[TET_VOLUME] * (
            mu * (b.T @ b + b.T @ transpose @ b) + lam * np.outer(trace, trace)
        )
        dofs = (3 * tet[:, None] + np.arange(3)).reshape(12)
        stiffness[np.ix_(dofs, dofs)] += block
    load = np.zeros((n, 3))
    load[:, 2] = -GRAVITY / cube.inverse_mass
    x = cube.positions
    bottom = np.flatnonzero(np.isclose(x[:, 2], x[:, 2].min()))
    center = bottom[np.argmin(np.linalg.norm(x[bottom, :2], axis=1))]
    edge = bottom[np.argmin(np.abs(x[bottom, 1]) - x[bottom, 0])]
    fixed = np.concatenate(
        [3 * bottom + 2, [3 * center, 3 * center + 1, 3 * edge + 1]]
    )
    free = np.setdiff1d(np.arange(3 * n), fixed)
    displacement = np.zeros(3 * n)
    displacement[free] = np.linalg.solve(
        stiffness[np.ix_(free, free)], load.reshape(-1)[free]
    )
    return displacement.reshape(n, 3)


def test_a_solid_rests_on_the_ground_as_linear_elements_predict_and_its_contacts_carry_its_weight():
    """Stiff enough that its strain, about 0.3%, leaves the Neo-Hookean energy linear to within 1%. The column's
    shortening is taken between its top and bottom layers: the near-rigid contacts sink each bottom vertex by its
    load, a few percent of the sag."""
    young, poisson = 1e5, 0.3
    cube = _solid(
        material=DeformableMaterial.solid(1e3, young, poisson, 0.01),
        position=(0.0, 0.0, 0.5 * SIDE + RADIUS),
    )
    scene = Scene(1, capacity=64, pair_capacity=64)
    scene.sleep = SleepOptions(time=0.0)
    slick = scene.add_material(Material(friction=0.0))
    scene.attach_plane(0, material=slick)
    promoted = _promote(scene, cube, material=slick)
    dt, substeps = 0.01, 4
    runner = _Runner(scene, dt, substeps)
    runner.run(150)
    z = cube.positions[:, 2]
    moved = runner.positions(promoted)[:, 2] - z
    predicted = _linear_sag(cube, young, poisson)[:, 2]
    top = np.isclose(z, z.max())
    bottom = np.isclose(z, z.min())
    np.testing.assert_allclose(
        moved[top].mean() - moved[bottom].mean(),
        predicted[top].mean(),
        rtol=0.01,
    )
    weight = 1e3 * SIDE**3 * GRAVITY
    np.testing.assert_allclose(
        scene.contact_impulses()[:, 0].sum(), weight * dt / substeps, rtol=1e-4
    )
    scene.validate(device=True)
