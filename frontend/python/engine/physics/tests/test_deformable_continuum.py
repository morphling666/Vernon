"""Deformables meeting continua (architecture.md 7.4): the continuum's points meet each deformable's surface over
the step its inertia carries it, and its touched vertices, unknowns of the Mixed solve, take their change into their
velocities before the deformables step.
A cloth lies on sand, momentum books across the exchange, and a world steps alike whatever the others hold."""

import numpy as np
import vernon_dsl as vd
from deformable_harness import DOWN, NO_GRAVITY, cloth, grid_cloth, masses
from engine.physics.continuum_cook import Sand
from engine.physics.continuum_pool import (
    REGION_BOX,
    ContinuumPool,
    ContinuumRegion,
    ContinuumTier,
)
from engine.physics.deformable_contact import ColliderCapacity
from engine.physics.deformable_pool import (
    DeformableMaterial,
    DeformablePool,
    fitting_tier,
)
from engine.physics.ground import Plane
from engine.physics.mixed_step import MixedContinuumOptions

SPACING = 0.03
STEP = 0.01
FLOOR = SPACING / 4
HALF = 0.09
DEPTH = 0.09
SHEET = 0.12


def _sheet(z: float, shift=(0.0, 0.0), mass: float | None = None):
    positions, triangles = grid_cloth(
        (SHEET, SHEET),
        (8, 8),
        (-SHEET / 2 + shift[0], -SHEET / 2 + shift[1], z),
    )
    return cloth(
        positions,
        triangles,
        DeformableMaterial.cloth(damping=2e-3),
        mass=mass,
    )


def _pools(
    spawns, worlds: int = 2, gravity=DOWN, ground: Plane | None = None
) -> tuple[ContinuumPool, DeformablePool]:
    sand = ContinuumPool(
        ContinuumTier(
            worlds=worlds,
            points=1024,
            blocks=64,
            regions=2,
            lattice=2048,
            colliders=ColliderCapacity(
                colliders=1,
                vertices=8,
                triangles=12,
                bodies=1,
                dofs=1,
                library=1,
            ),
        ),
        vd.f64,
        MixedContinuumOptions(ground=ground, iterations=30, anderson=5),
    )
    deformables = DeformablePool(
        fitting_tier(spawns, worlds=worlds, trees=True), vd.f64
    )
    for w in range(worlds):
        sand.set_world(w, gravity=gravity, ground=ground, ground_friction=0.5)
        deformables.set_world(w, gravity, ground)
    sand.set_grid(SPACING, 2)
    sand.couple_deformables(deformables)
    return sand, deformables


def _step(sand: ContinuumPool, deformables: DeformablePool) -> None:
    sand.open(STEP)
    deformables.open_surfaces(STEP)
    sand.step(STEP)
    deformables.step(STEP)


def _bed(position=(0.0, 0.0, DEPTH / 2), half=(HALF, HALF, DEPTH / 2)):
    return ContinuumRegion(REGION_BOX, half, Sand(), position=position)


def test_a_cloth_lies_on_sand():
    sheet = _sheet(DEPTH + 0.02)
    sand, deformables = _pools([sheet], ground=Plane(offset=FLOOR))
    bed = sand.spawn(0, _bed())
    handle = deformables.spawn(0, sheet)
    for _ in range(60):
        _step(sand, deformables)
    x = deformables.positions(handle)
    v = deformables.velocities(handle)
    points = sand.positions(bed)
    under = np.all(np.abs(points[:, :2]) < SHEET / 2, axis=1)
    top = points[under, 2].max()
    # Without the coupling the cloth falls through the bed to the floor, nine centimeters down.
    assert x[:, 2].min() > top - SPACING / 4, (x[:, 2].min(), top)
    assert x[:, 2].max() < top + SPACING, (x[:, 2].max(), top)
    assert np.abs(v).max() < 0.05, np.abs(v).max()


def test_momentum_books_across_the_exchange():
    """Without gravity or ground a heavy cloth thrown at a block of sand hands it its momentum: what the cloth loses
    the sand gains, the cloth's own solve keeping its momentum to its convergence."""
    sheet = _sheet(0.06 + 0.012, mass=0.3)
    sand, deformables = _pools([sheet], gravity=NO_GRAVITY)
    block = sand.spawn(0, _bed((0.0, 0.0, 0.03), (0.06, 0.06, 0.03)))
    handle = deformables.spawn(0, sheet)
    deformables.set_velocities(handle, (0.0, 0.0, -0.5))
    m = masses(deformables, handle)

    def momenta() -> tuple[np.ndarray, np.ndarray]:
        return (
            m @ deformables.velocities(handle),
            block.mass * sand.velocities(block).sum(axis=0),
        )

    start = sum(momenta())
    for _ in range(12):
        _step(sand, deformables)
    sheet_p, sand_p = momenta()
    assert sand_p[2] < 0.5 * start[2], (sand_p, start)
    np.testing.assert_allclose(
        sheet_p + sand_p, start, atol=0.02 * abs(start[2])
    )


def test_a_world_steps_alike_whatever_the_others_hold():
    def run(other: bool):
        sheet = _sheet(DEPTH + 0.02)
        sand, deformables = _pools([sheet], ground=Plane(offset=FLOOR))
        bed = sand.spawn(0, _bed())
        handle = deformables.spawn(0, sheet)
        sand.spawn(1, _bed())
        if other:
            deformables.spawn(1, _sheet(DEPTH + 0.01, shift=(0.02, -0.01)))
        for _ in range(10):
            _step(sand, deformables)
        return (
            deformables.positions(handle),
            deformables.velocities(handle),
            sand.positions(bed),
            sand.velocities(bed),
        )

    alone, beside = run(False), run(True)
    for a, b in zip(alone, beside, strict=True):
        np.testing.assert_array_equal(a, b)
