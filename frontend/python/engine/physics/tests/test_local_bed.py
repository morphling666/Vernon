"""Robot-local beds (`continuum_pool.FollowBeds`): a bed's window follows its body by whole lattice cells and holds
the lattice it spawned on, its walls hold a settling bed's edges where an open bed slumps, and a shifted bed steps
on at rest beside a world it leaves alone."""

import numpy as np
import vernon_dsl as vd
from engine.physics.continuum_cook import Sand
from engine.physics.continuum_pool import (
    REGION_BOX,
    ContinuumPool,
    ContinuumRegion,
    ContinuumTier,
    bed_slack,
    region_lattice,
)
from engine.physics.deformable_contact import ColliderCapacity
from engine.physics.ground import Plane
from engine.physics.mixed_step import (
    WORLD_WALL_CENTER,
    WORLD_WALL_HALF,
    WORLD_WALLS,
    MixedContinuumOptions,
)

SPACING = 0.03
PITCH = SPACING / 2
STEP = 0.005
FLOOR = 0.0
HALF = (0.09, 0.06)
DEPTH = 0.06


def _pool(iterations: int = 20) -> ContinuumPool:
    tier = ContinuumTier(
        worlds=2,
        points=2048,
        blocks=96,
        regions=2,
        lattice=2048,
        colliders=ColliderCapacity(
            colliders=1, vertices=8, triangles=12, bodies=1, dofs=1, library=1
        ),
    )
    options = MixedContinuumOptions(
        ground=Plane(offset=FLOOR),
        ground_friction=0.5,
        iterations=iterations,
        anderson=5,
        tolerance=1e-4,
    )
    pool = ContinuumPool(tier, vd.f64, options)
    for w in range(2):
        pool.set_world(w, ground=Plane(offset=FLOOR), ground_friction=0.5)
    pool.set_grid(SPACING, 2)
    return pool


def _bed(center=(0.0, 0.0)) -> ContinuumRegion:
    """A bed whose lowest points lie on the floor, where the ground holds them."""
    return ContinuumRegion(
        REGION_BOX,
        (*HALF, DEPTH / 2),
        Sand(),
        position=(center[0], center[1], FLOOR - PITCH / 2 + DEPTH / 2),
    )


def _lattice(center) -> np.ndarray:
    """The points a bed spawned at `center` holds, in lexicographic order."""
    pool = _pool()
    block = pool.spawn(1, _bed(center))
    return _sorted(pool.positions(block))


def _sorted(x: np.ndarray) -> np.ndarray:
    """`x` ordered by its half-pitch lattice coordinates, which rounding apart by an ulp does not reorder."""
    key = np.round(x / (0.5 * PITCH)).astype(np.int64)
    return x[np.lexsort((key[:, 2], key[:, 1], key[:, 0]))]


def _follow_to(pool: ContinuumPool, body) -> None:
    q = pool.rigid.q.to_numpy()
    q[0, 4:6] = body
    pool.rigid.q[0:1] = q
    pool.open(STEP)


def test_a_window_follows_its_body_by_whole_cells_on_its_spawn_lattice():
    pool = _pool()
    bed = pool.spawn(0, _bed(), follows=True)
    other = pool.spawn(1, _bed((0.3, 0.0)))
    pool.follow(0, 0)
    cells = region_lattice(REGION_BOX, (*HALF, DEPTH / 2), PITCH, np.float64)
    assert bed.count == cells.inside + bed_slack(cells.cells)
    beside = pool.positions(other)

    # More than a cell from the window's center the window shifts a cell an interval, and within one it stays.
    for expected in ((1, 0), (2, 0), (2, 0)):
        _follow_to(pool, (2.5 * PITCH, 0.0))
        assert pool.bed(0)["offset"] == expected
    assert pool.bed(0)["shift"] == (0, 0)
    np.testing.assert_allclose(
        _sorted(pool.positions(bed)), _lattice((2 * PITCH, 0.0)), atol=1e-12
    )
    row = pool.worlds.to_numpy()[0]
    assert row[WORLD_WALLS] == 1.0
    np.testing.assert_allclose(
        row[WORLD_WALL_CENTER : WORLD_WALL_CENTER + 2], (2 * PITCH, 0.0)
    )
    np.testing.assert_allclose(
        row[WORLD_WALL_HALF : WORLD_WALL_HALF + 2], np.asarray(HALF) - PITCH / 2
    )
    assert pool.worlds.to_numpy()[1, WORLD_WALLS] == 0.0

    # Diagonally and back, each shift fills the cells it enters from the rows the cells it left emptied.
    for _ in range(6):
        _follow_to(pool, (-1.2 * PITCH, 2.6 * PITCH))
        assert pool.bed(0)["short"] == 0
    assert pool.bed(0)["offset"] == (-1, 2)
    np.testing.assert_allclose(
        _sorted(pool.positions(bed)),
        _lattice((-PITCH, 2 * PITCH)),
        atol=1e-12,
    )
    pool.validate()
    np.testing.assert_array_equal(pool.positions(other), beside)


def _settle(follows: bool, steps: int) -> tuple[np.ndarray, np.ndarray]:
    pool = _pool()
    bed = pool.spawn(0, _bed(), follows=follows)
    start = pool.positions(bed)
    for _ in range(steps):
        pool.open(STEP)
        pool.step(STEP)
    return start, pool.positions(bed)


def test_walls_hold_a_beds_edges_where_an_open_bed_slumps():
    """Walls through a bed's outer points stand for the sand beyond them: its points stay where they spawned. Open,
    its edges slump outward and down."""
    start, walled = _settle(True, 60)
    _, open_bed = _settle(False, 60)
    assert np.abs(walled - start).max() < 0.01 * PITCH
    spread = (np.abs(open_bed[:, :2]) - np.asarray(HALF)).max()
    assert spread > PITCH, spread
    edge = np.abs(open_bed[:, 0]) > HALF[0] - PITCH
    assert open_bed[edge, 2].max() < start[:, 2].max() - PITCH


def test_a_shifted_bed_steps_on_at_rest():
    """The cells a window enters fill as its spawn placed them, so a bed at rest stays at rest as it shifts."""
    pool = _pool()
    bed = pool.spawn(0, _bed(), follows=True)
    pool.follow(0, 0)
    for _ in range(10):
        pool.open(STEP)
        pool.step(STEP)
    settled = pool.positions(bed)
    for _ in range(20):
        _follow_to(pool, (3.0 * PITCH, -2.0 * PITCH))
        pool.step(STEP)
    assert pool.bed(0)["offset"] == (2, -1)
    assert pool.bed(0)["short"] == 0
    x = pool.positions(bed)
    assert len(x) == len(settled)
    assert np.abs(pool.velocities(bed)).max() < 1e-3
    np.testing.assert_allclose(
        _sorted(x), _lattice((2 * PITCH, -PITCH)), atol=0.01 * PITCH
    )
    pool.validate()
