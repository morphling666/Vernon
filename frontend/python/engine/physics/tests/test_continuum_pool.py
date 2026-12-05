"""The pooled continua (`continuum_pool.py`): regions sampled on the device as the host counts them, despawned rows
emptied and reused, identical worlds stepping as one `MixedContinuumWorld`, a world stepping alike whatever the others
hold, worlds stepping apart, and the device
coupling: a free box pushed by the sand it falls on, and an articulation's link responding through its system."""

import numpy as np
import vernon_dsl as vd
from engine.physics.continuum_cook import (
    ContinuumBody,
    Sand,
    box_points,
    cook_continuum,
)
from engine.physics.continuum_pool import (
    REGION_BOX,
    REGION_CAPSULE,
    REGION_SPHERE,
    ContinuumPool,
    ContinuumRegion,
    ContinuumTier,
    LibraryShape,
)
from engine.physics.deformable_contact import ColliderCapacity, box_collider
from engine.physics.deformable_coupling import RigidRows, TreeRows
from engine.physics.ground import Plane
from engine.physics.kernels import (
    PRISMATIC,
    SIZE_CONFIGS,
    SIZE_DOFS,
    SIZE_FIELDS,
    SIZE_LINKS,
)
from engine.physics.mixed_step import MixedContinuumOptions, MixedContinuumWorld
from engine.physics.template import GRAVITY, MAT_FIELDS, ShapeKind

SPACING = 0.03
STEP = 0.01
G = 9.81
FLOOR = SPACING / 4
HALF = 0.09
DEPTH = 0.09
BOX = 0.045


def _tier(worlds: int = 2) -> ContinuumTier:
    return ContinuumTier(
        worlds=worlds,
        points=1024,
        blocks=64,
        regions=4,
        lattice=2048,
        colliders=ColliderCapacity(
            colliders=2, vertices=64, triangles=64, bodies=1, dofs=1, library=2
        ),
    )


def _options(
    iterations: int = 10, tolerance: float = 0.0
) -> MixedContinuumOptions:
    return MixedContinuumOptions(
        ground=Plane(offset=FLOOR),
        ground_friction=0.5,
        iterations=iterations,
        anderson=5,
        tolerance=tolerance,
    )


def _bed() -> ContinuumRegion:
    return ContinuumRegion(
        REGION_BOX,
        (HALF, HALF, DEPTH / 2),
        Sand(),
        position=(0.0, 0.0, DEPTH / 2),
    )


def _pool(
    worlds: int = 2, iterations: int = 10, tolerance: float = 0.0
) -> ContinuumPool:
    pool = ContinuumPool(_tier(worlds), vd.f64, _options(iterations, tolerance))
    for w in range(worlds):
        pool.set_world(w, ground=Plane(offset=FLOOR), ground_friction=0.5)
    pool.set_grid(SPACING, 2)
    return pool


def test_regions_fill_as_the_host_counts_and_a_despawn_empties_rows_a_spawn_reuses():
    pool = _pool()
    box = pool.spawn(
        0,
        ContinuumRegion(
            REGION_BOX, (0.06, 0.03, 0.045), Sand(), position=(0.1, 0.0, 0.2)
        ),
    )
    sphere = pool.spawn(
        1,
        ContinuumRegion(
            REGION_SPHERE, (0.05,), Sand(), position=(0.0, 0.3, 0.2)
        ),
    )
    turn = (np.cos(np.pi / 4), np.sin(np.pi / 4), 0.0, 0.0)
    capsule = pool.spawn(
        1,
        ContinuumRegion(
            REGION_CAPSULE,
            (0.03, 0.05),
            Sand(),
            position=(0.0, -0.3, 0.2),
            orientation=turn,
        ),
    )
    pool.validate()
    assert box.count == 8 * 4 * 6
    x = pool.positions(box)
    np.testing.assert_allclose(
        x.min(axis=0),
        [0.1 - 0.06 + 0.0075, -0.03 + 0.0075, 0.2 - 0.045 + 0.0075],
    )
    radial = np.linalg.norm(pool.positions(sphere) - [0.0, 0.3, 0.2], axis=1)
    assert radial.max() <= 0.05 and sphere.count > 0.4 * (0.1 / 0.015) ** 3
    # The capsule's axis turned onto -y: its points lie within its radius of the segment along y.
    c = pool.positions(capsule) - [0.0, -0.3, 0.2]
    along = np.clip(c[:, 1], -0.05, 0.05)
    assert (
        np.linalg.norm(
            c - np.stack([0 * along, along, 0 * along], axis=1), axis=1
        ).max()
        <= 0.03 + 1e-12
    )
    assert np.ptp(c[:, 1]) > np.ptp(c[:, 2])

    pool.despawn(sphere)
    pool.validate()
    material = pool.model.material.to_numpy()
    assert np.all(material[sphere.points] == -1)
    again = pool.spawn(
        1,
        ContinuumRegion(
            REGION_SPHERE, (0.04,), Sand(), position=(0.0, 0.3, 0.2)
        ),
    )
    assert again.first == sphere.first and again.count < sphere.count
    pool.validate()


def test_identical_worlds_step_as_one_world():
    pool = _pool()
    blocks = [pool.spawn(w, _bed()) for w in range(2)]
    cooked = cook_continuum(
        [
            ContinuumBody(
                box_points((-HALF, -HALF, 0.0), (HALF, HALF, DEPTH), SPACING),
                Sand(),
            )
        ],
        SPACING,
    )
    pool.set_grid(SPACING, 2, cooked.origin)
    single = MixedContinuumWorld(cooked, vd.f64, _options())
    np.testing.assert_allclose(
        pool.positions(blocks[0]), single.positions, atol=1e-15
    )
    for _ in range(3):
        pool.open(STEP)
        pool.step(STEP)
        single.step(STEP)
    # Anderson's least squares grow rounding by about 1e6 (test_mixed_step.py).
    for block in blocks:
        np.testing.assert_allclose(
            pool.velocities(block), single.velocities, atol=1e-8 * G * STEP
        )
        np.testing.assert_allclose(
            pool.positions(block), single.positions, atol=1e-8 * G * STEP * STEP
        )
    assert np.abs(single.velocities).max() > 0.01 * G * STEP, "the bed moved"


def test_a_world_steps_alike_whatever_the_others_hold():
    """A bed steps bit for bit alike beside a box of sand or a denser sphere: each world mixes its sweeps by its own
    Anderson weights, floors its nodes' masses by its own heaviest point and stops on its own residual."""

    def run(other: ContinuumRegion):
        pool = _pool(iterations=60, tolerance=2e-3)
        bed = pool.spawn(0, _bed())
        pool.spawn(1, other)
        sweeps = []
        for _ in range(3):
            pool.open(STEP)
            pool.step(STEP)
            sweeps.append(pool.mix.sweeps.to_numpy().copy())
        return pool.velocities(bed), pool.positions(bed), np.array(sweeps)

    box = ContinuumRegion(
        REGION_BOX, (0.06, 0.06, 0.03), Sand(), position=(0.0, 0.0, 0.03)
    )
    sphere = ContinuumRegion(
        REGION_SPHERE,
        (0.05,),
        Sand(density=2500.0),
        position=(0.02, 0.0, 0.06),
    )
    beside_box, beside_sphere = run(box), run(sphere)
    np.testing.assert_array_equal(beside_box[0], beside_sphere[0])
    np.testing.assert_array_equal(beside_box[1], beside_sphere[1])
    np.testing.assert_array_equal(beside_box[2][:, 0], beside_sphere[2][:, 0])
    assert np.abs(beside_box[0]).max() > 0.01 * G * STEP, "the bed moved"
    assert (beside_box[2] < 60).all() and (beside_sphere[2] < 60).all(), (
        "every world stopped short of the cap"
    )


def test_worlds_step_apart():
    pool = _pool(iterations=5)
    pool.set_world(1, gravity=(0.0, 0.0, 0.0), ground=None)
    falling = pool.spawn(
        0,
        ContinuumRegion(
            REGION_BOX, (0.06, 0.06, 0.03), Sand(), position=(0.0, 0.0, 0.5)
        ),
    )
    floating = pool.spawn(
        1,
        ContinuumRegion(
            REGION_BOX, (0.06, 0.06, 0.03), Sand(), position=(0.0, 0.0, 0.5)
        ),
    )
    start = pool.positions(floating)
    for _ in range(3):
        pool.open(STEP)
        pool.step(STEP)
    np.testing.assert_allclose(pool.positions(floating), start, atol=1e-12)
    np.testing.assert_allclose(
        pool.velocities(falling)[:, 2], -3 * GRAVITY * STEP, rtol=1e-9
    )


def _rigid(pool: ContinuumPool, z: float, mass: float, link) -> None:
    inertia = np.zeros((1, 10))
    inertia[0, 0] = mass
    inertia[0, 4:7] = mass * (2 * BOX) ** 2 / 6.0
    geometry = np.zeros((1, 10))
    geometry[0, 0:3] = BOX
    geometry[0, 6] = 1.0
    link_poses = np.zeros((1, 1, 7))
    link_poses[0, 0] = (0.0, 0.0, z, 1.0, 0.0, 0.0, 0.0)
    pool.rigid = RigidRows(
        q=vd.storage.from_numpy(np.array([[1.0, 0.0, 0.0, 0.0, 0.0, 0.0, z]])),
        v=vd.storage.from_numpy(np.zeros((1, 6))),
        rest=vd.storage.from_numpy(np.zeros(1)),
        asleep=vd.storage.from_numpy(np.zeros(1, np.int32)),
        inertia=vd.storage.from_numpy(inertia),
        link=vd.storage.from_numpy(np.array([link], np.int32)),
        link_poses=vd.storage.from_numpy(link_poses),
        shape_body=vd.storage.from_numpy(np.array([0], np.int32)),
        shape_kind=vd.storage.from_numpy(
            np.array([int(ShapeKind.BOX)], np.int32)
        ),
        geometry=vd.storage.from_numpy(geometry),
        shape_material=vd.storage.from_numpy(np.zeros(1, np.int32)),
        materials=vd.storage.from_numpy(np.full((1, MAT_FIELDS), 0.5)),
    )
    pool.set_library([], [[], [LibraryShape(0, box_collider((BOX,) * 3))]])


def _fall(pool: ContinuumPool, mass: float, steps: int) -> list[float]:
    """The box's body falls under gravity between the intervals, as the rigid step moves it; its speeds after each
    response."""
    speeds = []
    for _ in range(steps):
        pool.open(STEP)
        q = pool.rigid.q.to_numpy()
        v = pool.rigid.v.to_numpy()
        v[0, 5] -= G * STEP
        q[0, 6] += v[0, 5] * STEP
        pool.rigid.q[0:1] = q
        pool.rigid.v[0:1] = v
        poses = pool.rigid.link_poses.to_numpy()
        poses[0, 0, 2] = q[0, 6]
        pool.rigid.link_poses[0:1] = poses
        pool.step(STEP)
        speeds.append(float(pool.rigid.v.to_numpy()[0, 5]))
    return speeds


def test_a_free_box_falling_on_sand_is_pushed_by_it():
    pool = _pool(iterations=20)
    for w in range(2):
        pool.spawn(w, _bed())
    mass = 1500.0 * (2 * BOX) ** 3
    _rigid(pool, DEPTH + BOX + 0.002, mass, (-1, -1))
    speeds = _fall(pool, mass, 6)
    np.testing.assert_array_equal(
        pool.coupling.slot_shapes.to_numpy(), [-1, -1, 0, -1]
    )
    np.testing.assert_array_equal(pool.coupling.body_rows.to_numpy(), [-1, 0])
    assert pool.pool_systems.free.to_numpy()[1] == 1
    assert pool.collider_reactions(1)[0, 5] > 0.0
    assert speeds[-1] > -0.5 * 6 * G * STEP, "the sand slows the box"
    np.testing.assert_array_equal(pool.collider_reactions(0), 0.0)


def test_an_articulated_link_responds_through_its_system():
    """A box link on one vertical prismatic dof pressed into the bed over the interval: its system's tables come
    from the tree rows, it takes the sand's push within the step as its change of velocity, which its articulation
    takes, and its link's row is left to its articulation."""
    pool = _pool(iterations=20)
    for w in range(2):
        pool.spawn(w, _bed())
    mass = 1500.0 * (2 * BOX) ** 3
    z = DEPTH + BOX - 0.004
    _rigid(pool, z, mass, (0, 0))
    poses = np.zeros((1, 1, 12))
    poses[0, 0, 9:12] = (0.0, 0.0, z)
    columns = np.zeros((1, 1, 6))
    columns[0, 0, 5] = 1.0
    frames = np.zeros((1, 1, 10))
    frames[0, 0, 0:7] = (0.0, 0.0, 1.0, 0.0, 0.0, z, 1.0)
    sizes = np.zeros((1, SIZE_FIELDS), np.int32)
    sizes[0, [SIZE_LINKS, SIZE_DOFS, SIZE_CONFIGS]] = 1
    pool.trees = TreeRows(
        sizes=vd.storage.from_numpy(sizes),
        joints=vd.storage.from_numpy(
            np.array([[[-1, PRISMATIC, 0, 0, 0]]], np.int32)
        ),
        frames=vd.storage.from_numpy(frames),
        spans=vd.storage.from_numpy(np.array([[1]], np.int32)),
        dof_links=vd.storage.from_numpy(np.array([[0]], np.int32)),
        mass=vd.storage.from_numpy(np.array([[mass]])),
        inverse=vd.storage.from_numpy(np.array([[1.0 / np.sqrt(mass)]])),
        poses=vd.storage.from_numpy(poses),
        columns=vd.storage.from_numpy(columns),
        q=vd.storage.from_numpy(np.zeros((1, 1))),
        v=vd.storage.from_numpy(np.zeros((1, 1))),
    )
    pool.open(STEP)
    poses = pool.rigid.link_poses.to_numpy()
    poses[0, 0, 2] -= 0.5 * STEP
    pool.rigid.link_poses[0:1] = poses
    pool.step(STEP)
    system = pool.system
    np.testing.assert_array_equal(system.dofs.to_numpy(), [0, 1])
    np.testing.assert_array_equal(pool.pool_systems.tree.to_numpy(), [-1, 0])
    np.testing.assert_array_equal(system.offsets.to_numpy(), [0, 1, 2])
    jacobian = system.jacobian.to_numpy()[1]
    np.testing.assert_allclose(jacobian[:, 0], [0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
    taken = system.taken.to_numpy()[1, 0]
    assert taken > 0.0, "the sand pushed the sunken link up"
    np.testing.assert_array_equal(pool.rigid.v.to_numpy(), 0.0)
    np.testing.assert_allclose(pool.trees.v.to_numpy(), [[taken]], rtol=1e-12)
    np.testing.assert_allclose(
        pool.trees.q.to_numpy(), system.moved.to_numpy()[1:2, 0:1], rtol=1e-12
    )
    np.testing.assert_allclose(
        pool.rigid.link_poses.to_numpy()[0, 0],
        (0.0, 0.0, z + pool.trees.q.to_numpy()[0, 0], 1.0, 0.0, 0.0, 0.0),
        atol=1e-12,
        err_msg="the response senses the link where the configuration it took places it",
    )
