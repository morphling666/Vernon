"""The deformables' coupling on the device (deformable_coupling.py): selection from a world's collider library,
the colliders' motion over an interval, the responding rows and the systems the sweeps solve."""

from __future__ import annotations

from dataclasses import replace

import numpy as np
import vernon_dsl as vd
from engine.physics.deformable_contact import (
    BODY_INVERSE_MASS,
    POSE_LINEAR,
    POSE_POSITION,
    ColliderCapacity,
    box_collider,
)
from engine.physics.deformable_coupling import (
    EXTENT_SPEED,
    CloseColliders,
    OpenColliders,
    RespondColliders,
    RigidRows,
    TreeRows,
)
from engine.physics.deformable_pool import DeformablePool
from engine.physics.deformable_tiers import TIERS
from engine.physics.kernels import (
    FIXED,
    REVOLUTE,
    SIZE_CONFIGS,
    SIZE_DOFS,
    SIZE_FIELDS,
    SIZE_LINKS,
)
from engine.physics.particles import (
    WORLD_CONTACT,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
)
from engine.physics.template import MAT_FIELDS, ShapeKind

SLOTS = 4
BODIES = 2
# Shape rows: the shared ground plane; on free body 0 a box and a second box beside it; on link body 1 a small
# box; a static box far from everything; world 1's static box.
GROUND, BOX, LINK_BOX, BESIDE, FAR_BOX, OTHER = 0, 1, 2, 3, 4, 5
# The library: the plane shared, world 0's four boxes, world 1's one.
ENTRIES = (GROUND, BOX, LINK_BOX, BESIDE, FAR_BOX, OTHER)
OFFSETS = (0, 1, 5, 6)


def _pool() -> DeformablePool:
    tier = replace(
        TIERS.tiers[0],
        worlds=2,
        colliders=ColliderCapacity(SLOTS, 512, 1024, BODIES, library=8),
    )
    pool = DeformablePool(tier, vd.f64)
    halves = {BOX: 0.1, LINK_BOX: 0.05, BESIDE: 0.1, FAR_BOX: 0.1, OTHER: 0.1}
    pool.set_colliders(
        0,
        [
            box_collider((halves[row],) * 3)
            for row in (BOX, LINK_BOX, BESIDE, FAR_BOX)
        ],
    )
    pool.set_colliders(1, [box_collider((halves[OTHER],) * 3)])
    roots = pool.colliders.roots.to_numpy()
    entry_roots = np.zeros((len(ENTRIES), 2), np.int32)
    entry_roots[1:5] = roots[0:4]
    entry_roots[5] = roots[SLOTS]
    pool.library.shapes[0 : len(ENTRIES)] = np.array(ENTRIES, np.int32)
    pool.library.roots[0 : len(ENTRIES)] = entry_roots
    pool.library.offsets[0 : len(OFFSETS)] = np.array(OFFSETS, np.int32)

    q = np.array([[1.0, 0, 0, 0, 0, 0, 0.3], [1.0, 0, 0, 0, 0, 0, 0]])
    inertia = np.zeros((2, 10))
    inertia[:, 0] = 2.0
    inertia[:, 4:7] = 0.01
    link_poses = np.zeros((1, 2, 7))
    link_poses[0, 1] = (0.28, 0.0, 0.4, 1.0, 0.0, 0.0, 0.0)
    geometry = np.zeros((6, 10))
    geometry[:, 6] = 1.0
    geometry[:, 0:3] = 0.1
    geometry[BESIDE, 3] = 0.15
    geometry[FAR_BOX, 3:6] = (5.0, 0.0, 0.0)
    kinds = np.full(6, int(ShapeKind.BOX), np.int32)
    kinds[GROUND] = int(ShapeKind.PLANE)
    pool.rigid = RigidRows(
        q=vd.storage.from_numpy(q),
        v=vd.storage.from_numpy(np.zeros((2, 6))),
        rest=vd.storage.from_numpy(np.zeros(2)),
        asleep=vd.storage.from_numpy(np.zeros(2, np.int32)),
        inertia=vd.storage.from_numpy(inertia),
        link=vd.storage.from_numpy(np.array([[-1, -1], [0, 1]], np.int32)),
        link_poses=vd.storage.from_numpy(link_poses),
        shape_body=vd.storage.from_numpy(
            np.array([-1, 0, 1, 0, -1, -1], np.int32)
        ),
        shape_kind=vd.storage.from_numpy(kinds),
        geometry=vd.storage.from_numpy(geometry),
        shape_material=vd.storage.from_numpy(np.zeros(6, np.int32)),
        materials=vd.storage.from_numpy(np.full((1, MAT_FIELDS), 0.5)),
    )
    pool.set_world(0, ground=None)
    pool.set_world(1, ground=None)
    # World 0's deformable: four still particles over the boxes; world 1 holds none.
    corners = np.array(
        [
            [-0.2, -0.2, 0.42],
            [0.2, -0.2, 0.42],
            [-0.2, 0.2, 0.42],
            [0.2, 0.2, 0.42],
        ]
    )
    pool.state.x[0:4] = corners
    pool.model.block[0:4] = np.zeros(4, np.int32)
    pool.coupling.settings[0:2] = np.array([0.01, 0.01])
    # The deformables reach their contact query, 0.05 m, beyond their box.
    pool.write_settings(0.001)
    return pool


def _open(pool: DeformablePool) -> None:
    OpenColliders(vd.f64, pool.tier)(*pool.open_arguments())


def test_a_world_selects_the_library_shapes_its_deformables_reach_by_row_with_their_bodies_and_ground():
    pool = _pool()
    # World 1's slot 0 pins world 1's box; deformable 2 of world 0 is held to the link.
    pool.coupling.pins[SLOTS : SLOTS + 1] = np.array([5], np.int32)
    holders = pool.coupling.holders.to_numpy()
    holders[2 * SLOTS] = 1
    pool.coupling.holders[0 : holders.size] = holders
    _open(pool)

    extents = pool.coupling.extents.to_numpy()
    np.testing.assert_allclose(
        extents[0], [-0.2, -0.2, 0.42, 0.2, 0.2, 0.42, 0.0]
    )
    assert extents[1, EXTENT_SPEED] < 0.0
    slots = pool.coupling.slot_shapes.to_numpy()
    np.testing.assert_array_equal(slots[0:SLOTS], [BOX, LINK_BOX, BESIDE, -1])
    np.testing.assert_array_equal(slots[SLOTS:], [OTHER, -1, -1, -1])
    roots = pool.colliders.roots.to_numpy()
    library_roots = pool.library.roots.to_numpy()
    np.testing.assert_array_equal(roots[0:3], library_roots[[1, 2, 3]])
    assert roots[3, 0] == roots[3, 1], "an empty slot holds an empty tree"
    np.testing.assert_array_equal(roots[SLOTS], library_roots[5])

    np.testing.assert_array_equal(
        pool.coupling.body_rows.to_numpy(), [0, 1, -1, -1]
    )
    np.testing.assert_array_equal(pool.body_offsets.to_numpy(), [0, 2, 3, 3, 3])
    np.testing.assert_array_equal(pool.body_members.to_numpy()[0:3], [0, 2, 1])
    np.testing.assert_array_equal(
        pool.ignores.to_numpy()[0:SLOTS], [0, 1 << 2, 0, 0]
    )

    worlds = pool.world_rows.to_numpy()
    np.testing.assert_allclose(
        worlds[0, WORLD_PLANE_NORMAL : WORLD_PLANE_NORMAL + 3], [0.0, 0.0, 1.0]
    )
    assert (
        worlds[0, WORLD_PLANE_OFFSET] == 0.0 and worlds[0, WORLD_CONTACT] == 1.0
    )
    assert worlds[1, WORLD_CONTACT] == 0.0, (
        "a world without deformables keeps its ground"
    )

    motion = pool.colliders.motion.to_numpy()
    np.testing.assert_allclose(
        motion[0, POSE_POSITION : POSE_POSITION + 3], [0.0, 0.0, 0.3]
    )
    np.testing.assert_allclose(
        motion[1, POSE_POSITION : POSE_POSITION + 3], [0.28, 0.0, 0.4]
    )
    np.testing.assert_allclose(
        motion[2, POSE_POSITION : POSE_POSITION + 3], [0.15, 0.0, 0.3]
    )


def test_a_fast_shape_reaches_the_deformables_over_the_interval_it_sweeps():
    pool = _pool()
    q = pool.rigid.q.to_numpy()
    q[0, 4:7] = (0.0, 0.0, 0.1)
    pool.rigid.q[0:2] = q
    _open(pool)
    slots = pool.coupling.slot_shapes.to_numpy()
    assert BOX not in slots[0:SLOTS], (
        "the box's top stops 0.17 m short of the deformables' reach"
    )
    pool.rigid.v[0:1] = np.array([[0.0, 0.0, 0.0, 0.0, 0.0, 10.0]])
    pool.coupling.settings[0:2] = np.array([0.02, 0.01])
    _open(pool)
    slots = pool.coupling.slot_shapes.to_numpy()
    assert BOX in slots[0:SLOTS], (
        "the box sweeps 0.2 m toward the deformables over the interval"
    )


def _hinge(pool: DeformablePool) -> None:
    """Tree row 0 a hinge about z through (0, 0, 0.4) moving both its links (the second fixed to the first), of
    inertia 0.5 about it."""
    sizes = np.zeros((1, SIZE_FIELDS), np.int32)
    sizes[0, [SIZE_LINKS, SIZE_DOFS, SIZE_CONFIGS]] = (2, 1, 1)
    joints = np.array(
        [[[-1, REVOLUTE, 0, 0, 0], [0, FIXED, 0, 0, 0]]], np.int32
    )
    frames = np.zeros((1, 2, 10))
    frames[0, :, 6] = 1.0
    frames[0, 0, 0:6] = (0.0, 0.0, 1.0, 0.0, 0.0, 0.4)
    frames[0, 1, 3] = 0.28
    poses = np.zeros((1, 2, 12))
    poses[0, :, 9:12] = (0.0, 0.0, 0.4)
    columns = np.zeros((1, 1, 6))
    columns[0, 0, 2] = 1.0
    pool.trees = TreeRows(
        sizes=vd.storage.from_numpy(sizes),
        joints=vd.storage.from_numpy(joints),
        frames=vd.storage.from_numpy(frames),
        spans=vd.storage.from_numpy(np.array([[2, 1]], np.int32)),
        dof_links=vd.storage.from_numpy(np.array([[0]], np.int32)),
        mass=vd.storage.from_numpy(np.array([[0.5]])),
        inverse=vd.storage.from_numpy(np.array([[1.0 / np.sqrt(0.5)]])),
        poses=vd.storage.from_numpy(poses),
        columns=vd.storage.from_numpy(columns),
        q=vd.storage.from_numpy(np.array([[0.1]])),
        v=vd.storage.from_numpy(np.array([[0.2]])),
    )


def test_closing_moves_each_collider_to_its_body_and_builds_a_system_per_tree_and_per_free_body():
    pool = _pool()
    _hinge(pool)
    _open(pool)
    q = pool.rigid.q.to_numpy()
    q[0, 4] += 0.01
    pool.rigid.q[0:2] = q
    CloseColliders(vd.f64, pool.tier)(*pool.close_arguments())
    motion = pool.colliders.motion.to_numpy()
    np.testing.assert_allclose(
        motion[0, POSE_LINEAR : POSE_LINEAR + 3], [1.0, 0.0, 0.0], atol=1e-12
    )
    np.testing.assert_allclose(
        motion[0, POSE_POSITION : POSE_POSITION + 3], [0.0, 0.0, 0.3]
    )
    bodies = pool.bodies.to_numpy()
    assert bodies[0, BODY_INVERSE_MASS] == 0.5
    assert bodies[1, BODY_INVERSE_MASS] == 0.5, (
        "a link responds through its tree"
    )

    system = pool.system_solve
    # World 0: the hinge's system of the link's frame, then the free body's; world 1 one holding its spare frames.
    np.testing.assert_array_equal(system.offsets.to_numpy(), [0, 1, 2, 4, 4])
    np.testing.assert_array_equal(system.members.to_numpy(), [1, 0, 2, 3])
    np.testing.assert_array_equal(system.dofs.to_numpy(), [1, 6, 0, 0])
    np.testing.assert_array_equal(system.free.to_numpy(), [-1, 1, -1, -1])
    np.testing.assert_array_equal(pool.owners.tree.to_numpy(), [0, -1, -1, -1])
    np.testing.assert_array_equal(pool.owners.body.to_numpy(), [1, 0, -1, -1])
    assert system.mass.to_numpy()[0, 0] == 0.5
    jacobian = system.jacobian.to_numpy()[1, :, 0]
    np.testing.assert_allclose(
        jacobian, [0.0, 0.0, 1.0, 0.0, 0.28, 0.0], atol=1e-12
    )

    rigid = pool.rigid.q.to_numpy()
    pool.system_solve.taken[0:1, 0:1] = np.array([[0.25]])
    pool.system_solve.moved[0:1, 0:1] = np.array([[0.01]])
    RespondColliders(vd.f64, pool.tier)(*pool.respond_arguments())
    np.testing.assert_array_equal(
        pool.rigid.q.to_numpy()[1],
        rigid[1],
        "a link responds through its articulation, not its proxy's row",
    )
    np.testing.assert_allclose(pool.trees.v.to_numpy(), [[0.45]])
    np.testing.assert_allclose(pool.trees.q.to_numpy(), [[0.11]])
    turn = (np.cos(0.055), 0.0, 0.0, np.sin(0.055))
    np.testing.assert_allclose(
        pool.rigid.link_poses.to_numpy()[0],
        [
            (0.0, 0.0, 0.4, *turn),
            (0.28 * np.cos(0.11), 0.28 * np.sin(0.11), 0.4, *turn),
        ],
        atol=1e-12,
        err_msg="the response senses the links where the configuration it took places them",
    )


def test_a_system_whose_first_frame_changes_body_starts_cold():
    pool = _pool()
    _hinge(pool)
    _open(pool)
    close = CloseColliders(vd.f64, pool.tier)
    close(*pool.close_arguments())
    warm = np.ones((2 * BODIES, pool.tier.colliders.width))
    pool.system_solve.warm[0 : warm.shape[0]] = warm
    pool.system_solve.change[0 : warm.shape[0]] = warm
    close(*pool.close_arguments())
    np.testing.assert_array_equal(
        pool.system_solve.warm.to_numpy()[0:2],
        1.0,
        "the same bodies keep their start",
    )
    # The free body leaves: its system now holds the frames left, the hinge's keeps its link.
    rows = pool.coupling.body_rows.to_numpy()
    rows[0] = -1
    pool.coupling.body_rows[0 : rows.size] = rows
    close(*pool.close_arguments())
    np.testing.assert_array_equal(pool.system_solve.warm.to_numpy()[0], 1.0)
    np.testing.assert_array_equal(pool.system_solve.warm.to_numpy()[1], 0.0)
    np.testing.assert_array_equal(pool.system_solve.change.to_numpy()[1], 0.0)
