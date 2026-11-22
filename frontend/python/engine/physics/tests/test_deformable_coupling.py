"""The deformables' coupling on the device (deformable_coupling.py): selection from a world's collider library,
the colliders' motion over an interval, the responding rows and a link's wrench."""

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
)
from engine.physics.deformable_pool import DeformablePool
from engine.physics.deformable_tiers import TIERS
from engine.physics.particles import (
    WORLD_CONTACT,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
)
from engine.physics.template import ShapeKind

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
        shape_friction=vd.storage.from_numpy(np.full(6, 0.5)),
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


def test_closing_moves_each_collider_to_its_body_and_a_link_takes_its_impulses_as_a_wrench():
    pool = _pool()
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
    assert bodies[1, BODY_INVERSE_MASS] == 0.0, "a link holds to its motion"

    reactions = np.zeros((2 * SLOTS, 6))
    reactions[1] = (0.0, 0.0, 0.0, 0.0, 0.0, 2.0)
    reactions[2] = (0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    pool.reactions[0 : 2 * SLOTS] = reactions
    RespondColliders(vd.f64, pool.tier)(*pool.respond_arguments())
    wrench = pool.coupling.wrench.to_numpy()
    np.testing.assert_allclose(
        wrench[1], [0.0, 0.0, 0.0, 0.0, 0.0, 200.0], atol=1e-9
    )
    np.testing.assert_array_equal(wrench[0], np.zeros(6))
