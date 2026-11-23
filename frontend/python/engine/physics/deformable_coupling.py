"""The deformables' coupling with the rigid world, on the device (world.md 6, design.md "In the engine").

When a coupling interval opens, `OpenColliders` bounds each world's deformables (`bound_worlds`), picks their ground
and their colliders from the world's collider library (`select_colliders`), records where each collider's body starts
(`capture_starts`) and sets the colliders at rest there (`rest_colliders`), so a spawn's holds read their frames. When
it closes, after the rigid steps, `CloseColliders` moves each collider from its start to where its body ends
(`shape_motion`), loads the responding bodies' rows (`load_bodies`) and builds each world's systems, the unknowns of
the sweeps' blocks (`world_systems`): per articulation its links' frames, its tables (`TreeRows`) as the rigid step
left them, and per free body its own. After the deformables' substeps `RespondColliders` gives a free body the pose
and the change of velocity it ended with (`respond_bodies`); the host adds what each articulation's system took to
its state.

The rigid rows (`RigidRows`) are the rigid step's storages under its names; the host copies them in and out only when
the rigid step runs on another device. The collider library holds every coupled shape's collider mesh in the collider
tables (`deformable_contact.collider_tables`), cooked when the shapes change rather than when the selection does:
entry `e` is shape row `library.shapes[e]` with tree `library.roots[e]`, world `w`'s entries are
`[offsets[w + 1], offsets[w + 2])` and those every world shares `[offsets[0], offsets[1])`. A slot takes an entry's
tree, so a selection writes no mesh. A plane's entry has an empty tree: the plane nearest a world's deformables is
their ground, and a world whose library holds no plane keeps the ground its host set.
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd

from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BODY_PUSHED,
    BODY_TURNED,
    ColliderRows,
    free_system,
)
from .particles import (
    SET_CONTACT_QUERY,
    WORLD_CONTACT,
    WORLD_FIELDS,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
    ParticleModel,
    ParticleState,
)
from .spatial import (
    REAL,
    congruent,
    matrix_quaternion,
    quaternion_matrix,
    quaternion_product,
    symmetric_inverse,
)
from .template import PARTICLE, ShapeKind
from .vbd import SystemRows

COUPLING_LANES = 64
# A collider's body pose where the interval starts: rotation (w, x, y, z), then origin.
START_FIELDS = 7
# A world's deformables' extent: their box's low and high corners, then their fastest speed, below zero for a world
# without particles.
EXTENT_LOW = 0
EXTENT_HIGH = 3
EXTENT_SPEED = 6
EXTENT_FIELDS = 7
# The coupling's settings: the length of the interval that opens, over which a moving shape sweeps toward the
# deformables, and of the one that closes, over which its colliders move.
CPL_INTERVAL = 0
CPL_ELAPSED = 1
COUPLING_SETTINGS = 2
# Beyond any box, finite in f32.
FAR = 1.0e30
PLANE = int(ShapeKind.PLANE)

# A world's collider slots, its responding bodies and its deformable blocks (`DeformableTier`).
SLOTS = vd.specialization("SLOTS", vd.i32)
BODIES = vd.specialization("BODIES", vd.i32)
BLOCKS = vd.specialization("BLOCKS", vd.i32)


@vd.params
class RigidRows:
    """The rigid step's rows the coupling reads and writes (world_step.py): per body its pose `q` (w, x, y, z,
    origin), its velocity `v` (spin, then the origin's), its rest time and sleep flag, its inertia row (mass, center,
    packed inertia) and its link (articulation row and link, -1 for a free body, `PARTICLE` for a particle); per
    articulation row its links' poses as the step sensed them at its end (`kernels.sense`); per shape its body (-1
    for a static shape), its kind, its geometry (size, offset, rotation in its body) and its Coulomb friction."""

    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    rest: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    inertia: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read]
    shape_body: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    shape_kind: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    shape_friction: vd.TensorView[REAL, (vd.dyn,), vd.read]


@vd.params
class LibraryRows:
    """The collider library (module docstring)."""

    shapes: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    roots: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read]


@vd.params
class CouplingRows:
    """The coupling's own rows. Per slot (world-major): the library entry a hold pins to it (-1 for none), its shape
    row (-1 for an empty slot) and its body's pose where the interval started. Per block (world-major) the body rows
    it is held to, a slot's count of them padded with -1, whose colliders it does not meet. Per world its
    deformables' extent. Per responding body (world-major) its body row (-1 for a spare one) and its colliders'
    count (one more entry, 0, closes the scan into `body_offsets`), and per world a slab of `SLOTS` entries holding
    its bodies' colliders in order."""

    settings: vd.TensorView[REAL, (COUPLING_SETTINGS,), vd.read]
    pins: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    holders: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    extents: vd.TensorView[REAL, (vd.dyn, EXTENT_FIELDS), vd.read_write]
    slot_shapes: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.read_write]
    body_rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class TreeRows:
    """The articulations' tables as the rigid step's last substep left them, per tree row (`RigidRows.link`'s first
    column): its dofs, its inertia `A` and `L^-1` for `A = L L^T` (packed lower triangles), per dof its motion column
    (spin, then the push of the tree root's origin) and the links it moves (first, end), and per link its tree
    root's origin."""

    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    columns: vd.TensorView[REAL, (vd.dyn, vd.dyn, 6), vd.read]
    dof_links: vd.TensorView[vd.i32, (vd.dyn, vd.dyn, 2), vd.read]
    roots: vd.TensorView[REAL, (vd.dyn, vd.dyn, 3), vd.read]


@vd.params
class SystemOwners:
    """Per system of the deformables the tree row it moves (-1 for none) and the body row of its first frame where
    the systems were last built (-1 for none): a system whose first frame's body changed starts cold."""

    tree: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    body: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.func
def link_pose(pose):
    """A sensed link pose (origin, w, x, y, z) as a body pose (w, x, y, z, origin)."""
    return vd.Vector(
        [pose[3], pose[4], pose[5], pose[6], pose[0], pose[1], pose[2]]
    )


@vd.func
def body_pose(rigid, b):
    """Body `b`'s pose: a link proxy's its link's as sensed, since a proxy holds its link's pose where the last
    substep started."""
    pose = rigid.q[b]
    tree = rigid.link[b, 0]
    if tree >= 0:
        pose = link_pose(rigid.link_poses[tree, rigid.link[b, 1]])
    return pose


@vd.func
def identity_pose():
    return vd.Vector(
        [
            REAL(1.0),
            REAL(0.0),
            REAL(0.0),
            REAL(0.0),
            REAL(0.0),
            REAL(0.0),
            REAL(0.0),
        ]
    )


@vd.func
def shape_body_pose(rigid, row):
    """The pose of shape row `row`'s body, the identity for a static shape or none."""
    pose = identity_pose()
    if row >= 0:
        b = rigid.shape_body[row]
        if b >= 0:
            pose = body_pose(rigid, b)
    return pose


@vd.func
def shape_pose(body, geometry):
    """A shape's rotation (w, x, y, z) and origin in the world from its body's pose."""
    local = vd.Vector([geometry[6], geometry[7], geometry[8], geometry[9]])
    rotation = quaternion_product(body[0:4], local)
    origin = body[4:7] + quaternion_matrix(body[0:4]) @ geometry[3:6]
    return rotation, origin


@vd.func
def motion_between(start, end, geometry, dt):
    """A shape's motion over an interval from its body's poses (w, x, y, z, origin) at its start and end: its
    rotation and origin at the start and the constant velocities that take it to the end, the angular one from the
    logarithm of the rotation between them."""
    first, origin = shape_pose(start, geometry)
    last, finish = shape_pose(end, geometry)
    conjugate = vd.Vector([first[0], -first[1], -first[2], -first[3]])
    turn = quaternion_product(last, conjugate)
    if turn[0] < 0.0:
        turn = -turn
    axis = turn[1:4]
    sine = vd.sqrt(vd.dot(axis, axis))
    angular = axis * 0.0
    if sine > 0.0:
        angular = axis * (2.0 * vd.atan2(sine, turn[0]) / (sine * dt))
    return quaternion_matrix(first), origin, (finish - origin) / dt, angular


@vd.func
def write_motion(motion, c, rotation, origin, linear, angular):
    for row in vd.static(range(3)):
        for col in vd.static(range(3)):
            motion[c, 3 * row + col] = rotation[row, col]
    for k in vd.static(range(3)):
        motion[c, 9 + k] = origin[k]
        motion[c, 12 + k] = linear[k]
        motion[c, 15 + k] = angular[k]


@vd.func
def write_responding_row(bodies, g, start, end, props, tree, dt, held):
    """Responding body `g`'s row (`deformable_contact.BODY_*`) over an interval from its pose (w, x, y, z, origin)
    `start` to `end`: its inverse mass and world inverse inertia from its inertia row `props` (mass, center, packed
    inertia), no inverse inertia for a particle's (`tree` `PARTICLE`) and neither when `held` to its motion, its
    center of mass at the start and the center's constant velocity."""
    rotation = quaternion_matrix(start[0:4])
    center = start[4:7] + rotation @ props[1:4]
    finish = end[4:7] + quaternion_matrix(end[0:4]) @ props[1:4]
    linear = (finish - center) / dt
    for k in vd.static(range(BODY_FIELDS)):
        bodies[g, k] = REAL(0.0)
    for k in vd.static(range(3)):
        bodies[g, BODY_CENTER + k] = center[k]
        bodies[g, BODY_LINEAR + k] = linear[k]
    if held == 0:
        bodies[g, BODY_INVERSE_MASS] = 1.0 / props[0]
        if tree != PARTICLE:
            local = vd.Matrix(
                [
                    [props[4], props[7], props[8]],
                    [props[7], props[5], props[9]],
                    [props[8], props[9], props[6]],
                ]
            )
            world = congruent(rotation, local)
            inverse = symmetric_inverse(
                world[0, 0],
                world[1, 1],
                world[2, 2],
                world[0, 1],
                world[0, 2],
                world[1, 2],
            )
            for k in vd.static(range(6)):
                bodies[g, BODY_INVERSE_INERTIA + k] = inverse[k]


@vd.func
def absolute_product(m, h):
    """`|m| h`: the half extents of a box of half extents `h` turned by `m`."""
    return vd.Vector(
        [
            vd.abs(m[0, 0]) * h[0]
            + vd.abs(m[0, 1]) * h[1]
            + vd.abs(m[0, 2]) * h[2],
            vd.abs(m[1, 0]) * h[0]
            + vd.abs(m[1, 1]) * h[1]
            + vd.abs(m[1, 2]) * h[2],
            vd.abs(m[2, 0]) * h[0]
            + vd.abs(m[2, 1]) * h[1]
            + vd.abs(m[2, 2]) * h[2],
        ]
    )


@vd.func
def library_entry(library, w, t):
    """World `w`'s `t`-th library entry: the shared ones, then its own."""
    shared = library.offsets[1] - library.offsets[0]
    e = library.offsets[w + 1] + t - shared
    if t < shared:
        e = library.offsets[0] + t
    return e


@vd.func
def entry_count(library, w):
    return (
        library.offsets[1]
        - library.offsets[0]
        + library.offsets[w + 2]
        - library.offsets[w + 1]
    )


@vd.func
def responding_body(rigid, row, reacting):
    """The body that takes the reactions of shape row `row`'s collider, -1 for a static shape or none."""
    body = -1
    if row >= 0 and reacting != 0:
        body = rigid.shape_body[row]
    return body


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def bound_worlds(
    state: ParticleState,
    model: ParticleModel,
    coupling: CouplingRows,
    particles: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each world's deformables' extent (`EXTENT_*`) over its slab of `particles` particles."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        low = vd.Vector([REAL(FAR), REAL(FAR), REAL(FAR)])
        high = -low
        speed = REAL(-1.0)
        for i in range(w * particles, (w + 1) * particles):
            if model.block[i] >= 0:
                x = state.x[i]
                low = vd.min(low, x)
                high = vd.max(high, x)
                u = state.v[i]
                speed = vd.max(speed, vd.sqrt(vd.dot(u, u)))
        for k in vd.static(range(3)):
            coupling.extents[w, EXTENT_LOW + k] = low[k]
            coupling.extents[w, EXTENT_HIGH + k] = high[k]
        coupling.extents[w, EXTENT_SPEED] = speed


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def select_colliders(
    rigid: RigidRows,
    library: LibraryRows,
    coupling: CouplingRows,
    colliders: ColliderRows,
    worlds: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    reacting: vd.i32,
    slots: vd.i32,
    room: vd.i32,
    query: vd.i32,
    friction_field: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World `w`'s colliders for the interval that opens, of its `slots` slots and `room` responding bodies. A
    pinned entry takes its slot wherever it is. The others are the shapes whose box, grown by its body's sweep over
    the interval, meets the material's box grown by its contact reach (`settings[query]`) and its fastest speed
    times the interval; the nearest by origin take the slots left, the lower row first among equals, while their
    bodies fit, and they follow the pinned slots by row so that a selection that keeps its shapes keeps its slots.
    Shapes on one body form one responding body, in slot order. The plane nearest the box's lowest point along its
    normal is the ground, its friction the world row's `friction_field` unless that is negative. A slot's ignore
    bits are the blocks held to its body."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        speed = coupling.extents[w, EXTENT_SPEED]
        live = speed >= 0.0
        interval = coupling.settings[CPL_INTERVAL]
        reach = settings[query] + vd.max(speed, REAL(0.0)) * interval
        extent = coupling.extents[w]
        low = extent[EXTENT_LOW : EXTENT_LOW + 3] - reach
        high = extent[EXTENT_HIGH : EXTENT_HIGH + 3] + reach
        center = 0.5 * (low + high)
        half = 0.5 * (high - low)
        entries = entry_count(library, w)

        chosen = vd.tensor.zeros(vd.i32, (SLOTS,))
        for s in vd.static(range(SLOTS)):
            chosen = chosen.at[s].set(-1)
        taken = 0
        for s in range(SLOTS):
            e = coupling.pins[w * SLOTS + s]
            if e >= 0:
                chosen = chosen.at[s].set(e)
                taken = s + 1
        pinned = taken
        held = vd.tensor.zeros(vd.i32, (BODIES,))
        joined = 0
        for s in range(SLOTS):
            e = chosen[s]
            if e >= 0:
                body = responding_body(rigid, library.shapes[e], reacting)
                known = body < 0
                for g in range(joined):
                    known = known or held[g] == body
                if not known and joined < room:
                    held = held.at[joined].set(body)
                    joined += 1

        ground = -1
        nearest_gap = REAL(FAR)
        normal = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
        offset = REAL(0.0)
        for t in range(entries):
            e = library_entry(library, w, t)
            row = library.shapes[e]
            if rigid.shape_kind[row] == PLANE and live:
                rotation, origin = shape_pose(
                    shape_body_pose(rigid, row), rigid.geometry[row]
                )
                up = quaternion_matrix(rotation) @ vd.Vector(
                    [REAL(0.0), REAL(0.0), REAL(1.0)]
                )
                level = vd.dot(up, origin)
                spread = (
                    vd.abs(up[0]) * half[0]
                    + vd.abs(up[1]) * half[1]
                    + vd.abs(up[2]) * half[2]
                )
                gap = vd.abs(vd.dot(up, center) - spread - level)
                if gap < nearest_gap:
                    nearest_gap = gap
                    ground = row
                    normal = up
                    offset = level

        for j in range(SLOTS):
            if live and taken < slots:
                best = -1
                best_distance = REAL(FAR)
                best_row = 0
                best_body = -1
                for t in range(entries):
                    e = library_entry(library, w, t)
                    row = library.shapes[e]
                    root = library.roots[e]
                    fresh = rigid.shape_kind[row] != PLANE and root[1] > root[0]
                    for s in range(taken):
                        fresh = fresh and chosen[s] != e
                    if fresh:
                        b = rigid.shape_body[row]
                        pose = shape_body_pose(rigid, row)
                        rotation, origin = shape_pose(pose, rigid.geometry[row])
                        turn = quaternion_matrix(rotation)
                        box = colliders.bounds[root[0]]
                        local_center = 0.5 * (box[0:3] + box[3:6])
                        local_half = 0.5 * (box[3:6] - box[0:3])
                        box_center = origin + turn @ local_center
                        box_half = absolute_product(turn, local_half)
                        margin = REAL(0.0)
                        if b >= 0:
                            velocity = rigid.v[b]
                            spin = velocity[0:3]
                            linear = velocity[3:6]
                            arm = vd.sqrt(
                                vd.dot(origin - pose[4:7], origin - pose[4:7])
                            ) + 2.0 * vd.sqrt(vd.dot(box_half, box_half))
                            margin = (
                                vd.sqrt(vd.dot(linear, linear))
                                + vd.sqrt(vd.dot(spin, spin)) * arm
                            ) * interval
                        apart = False
                        for k in vd.static(range(3)):
                            apart = (
                                apart
                                or box_center[k] - box_half[k] - margin
                                > high[k]
                                or box_center[k] + box_half[k] + margin < low[k]
                            )
                        body = responding_body(rigid, row, reacting)
                        joins = body >= 0
                        for g in range(joined):
                            joins = joins and held[g] != body
                        fits = not joins or joined < room
                        distance = vd.dot(origin - center, origin - center)
                        if (
                            not apart
                            and fits
                            and (
                                distance < best_distance
                                or (
                                    distance == best_distance and row < best_row
                                )
                            )
                        ):
                            best = e
                            best_distance = distance
                            best_row = row
                            best_body = -1
                            if joins:
                                best_body = body
                if best >= 0:
                    chosen = chosen.at[taken].set(best)
                    taken += 1
                    if best_body >= 0:
                        held = held.at[joined].set(best_body)
                        joined += 1

        for a in range(SLOTS):
            for s in range(pinned, taken - 1):
                if library.shapes[chosen[s + 1]] < library.shapes[chosen[s]]:
                    swap = chosen[s]
                    chosen = chosen.at[s].set(chosen[s + 1])
                    chosen = chosen.at[s + 1].set(swap)

        bodies = vd.tensor.zeros(vd.i32, (SLOTS,))
        joined = 0
        for s in range(SLOTS):
            c = w * SLOTS + s
            e = chosen[s]
            row = -1
            first = 0
            last = 0
            if e >= 0:
                row = library.shapes[e]
                first = library.roots[e, 0]
                last = library.roots[e, 1]
            vd.scatter(coupling.slot_shapes, c, row)
            vd.scatter(colliders.roots, (c, 0), first)
            vd.scatter(colliders.roots, (c, 1), last)
            body = responding_body(rigid, row, reacting)
            bodies = bodies.at[s].set(body)
            known = body < 0
            for g in range(joined):
                known = known or held[g] == body
            if not known and joined < room:
                held = held.at[joined].set(body)
                joined += 1
        placed = 0
        for g in range(BODIES):
            y = w * BODIES + g
            body = -1
            if g < joined:
                body = held[g]
            members = 0
            for s in range(SLOTS):
                if body >= 0 and bodies[s] == body:
                    vd.scatter(
                        coupling.members, w * SLOTS + placed, w * SLOTS + s
                    )
                    placed += 1
                    members += 1
            vd.scatter(coupling.body_rows, y, body)
            vd.scatter(coupling.counts, y, members)
        if w == 0:
            vd.scatter(coupling.counts, vd.i32(count) * BODIES, 0)

        for s in range(SLOTS):
            bits = 0
            body = bodies[s]
            if body >= 0:
                for block in range(BLOCKS):
                    for h in range(SLOTS):
                        holder = coupling.holders[
                            (w * BLOCKS + block) * SLOTS + h
                        ]
                        if holder == body:
                            bits = bits | (1 << block)
            vd.scatter(ignores, w * SLOTS + s, bits)

        if ground >= 0:
            for k in vd.static(range(3)):
                worlds[w, WORLD_PLANE_NORMAL + k] = normal[k]
            worlds[w, WORLD_PLANE_OFFSET] = offset
            worlds[w, WORLD_CONTACT] = REAL(1.0)
            if friction_field >= 0:
                worlds[w, friction_field] = rigid.shape_friction[ground]


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def place_members(
    coupling: CouplingRows,
    body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World `w`'s bodies' colliders from its slab into `body_members` at the scanned offsets."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        first = body_offsets[w * BODIES]
        for at in range(first, body_offsets[(w + 1) * BODIES]):
            vd.scatter(
                body_members, at, coupling.members[w * SLOTS + at - first]
            )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def capture_starts(
    rigid: RigidRows,
    coupling: CouplingRows,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each slot's body pose where the interval starts (`body_pose`), the identity for a static shape or none."""
    c = gid[0]
    if c < count:
        coupling.starts[c] = shape_body_pose(rigid, coupling.slot_shapes[c])


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def rest_colliders(
    rigid: RigidRows,
    coupling: CouplingRows,
    colliders: ColliderRows,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each slot's collider at rest where its shape is at its body's start, the identity for an empty slot."""
    c = gid[0]
    if c < count:
        row = coupling.slot_shapes[c]
        rotation = quaternion_matrix(identity_pose()[0:4])
        origin = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
        if row >= 0:
            first, origin = shape_pose(coupling.starts[c], rigid.geometry[row])
            rotation = quaternion_matrix(first)
        write_motion(
            colliders.motion, c, rotation, origin, origin * 0.0, origin * 0.0
        )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def shape_motion(
    rigid: RigidRows,
    coupling: CouplingRows,
    colliders: ColliderRows,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each slot's collider's motion over the interval that closes (`motion_between`), from where its body started
    to where it is; an empty slot rests at the identity."""
    c = gid[0]
    if c < count:
        row = coupling.slot_shapes[c]
        rotation = quaternion_matrix(identity_pose()[0:4])
        origin = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
        linear = origin * 0.0
        angular = origin * 0.0
        if row >= 0:
            rotation, origin, linear, angular = motion_between(
                coupling.starts[c],
                shape_body_pose(rigid, row),
                rigid.geometry[row],
                coupling.settings[CPL_ELAPSED],
            )
        write_motion(colliders.motion, c, rotation, origin, linear, angular)


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def load_bodies(
    rigid: RigidRows,
    coupling: CouplingRows,
    body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
    links_respond: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each responding body's row (`write_responding_row`) over the interval that closes, from where its first
    collider's body started. A link's row holds it to its motion unless `links_respond`, when its articulation's
    system (`assemble_systems`) moves it; a spare body's row is empty."""
    g = gid[0]
    if g < count:
        b = coupling.body_rows[g]
        if b >= 0:
            tree = rigid.link[b, 0]
            held = 0
            if tree >= 0 and links_respond == 0:
                held = 1
            write_responding_row(
                bodies,
                g,
                coupling.starts[body_members[body_offsets[g]]],
                body_pose(rigid, b),
                rigid.inertia[b],
                tree,
                coupling.settings[CPL_ELAPSED],
                held,
            )
        else:
            for k in vd.static(range(BODY_FIELDS)):
                bodies[g, k] = REAL(0.0)


@vd.func
def clear_system(system, free, owners, y, width):
    vd.scatter(system.dofs, y, 0)
    vd.scatter(free, y, -1)
    vd.scatter(owners, y, -1)
    for e in range(width):
        vd.scatter(system.taken, (y, e), REAL(0.0))
        vd.scatter(system.moved, (y, e), REAL(0.0))


@vd.func
def assemble_systems(
    rigid, coupling, trees, bodies, system, free, owners, width, w
):
    """World `w`'s systems over its rows `[w BODIES, (w + 1) BODIES)` and its frames' slab of members: per tree among
    its responding bodies one system of its links' frames, its tables from `trees` and each frame's Jacobian from
    the dofs' columns about its center; then per free body with mass one (`free_system`); then one without dofs
    holding the frames left, held to their motion, and empty ones to the slab's end. A tree of no dofs or more
    than `width` holds its frames. Per system `free` marks a free body's (1, else -1) and `owners` the tree row it
    moves (-1 for none); every system's `taken` and `moved` clear."""
    first = w * BODIES
    end = first + BODIES
    y = first
    m = first
    vd.scatter(system.offsets, first, first)
    assigned = vd.tensor.zeros(vd.i32, (BODIES,))
    for g in range(BODIES):
        b = coupling.body_rows[first + g]
        tree = -1
        if b >= 0:
            tree = rigid.link[b, 0]
        n = 0
        if tree >= 0 and assigned[g] == 0:
            n = trees.dofs[tree]
        if n > 0 and n <= width:
            clear_system(system, free, owners, y, width)
            vd.scatter(system.dofs, y, n)
            vd.scatter(owners, y, tree)
            for e in range(n * (n + 1) // 2):
                vd.scatter(system.mass, (y, e), trees.mass[tree, e])
                vd.scatter(system.inverse, (y, e), trees.inverse[tree, e])
            for h in range(g, BODIES):
                f = first + h
                other = coupling.body_rows[f]
                joined = False
                if other >= 0:
                    joined = rigid.link[other, 0] == tree
                if joined:
                    assigned = assigned.at[h].set(1)
                    vd.scatter(system.members, m, f)
                    m += 1
                    link = rigid.link[other, 1]
                    root = trees.roots[tree, link]
                    arm = vd.Vector(
                        [
                            bodies[f, BODY_CENTER],
                            bodies[f, BODY_CENTER + 1],
                            bodies[f, BODY_CENTER + 2],
                        ]
                    ) - vd.Vector([root[0], root[1], root[2]])
                    for e in range(width):
                        column = trees.columns[tree, 0] * 0.0
                        if e < n:
                            if (
                                link >= trees.dof_links[tree, e, 0]
                                and link < trees.dof_links[tree, e, 1]
                            ):
                                column = trees.columns[tree, e]
                        spin = vd.Vector([column[0], column[1], column[2]])
                        push = vd.Vector(
                            [column[3], column[4], column[5]]
                        ) + vd.cross(spin, arm)
                        for k in vd.static(range(3)):
                            vd.scatter(system.jacobian, (f, k, e), spin[k])
                            vd.scatter(system.jacobian, (f, 3 + k, e), push[k])
            y += 1
            vd.scatter(system.offsets, y, m)
        elif tree >= 0 and assigned[g] == 0:
            for h in range(g, BODIES):
                other = coupling.body_rows[first + h]
                if other >= 0:
                    if rigid.link[other, 0] == tree:
                        assigned = assigned.at[h].set(2)
    for g in range(BODIES):
        f = first + g
        b = coupling.body_rows[f]
        loose = False
        if b >= 0 and assigned[g] == 0:
            loose = rigid.link[b, 0] < 0 and bodies[f, BODY_INVERSE_MASS] > 0.0
        if loose:
            assigned = assigned.at[g].set(1)
            vd.scatter(system.members, m, f)
            m += 1
            vd.scatter(system.offsets, y + 1, m)
            vd.scatter(owners, y, -1)
            vd.scatter(free, y, 1)
            free_system(
                bodies,
                free,
                system.offsets,
                system.members,
                system.dofs,
                system.mass,
                system.inverse,
                system.jacobian,
                system.taken,
                system.moved,
                width,
                y,
            )
            y += 1
    for g in range(BODIES):
        if assigned[g] != 1:
            vd.scatter(system.members, m, first + g)
            m += 1
    for r in range(BODIES):
        row = first + r
        if row >= y:
            clear_system(system, free, owners, row, width)
            vd.scatter(system.offsets, row + 1, end)


@vd.func
def first_body(coupling, system, y):
    """The body row of system `y`'s first frame, -1 for none."""
    body = vd.i32(-1)
    if system.offsets[y] < system.offsets[y + 1]:
        body = coupling.body_rows[system.members[system.offsets[y]]]
    return body


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def world_systems(
    rigid: RigidRows,
    coupling: CouplingRows,
    trees: TreeRows,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    system: SystemRows,
    owners: SystemOwners,
    width: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World `w`'s deformables' systems (`assemble_systems`). A system whose first frame's body is another than
    where they were last built drops the displacement it would start its first substep from (`warm_systems`)."""
    w = vd.i32(gid[0])
    if w < vd.i32(count):
        assemble_systems(
            rigid,
            coupling,
            trees,
            bodies,
            system,
            system.free,
            owners.tree,
            width,
            w,
        )
        for g in range(BODIES):
            y = w * BODIES + g
            body = first_body(coupling, system, y)
            if body != owners.body[y]:
                vd.scatter(owners.body, y, body)
                for e in range(width):
                    vd.scatter(system.change, (y, e), REAL(0.0))
                    vd.scatter(system.warm, (y, e), REAL(0.0))


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def respond_bodies(
    rigid: RigidRows,
    coupling: CouplingRows,
    colliders: ColliderRows,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A free body takes the pose its first collider ends the material's step at and the change of velocity its
    responding row took up, and wakes while pushed. A link's articulation took its colliders' impulses within the
    step through its system, which the host adds to its state."""
    g = gid[0]
    if g < count:
        b = coupling.body_rows[g]
        if b >= 0:
            pose = rigid.q[b]
            props = rigid.inertia[b]
            tree = rigid.link[b, 0]
            first = body_offsets[g]
            if tree < 0:
                row = bodies[g]
                c = body_members[first]
                shape = rigid.geometry[coupling.slot_shapes[c]]
                m = colliders.motion[c]
                frame = vd.Matrix(
                    [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]]
                )
                turned = pose[0:4]
                if tree != PARTICLE:
                    local = vd.Vector(
                        [shape[6], -shape[7], -shape[8], -shape[9]]
                    )
                    turned = quaternion_product(matrix_quaternion(frame), local)
                    turned = turned / vd.sqrt(vd.dot(turned, turned))
                    if vd.dot(turned, pose[0:4]) < 0.0:
                        turned = -turned
                rotation = quaternion_matrix(turned)
                origin = m[9:12] - rotation @ shape[3:6]
                arm = quaternion_matrix(pose[0:4]) @ props[1:4]
                velocity = rigid.v[b]
                spin = velocity[0:3] + row[BODY_TURNED : BODY_TURNED + 3]
                linear = (
                    velocity[3:6]
                    + vd.cross(velocity[0:3], arm)
                    + row[BODY_PUSHED : BODY_PUSHED + 3]
                )
                linear = linear - vd.cross(spin, rotation @ props[1:4])
                new_pose = vd.Vector([turned, origin])
                change = vd.Vector([spin, linear])
                for k in vd.static(range(7)):
                    vd.scatter(rigid.q, (b, k), new_pose[k])
                for k in vd.static(range(6)):
                    vd.scatter(rigid.v, (b, k), change[k])
                pushed = row[BODY_PUSHED : BODY_PUSHED + 3]
                if vd.dot(pushed, pushed) > 0.0:
                    vd.scatter(rigid.rest, (b,), REAL(0.0))
                    vd.scatter(rigid.asleep, (b,), vd.i32(0))


def _groups(count: int) -> tuple[int, int, int]:
    return (max(-(-count // COUPLING_LANES), 1), 1, 1)


class OpenColliders(vd.Module):
    """A coupling interval opens (module docstring): the extents, the selection and its bodies, the starts, and
    the colliders at rest there."""

    def __init__(self, real, tier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        c = tier.colliders
        self.scan = vd.lib.ExclusiveScan(tier.worlds * c.bodies + 1, vd.i32)
        self.specializations = {
            REAL: real,
            SLOTS: c.colliders,
            BODIES: c.bodies,
            BLOCKS: tier.blocks,
        }

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        rigid: RigidRows,
        library: LibraryRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        worlds: vd.TensorView[REAL, (vd.dyn, WORLD_FIELDS), vd.read_write],
        ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    ) -> None:
        tier = self.tier
        w = tier.worlds
        slots = w * tier.colliders.colliders
        bound_worlds(
            state,
            model,
            coupling,
            np.int32(tier.particles),
            np.uint32(w),
            grid=_groups(w),
            specializations={REAL: self.real},
        )
        select_colliders(
            rigid,
            library,
            coupling,
            colliders,
            worlds,
            ignores,
            settings,
            np.int32(1 if tier.colliders.bodies else 0),
            np.int32(tier.colliders.colliders),
            np.int32(tier.colliders.bodies),
            np.int32(SET_CONTACT_QUERY),
            np.int32(-1),
            np.uint32(w),
            grid=_groups(w),
            specializations=self.specializations,
        )
        self.scan(coupling.counts, body_offsets)
        place_members(
            coupling,
            body_offsets,
            body_members,
            np.uint32(w),
            grid=_groups(w),
            specializations=self.specializations,
        )
        capture_starts(
            rigid,
            coupling,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )
        rest_colliders(
            rigid,
            coupling,
            colliders,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )


class CloseColliders(vd.Module):
    """A coupling interval closes, before the deformables' substeps: each collider's motion over it, each
    responding body's row (a link's too, its articulation's system responding for it) and every world's systems."""

    def __init__(self, real, tier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.specializations = {REAL: real, BODIES: tier.colliders.bodies}

    def forward(
        self,
        rigid: RigidRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        trees: TreeRows,
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        system: SystemRows,
        owners: SystemOwners,
    ) -> None:
        tier = self.tier
        slots = tier.worlds * tier.colliders.colliders
        systems = tier.worlds * tier.colliders.bodies
        shape_motion(
            rigid,
            coupling,
            colliders,
            np.uint32(slots),
            grid=_groups(slots),
            specializations={REAL: self.real},
        )
        if systems:
            load_bodies(
                rigid,
                coupling,
                body_offsets,
                body_members,
                bodies,
                np.int32(1),
                np.uint32(systems),
                grid=_groups(systems),
                specializations={REAL: self.real},
            )
            world_systems(
                rigid,
                coupling,
                trees,
                bodies,
                system,
                owners,
                np.int32(tier.colliders.width),
                np.uint32(tier.worlds),
                grid=_groups(tier.worlds),
                specializations=self.specializations,
            )


class RespondColliders(vd.Module):
    """After the deformables' substeps: the free bodies' poses and velocities (`respond_bodies`); a link's
    articulation takes what its system took on the host."""

    def __init__(self, real, tier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier

    def forward(
        self,
        rigid: RigidRows,
        coupling: CouplingRows,
        colliders: ColliderRows,
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    ) -> None:
        tier = self.tier
        systems = tier.worlds * tier.colliders.bodies
        if systems:
            respond_bodies(
                rigid,
                coupling,
                colliders,
                bodies,
                body_offsets,
                body_members,
                np.uint32(systems),
                grid=_groups(systems),
                specializations={REAL: self.real},
            )
