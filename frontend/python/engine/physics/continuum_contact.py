"""Contact of the continuum's material points with the colliders and the ground, solved on the grid by the convex
formulation of Yu, Du, Zong, Castro, Jiang and Han (IROS 2025) (architecture.md 7.3).

A point within the margin of a surface or inside it is a contact: a SAP friction cone on the point's velocity, which
the grid-to-particle transfer gives from its nodes', relative to the surface's velocity there. The substep's node
velocities minimize `1/2 |v - v*|^2_M + sum l(v_c)` over the free velocities `v*` and the cones' lagged costs `l`,
strictly convex as the lumped mass is diagonal. Each Newton iteration's direction is a few preconditioned conjugate
gradients iterations on the Hessian `M + J^T G J` over the nodes and the responding systems (`system_newton`'s
preconditioner), and an exact line search along it (`kernels.search_advance`) keeps the solve globally convergent;
a device flag ends it at the relative tolerance (design.md, Continuum).

A collider's surface is its triangle mesh; a point's signed distance comes from its nearest feature's pseudonormal
(Baerentzen and Aanaes 2005), so it is exact inside a closed mesh too. Its record keeps the nearest triangle and the
barycentric weights of the nearest point, which a collider moving per vertex blends its vertices' velocities and
splits its impulse by (architecture.md 7.4).
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd
from vernon_dsl import lib

from .continuum import (
    BLOCK_NODES,
    GRID_LANES,
    LIQUID,
    MAT_KIND,
    NODE_SHIFT,
    SET_ABSOLUTE_TOLERANCE,
    SET_GROUND,
    SET_GROUND_FRICTION,
    SET_MARGIN,
    SET_PLANE_NORMAL,
    SET_PLANE_OFFSET,
    SET_RELATIVE_TOLERANCE,
    SET_SEARCH_TOLERANCE,
    SET_STEP,
    STAT_CONTACTS,
    STAT_ITERATIONS,
    STATS,
    ContinuumModel,
    GridBlocks,
    GridNodes,
    base_node,
    grid_frame,
    key_block,
    lane_node,
    node_of,
    spline_weight,
)
from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BODY_PUSHED,
    BODY_TURNED,
    POSE_ANGULAR,
    POSE_LINEAR,
    SPAN_END,
    TRI_CORNERS,
    ColliderRows,
    closest_on_triangle,
    displacement,
    start_frame,
    to_local,
    to_world,
    triangle_weights,
)
from .kernels import (
    CONE,
    CONE_SIZE,
    FRICTION_REGULARIZATION,
    INVERSE_PI,
    NEAR_RIGID_SCALE,
    SEARCH_MAX_STEP,
    project,
    search_advance,
)
from .spatial import REAL, tangent_basis

CONTACT_SLOTS = 2
# A contact slot's record: its collider (-1 the ground), its nearest triangle (-1 the ground), the outward normal and
# the signed distance at the point, the surface's velocity there, the nearest point's barycentric weights in its
# triangle, and the friction coefficient.
SLOT_COLLIDER = 0
SLOT_TRIANGLE = 1
SLOT_NORMAL = 2
SLOT_DEPTH = 5
SLOT_VELOCITY = 6
SLOT_WEIGHTS = 9
SLOT_FRICTION = 12
SLOT_FIELDS = 13
# The solve's state: whether it converged, the line search's trial, step, bracket and progress, the slope along the
# direction, the momentum terms of the cost along it, `sum m (v - v*) . d` and `sum m |d|^2`, the iterations
# taken, and the conjugate gradients' `r . z`, `p . H p` and `beta`.
SOLVE_DONE = 0
SOLVE_TRIAL = 1
SOLVE_STEP = 2
SOLVE_LOW = 3
SOLVE_HIGH = 4
SOLVE_SEARCHING = 5
SOLVE_ATTEMPT = 6
SOLVE_SLOPE = 7
SOLVE_LINEAR = 8
SOLVE_QUADRATIC = 9
SOLVE_ITERATIONS = 10
SOLVE_RHO = 11
SOLVE_CURVE = 12
SOLVE_BETA = 13
SOLVE_FIELDS = 14
# `cg_reduce`'s modes: the first `r . z`, a later one, `p . H p`.
CG_FIRST = 0
CG_NEXT = 1
CG_CURVE = 2
# A node's sums: for the convergence test `|g|^2 / m`, `m |v|^2` and `|J^T gamma|^2 / m`, then `m (v - v*) . d` and
# `m |d|^2`.
NODE_PARTIALS = 5
# A frame's shares: its gradient (torque, then force), its packed Schur Hessian (`islands.factor_block`'s lower
# triangle over spin, then push) and the coupling of its held nodes' preconditioned residual (`frame_coupling`).
SHARE_HESSIAN = 6
PACKED = 21
SHARE_COUPLED = SHARE_HESSIAN + PACKED
SHARE_FIELDS = SHARE_COUPLED + 6
REDUCE_LEVELS = 6
assert 1 << REDUCE_LEVELS == GRID_LANES
# Larger than any distance in a scene; a nearest-feature search starts from it.
FAR = 1.0e30


@vd.params
class ColliderNormals:
    """The colliders' pseudonormals: each triangle edge's, the sum of its triangles' unit normals, and each vertex's,
    its triangles' unit normals weighted by their angles there; in the colliders' frames."""

    edges: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.read]
    corners: vd.TensorView[REAL, (vd.dyn, 3), vd.read]


@vd.params
class PointContacts:
    """Each point's contact slots, how many, and its Delassus `sum w^2 / m` over its nodes."""

    records: vd.TensorView[
        REAL, (vd.dyn, CONTACT_SLOTS, SLOT_FIELDS), vd.read_write
    ]
    counts: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    delassus: vd.TensorView[REAL, (vd.dyn,), vd.read_write]


@vd.params
class ContactSolve:
    """The contact points in sorted order: their sorted positions, their points, their count and each occupied
    block cell's first (as `GridBlocks.cells`); per contact point the sum of its cones' impulses and their Hessians
    in world axes (xx, yy, zz, xy, xz, yz), its frame (-1 none) and its Hessians on that frame alone, and `G u`
    summed of the conjugate direction's relative velocity `u` (`contact_product`), after the solve its share of its
    nodes' residual (`point_balance`); per slot its impulse, velocity and
    change along the direction in the cone's frame, its Hessian in world axes and its `G u`; the workgroups' partial
    sums and the solve's state."""

    slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    points: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    total: vd.TensorView[vd.u32, (1,), vd.read_write]
    cells: vd.TensorView[vd.u32, (vd.dyn, BLOCK_NODES + 1), vd.read_write]
    impulse: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    stiffness: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    frame: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    held: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    product: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    hessians: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 6), vd.read_write]
    slot_product: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read_write]
    cone: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read_write]
    velocity: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read_write]
    change: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read_write]
    partials: vd.TensorView[REAL, (vd.dyn, 2), vd.read_write]
    state: vd.TensorView[REAL, (SOLVE_FIELDS,), vd.read_write]


@vd.params
class NodeSolve:
    """Per node the conjugate gradients' direction (the solution), residual, preconditioned residual, conjugate
    direction and its Hessian product; its Hessian block's inverse, the frame holding it (-1 none), the spring `K`
    tying it to that frame and its Schur block `K - K H^-1 K` (xx, yy, zz, xy, xz, yz), and `K z0` of its
    preconditioned residual on its block alone (`node_newton`, `node_precondition`); per active block its partial
    sums, a conjugate gradients' dot product in the first."""

    direction: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    residual: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    precond: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    conjugate: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    product: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    inverse: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    frame: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    spring: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    schur: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    held: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    partials: vd.TensorView[REAL, (vd.dyn, NODE_PARTIALS), vd.read_write]


@vd.params
class BodySolve:
    """The frames the responding colliders move with, a body's or a link's: per frame its change of velocity over
    the substep relative to its colliders' given motion (spin, then push of its center) and the direction, as its
    system's Jacobian maps them, the conjugate gradients' preconditioned residual and conjugate direction as it maps
    them, and its shares (`frame_hessian`); per collider its frame (-1 none), its contacts' share of that frame's
    gradient or Hessian product."""

    change: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    direction: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    mapped: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    conjugate: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    owner: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    shares: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    frame_shares: vd.TensorView[REAL, (vd.dyn, SHARE_FIELDS), vd.read_write]


@vd.params
class SystemSolve:
    """The responding systems, the unknowns of the solve besides the nodes: each the change over the substep of a
    free body's velocities (spin, then push of its center; a particle's push alone) or an articulation's, relative
    to its colliders' given motion. Per system its dofs, its frames (`BodySolve`'s) in `offsets` and `members`, its
    inertia `A` and `L^-1` for `A = L L^T` (packed lower triangles, entry (i, j <= i) at i (i + 1) / 2 + j), its
    change, direction and gradient, the conjugate gradients' residual, preconditioned residual, conjugate direction
    and its Hessian product as a node's, its preconditioner's Schur block factored in place, its sums as a node's,
    the change it took over the step's substeps and the displacement that moved it by,
    as its frames moved; per frame the Jacobian from its system's velocities to its spin and push."""

    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read]
    change: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    direction: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    gradient: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    residual: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    precond: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    conjugate: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    product: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    hessian: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    sums: vd.TensorView[REAL, (vd.dyn, NODE_PARTIALS), vd.read_write]
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]


def pseudo_normals(
    vertices: np.ndarray, triangles: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """The edge (T, 3, 3) and vertex (V, 3) pseudonormals of triangle meshes whose corners index `vertices`; an
    edge `(k, k + 1)` of one triangle alone takes that triangle's normal twice."""
    corners = vertices[triangles]
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    lengths = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(
        normals, lengths, out=np.zeros_like(normals), where=lengths > 0.0
    )
    t = triangles.shape[0]
    starts = triangles
    ends = np.roll(triangles, -1, axis=1)
    keys = np.stack(
        [np.minimum(starts, ends), np.maximum(starts, ends)], axis=-1
    ).reshape(-1, 2)
    _, inverse = np.unique(keys, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1)
    sums = np.zeros((inverse.max() + 1 if inverse.size else 0, 3))
    np.add.at(sums, inverse, np.repeat(normals, 3, axis=0))
    shared = np.bincount(inverse, minlength=sums.shape[0])
    edges = sums[inverse].reshape(t, 3, 3)
    alone = (shared[inverse] == 1).reshape(t, 3)
    edges[alone] = 2.0 * np.repeat(normals[:, None, :], 3, axis=1)[alone]
    angles = np.zeros((t, 3))
    for k in range(3):
        a = corners[:, (k + 1) % 3] - corners[:, k]
        b = corners[:, (k + 2) % 3] - corners[:, k]
        cosine = np.einsum("ij,ij->i", a, b) / np.maximum(
            np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1), 1e-300
        )
        angles[:, k] = np.arccos(np.clip(cosine, -1.0, 1.0))
    vertex = np.zeros((vertices.shape[0], 3))
    np.add.at(
        vertex,
        triangles.reshape(-1),
        (angles[:, :, None] * normals[:, None, :]).reshape(-1, 3),
    )
    return edges, vertex


# ---- detection --------------------------------------------------------------------------------------------------------


@vd.func
def write_slot(
    contacts,
    p,
    slot,
    collider,
    triangle,
    normal,
    depth,
    velocity,
    weights,
    friction,
):
    vd.scatter(contacts.records, (p, slot, SLOT_COLLIDER), REAL(collider))
    vd.scatter(contacts.records, (p, slot, SLOT_TRIANGLE), REAL(triangle))
    vd.scatter(contacts.records, (p, slot, SLOT_DEPTH), depth)
    vd.scatter(contacts.records, (p, slot, SLOT_FRICTION), friction)
    for k in vd.static(range(3)):
        vd.scatter(contacts.records, (p, slot, SLOT_NORMAL + k), normal[k])
        vd.scatter(contacts.records, (p, slot, SLOT_VELOCITY + k), velocity[k])
        vd.scatter(contacts.records, (p, slot, SLOT_WEIGHTS + k), weights[k])


@vd.func
def keep_slot(contacts, p, found, depth):
    """The slot a contact at `depth` takes: the next free one, else the shallowest when it is deeper, else -1."""
    slot = -1
    if found < CONTACT_SLOTS:
        slot = found
    else:
        shallowest = depth
        for s in vd.static(range(CONTACT_SLOTS)):
            held = contacts.records[p, s, SLOT_DEPTH]
            if held > shallowest:
                shallowest = held
                slot = s
    return slot


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def detect_points(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    nodes: GridNodes,
    colliders: ColliderRows,
    normals: ColliderNormals,
    friction: vd.TensorView[REAL, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    contacts: PointContacts,
    model: ContinuumModel,
    count: vd.u32,
    collider_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's contacts at its substep start with the colliders where they start: the ground, then each
    collider's surface at its nearest triangle, at most `CONTACT_SLOTS` keeping the deepest; and its Delassus. A point
    without a block makes none. A liquid's cones are frictionless: its tangential resistance is its viscosity, in its
    stress, and Coulomb friction would hold it to the walls like sand."""
    p = gid[0]
    if p < count:
        found = 0
        delassus = settings[SET_STEP] * 0.0
        k = blocks.point_block[p]
        if k >= 0:
            xp = x[p]
            h = settings[SET_STEP]
            margin = settings[SET_MARGIN]
            zero = xp * 0.0
            grip = h * 0.0 + 1.0
            if vd.i32(model.materials[model.material[p], MAT_KIND]) == LIQUID:
                grip = h * 0.0
            if settings[SET_GROUND] > 0.0:
                n = vd.Vector(
                    [
                        settings[SET_PLANE_NORMAL],
                        settings[SET_PLANE_NORMAL + 1],
                        settings[SET_PLANE_NORMAL + 2],
                    ]
                )
                d = vd.dot(n, xp) - settings[SET_PLANE_OFFSET]
                if d < margin:
                    write_slot(
                        contacts,
                        p,
                        found,
                        -1,
                        -1,
                        n,
                        d,
                        zero,
                        zero,
                        grip * settings[SET_GROUND_FRICTION],
                    )
                    found += 1
            for c in range(vd.i32(collider_count)):
                span = colliders.spans[c]
                r0, r1, r2, origin = start_frame(span)
                local = to_local(r0, r1, r2, origin, xp)
                root = colliders.roots[c]
                best = h * 0.0 + FAR
                nearest = -1
                closest = zero
                feature = 0
                if root[0] < root[1]:
                    box = colliders.bounds[root[0]]
                    outside = local - vd.clamp(
                        local,
                        vd.Vector([box[0], box[1], box[2]]),
                        vd.Vector([box[3], box[4], box[5]]),
                    )
                    if vd.dot(outside, outside) > margin * margin:
                        best = h * 0.0 - 1.0
                node = root[0]
                while node < root[1] and best >= 0.0:
                    link = colliders.links[node]
                    box = colliders.bounds[node]
                    outside = local - vd.clamp(
                        local,
                        vd.Vector([box[0], box[1], box[2]]),
                        vd.Vector([box[3], box[4], box[5]]),
                    )
                    if vd.dot(outside, outside) < best * best:
                        if link[1] != -1:
                            t = link[1]
                            a = colliders.vertices[
                                colliders.triangles[t, TRI_CORNERS]
                            ]
                            b = colliders.vertices[
                                colliders.triangles[t, TRI_CORNERS + 1]
                            ]
                            e = colliders.vertices[
                                colliders.triangles[t, TRI_CORNERS + 2]
                            ]
                            q, kind = closest_on_triangle(local, a, b, e)
                            gap = local - q
                            d = vd.sqrt(vd.dot(gap, gap))
                            if d < best:
                                best = d
                                nearest = t
                                closest = q
                                feature = kind
                        node += 1
                    else:
                        node = link[0]
                if nearest >= 0:
                    t = nearest
                    a = colliders.vertices[colliders.triangles[t, TRI_CORNERS]]
                    b = colliders.vertices[
                        colliders.triangles[t, TRI_CORNERS + 1]
                    ]
                    e = colliders.vertices[
                        colliders.triangles[t, TRI_CORNERS + 2]
                    ]
                    pseudo = vd.cross(b - a, e - a)
                    if feature >= 4:
                        pseudo = normals.corners[
                            colliders.triangles[t, TRI_CORNERS + feature - 4]
                        ]
                    elif feature >= 1:
                        pseudo = normals.edges[t, feature - 1]
                    gap = local - closest
                    side = vd.dot(gap, pseudo)
                    depth = best
                    if side < 0.0:
                        depth = -best
                    if depth < margin:
                        outward = vd.normalize(pseudo)
                        if best > 1.0e-6 * margin:
                            outward = gap / depth
                        slot = keep_slot(contacts, p, found, depth)
                        if slot >= 0:
                            point = to_world(r0, r1, r2, closest) + origin
                            velocity = displacement(span, point) / h
                            write_slot(
                                contacts,
                                p,
                                slot,
                                c,
                                t,
                                to_world(r0, r1, r2, outward),
                                depth,
                                velocity,
                                triangle_weights(closest, a, b, e),
                                grip * friction[c],
                            )
                        found = vd.min(found + 1, CONTACT_SLOTS)
            if found > 0:
                origin, spacing = grid_frame(settings)
                sx, sy, sz, f = base_node(xp, origin, spacing)
                for oz in vd.static(range(3)):
                    for oy in vd.static(range(3)):
                        for ox in vd.static(range(3)):
                            g = node_of(blocks, k, sx + ox, sy + oy, sz + oz)
                            if g >= 0:
                                m = nodes.mass[g]
                                if m > 0.0:
                                    w = (
                                        spline_weight(f[0], ox)
                                        * spline_weight(f[1], oy)
                                        * spline_weight(f[2], oz)
                                    )
                                    delassus = delassus + w * w / m
        contacts.counts[p] = vd.u32(found)
        contacts.delassus[p] = delassus


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_flags(
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    counts: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    j = gid[0]
    if j < count:
        flag = vd.u32(0)
        if counts[order[j]] > 0:
            flag = vd.u32(1)
        flags[j] = flag


@vd.func
def lower_bound(values, count, value):
    """The first of the `count` ascending `values` at least `value`."""
    low = vd.u32(0)
    high = count
    while low < high:
        middle = (low + high) // 2
        if values[middle] < value:
            low = middle + 1
        else:
            high = middle
    return low


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_cells(
    blocks: GridBlocks,
    solve: ContactSolve,
    stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each occupied block cell's first contact point."""
    k = gid[0]
    total = solve.total[0]
    if k == 0:
        vd.scatter(stats, STAT_CONTACTS, vd.max(stats[STAT_CONTACTS], total))
    if k < blocks.counts[0]:
        for c in range(BLOCK_NODES + 1):
            vd.scatter(
                solve.cells,
                (k, c),
                lower_bound(solve.slots, total, blocks.cells[k, c]),
            )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_points(
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    solve: ContactSolve,
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    q = gid[0]
    if q < solve.total[0]:
        solve.points[q] = order[solve.slots[q]]


# ---- solve ------------------------------------------------------------------------------------------------------------


@vd.func
def cone_frame(record):
    normal = vd.Vector(
        [record[SLOT_NORMAL], record[SLOT_NORMAL + 1], record[SLOT_NORMAL + 2]]
    )
    first, second = tangent_basis(normal)
    return normal, first, second


@vd.func
def blended_velocity(blocks, velocities, k, sx, sy, sz, f):
    """`sum w v_i` over a point's nodes."""
    velocity = f * 0.0
    for oz in vd.static(range(3)):
        for oy in vd.static(range(3)):
            for ox in vd.static(range(3)):
                node = node_of(blocks, k, sx + ox, sy + oy, sz + oz)
                if node >= 0:
                    w = (
                        spline_weight(f[0], ox)
                        * spline_weight(f[1], oy)
                        * spline_weight(f[2], oz)
                    )
                    velocity = velocity + w * velocities[node]
    return velocity


@vd.func
def slot_cone(record, delassus, vc, h):
    """A slot's impulse and Hessian `G` in its cone's frame (normal first) at the cone velocity `vc`; the
    regularization is near-rigid on the point's Delassus."""
    r = vd.Vector(
        [
            NEAR_RIGID_SCALE * delassus,
            FRICTION_REGULARIZATION * delassus,
            FRICTION_REGULARIZATION * delassus,
        ]
    )
    target = vd.Vector(
        [-record[SLOT_DEPTH] / (h + h * INVERSE_PI), h * 0.0, h * 0.0]
    )
    return project(CONE, 3, (target - vc) / r, r, record[SLOT_FRICTION])


@vd.func
def cone_terms(record, delassus, relative, h):
    """A slot's cone velocity, impulse and Hessian (`slot_cone`) at the point's velocity `relative` to the surface
    in world axes."""
    normal, first, second = cone_frame(record)
    vc = vd.Vector(
        [
            vd.dot(normal, relative),
            vd.dot(first, relative),
            vd.dot(second, relative),
        ]
    )
    impulse, hessian = slot_cone(record, delassus, vc, h)
    return vc, impulse, hessian


@vd.func
def surface_velocity(record):
    return vd.Vector(
        [
            record[SLOT_VELOCITY],
            record[SLOT_VELOCITY + 1],
            record[SLOT_VELOCITY + 2],
        ]
    )


@vd.func
def body_motion(record, xp, bodies, body, values):
    """The velocity at `xp` of the body of the slot's collider from its row of `values` (spin, then push of its
    center), zero for a slot on no body."""
    result = xp * 0.0
    c = vd.i32(record[SLOT_COLLIDER])
    if c >= 0:
        b = body.owner[c]
        if b >= 0:
            row = values[b]
            center = vd.Vector(
                [
                    bodies[b, BODY_CENTER],
                    bodies[b, BODY_CENTER + 1],
                    bodies[b, BODY_CENTER + 2],
                ]
            )
            result = row[3:6] + vd.cross(row[0:3], xp - center)
    return result


@vd.func
def world_hessian(record, g):
    """A cone's Hessian `G` from its frame (normal first) to world axes."""
    normal, first, second = cone_frame(record)
    columns = vd.Matrix(
        [
            [normal[0], first[0], second[0]],
            [normal[1], first[1], second[1]],
            [normal[2], first[2], second[2]],
        ]
    )
    inner = vd.Matrix(
        [
            [g[0, 0], g[0, 1], g[0, 2]],
            [g[1, 0], g[1, 1], g[1, 2]],
            [g[2, 0], g[2, 1], g[2, 2]],
        ]
    )
    rows = vd.Matrix(
        [
            [normal[0], normal[1], normal[2]],
            [first[0], first[1], first[2]],
            [second[0], second[1], second[2]],
        ]
    )
    return columns @ inner @ rows


@vd.func
def packed_world(world):
    """A world Hessian as (xx, yy, zz, xy, xz, yz), its off-diagonal symmetrized."""
    return vd.Vector(
        [
            world[0, 0],
            world[1, 1],
            world[2, 2],
            0.5 * (world[0, 1] + world[1, 0]),
            0.5 * (world[0, 2] + world[2, 0]),
            0.5 * (world[1, 2] + world[2, 1]),
        ]
    )


@vd.func
def unpacked(s):
    return vd.Matrix(
        [[s[0], s[3], s[4]], [s[3], s[1], s[5]], [s[4], s[5], s[2]]]
    )


@vd.func
def slot_frame(record, body):
    """The frame the slot's collider moves with, -1 for none."""
    b = vd.i32(-1)
    c = vd.i32(record[SLOT_COLLIDER])
    if c >= 0:
        b = body.owner[c]
    return b


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_terms(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    nodes: GridNodes,
    contacts: PointContacts,
    solve: ContactSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    final: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each contact point's cones at the nodes' and bodies' current velocities: their velocities and impulses in
    their frames, their Hessians and the sums of their impulses and Hessians in world axes, and the point's frame,
    its first cone's on one, with the sum of the Hessians of its cones on that frame. A `final` evaluation runs
    after convergence too."""
    q = gid[0]
    if q < solve.total[0] and (final != 0 or solve.state[SOLVE_DONE] == 0.0):
        p = solve.points[q]
        h = settings[SET_STEP]
        origin, spacing = grid_frame(settings)
        sx, sy, sz, f = base_node(x[p], origin, spacing)
        velocity = blended_velocity(
            blocks, nodes.v, blocks.point_block[p], sx, sy, sz, f
        )
        delassus = contacts.delassus[p]
        total = velocity * 0.0
        stiffness = vd.tensor.zeros(REAL, (6,))
        held = vd.tensor.zeros(REAL, (6,))
        frame = vd.i32(-1)
        for s in vd.static(range(CONTACT_SLOTS)):
            if vd.u32(s) < contacts.counts[p]:
                record = contacts.records[p, s]
                relative = (
                    velocity
                    - surface_velocity(record)
                    - body_motion(record, x[p], bodies, body, body.change)
                )
                vc, impulse, g = cone_terms(record, delassus, relative, h)
                normal, first, second = cone_frame(record)
                total = (
                    total
                    + impulse[0] * normal
                    + impulse[1] * first
                    + impulse[2] * second
                )
                world = packed_world(world_hessian(record, g))
                stiffness = stiffness + world
                b = slot_frame(record, body)
                if b >= 0 and (frame < 0 or frame == b):
                    frame = b
                    held = held + world
                for k in vd.static(range(3)):
                    solve.cone[q, s, k] = impulse[k]
                    solve.velocity[q, s, k] = vc[k]
                for k in vd.static(range(6)):
                    solve.hessians[q, s, k] = world[k]
        solve.impulse[q] = total
        solve.stiffness[q] = stiffness
        solve.held[q] = held
        solve.frame[q] = frame


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_newton(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    nodes: GridNodes,
    solve: ContactSolve,
    node: NodeSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's gradient `g = m (v - v*) - sum w J^T gamma` as the conjugate gradients' residual `-g` from a
    zero direction, and its preconditioner's lumped 3x3 block `H = m I + sum w J^T G J`, gathered from the contact
    points of the 27 cells whose kernels reach it; the workgroup's partial sums of the convergence test. A workgroup
    per active block, a lane per node.

    `H` is the row sum of the Hessian's blocks over a point's nodes rather than their diagonal `w^2`: with the
    weights summing to one `diag(w) - w w^T` is positive semidefinite, so it bounds the Hessian and a stiff point's
    nodes move it by its own correction. On the diagonal each node moves it by all of it, so the point overshoots
    by `1 / sum w^2`, about 20 times.

    A node held by a frame, its first point's, takes `K = sum w G` over its points on that frame as the spring
    tying it to the frame, which the preconditioner eliminates (`system_newton`): its Schur block `K - K H^-1 K`."""
    a = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    h = settings[SET_STEP]
    zero = h * 0.0
    sums = vd.Vector([zero, zero, zero, zero, zero])
    if a < blocks.counts[1] and not done:
        origin, spacing = grid_frame(settings)
        bx, by, bz = key_block(blocks.active[a])
        lx, ly, lz = lane_node(vd.i32(lane))
        nx = 4 * bx + lx
        ny = 4 * by + ly
        nz = 4 * bz + lz
        pushed = vd.Vector([zero, zero, zero])
        stiffness = vd.tensor.zeros(REAL, (6,))
        held = vd.tensor.zeros(REAL, (6,))
        frame = vd.i32(-1)
        for oz in vd.static(range(3)):
            for oy in vd.static(range(3)):
                for ox in vd.static(range(3)):
                    cx = nx - ox
                    cy = ny - oy
                    cz = nz - oz
                    t = (
                        (bx - (cx >> 2))
                        + 2 * (by - (cy >> 2))
                        + 4 * (bz - (cz >> 2))
                    )
                    k = blocks.sources[a, t]
                    if k >= 0:
                        cell = (cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)
                        corner = vd.Vector(
                            [
                                REAL(cx - NODE_SHIFT),
                                REAL(cy - NODE_SHIFT),
                                REAL(cz - NODE_SHIFT),
                            ]
                        )
                        for q in range(
                            vd.i32(solve.cells[k, cell]),
                            vd.i32(solve.cells[k, cell + 1]),
                        ):
                            p = solve.points[q]
                            f = (x[p] - origin) / spacing - corner
                            w = (
                                spline_weight(f[0], ox)
                                * spline_weight(f[1], oy)
                                * spline_weight(f[2], oz)
                            )
                            pushed = pushed + w * solve.impulse[q]
                            stiffness = stiffness + w * solve.stiffness[q]
                            b = solve.frame[q]
                            if b >= 0 and (frame < 0 or frame == b):
                                frame = b
                                held = held + w * solve.held[q]
        g = gid[0]
        m = nodes.mass[g]
        residual = pushed * 0.0
        inverse = vd.tensor.zeros(REAL, (6,))
        schur = vd.tensor.zeros(REAL, (6,))
        if m > 0.0:
            v = nodes.v[g]
            gradient = m * (v - nodes.free[g]) - pushed
            residual = -gradient
            inverse = symmetric_inverse(
                m + stiffness[0],
                m + stiffness[1],
                m + stiffness[2],
                stiffness[3],
                stiffness[4],
                stiffness[5],
            )
            spring = unpacked(held)
            schur = packed_world(spring - spring @ unpacked(inverse) @ spring)
            sums = vd.Vector(
                [
                    vd.dot(gradient, gradient) / m,
                    m * vd.dot(v, v),
                    vd.dot(pushed, pushed) / m,
                    zero,
                    zero,
                ]
            )
        else:
            frame = vd.i32(-1)
            held = held * 0.0
        node.direction[g] = residual * 0.0
        node.residual[g] = residual
        node.inverse[g] = inverse
        node.frame[g] = frame
        node.spring[g] = held
        node.schur[g] = schur
    partial[lane] = sums
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        node.partials[a] = partial[0]


@vd.func
def symmetric_inverse(xx, yy, zz, xy, xz, yz):
    """The inverse of a symmetric positive definite 3x3 matrix by its adjugate, as (xx, yy, zz, xy, xz, yz)."""
    c00 = yy * zz - yz * yz
    c01 = xz * yz - xy * zz
    c02 = xy * yz - xz * yy
    det = xx * c00 + xy * c01 + xz * c02
    return (
        vd.Vector(
            [
                c00,
                xx * zz - xz * xz,
                xx * yy - xy * xy,
                c01,
                c02,
                xy * xz - xx * yz,
            ]
        )
        / det
    )


@vd.func
def apply_symmetric(s, b):
    return vd.Vector(
        [
            s[0] * b[0] + s[3] * b[1] + s[4] * b[2],
            s[3] * b[0] + s[1] * b[1] + s[5] * b[2],
            s[4] * b[0] + s[5] * b[1] + s[2] * b[2],
        ]
    )


@vd.func
def node_offset(blocks, a, lane, origin, spacing, center):
    """Node `lane` of active block `a` from `center`."""
    bx, by, bz = key_block(blocks.active[a])
    lx, ly, lz = lane_node(vd.i32(lane))
    index = vd.Vector(
        [
            4 * bx + lx - NODE_SHIFT,
            4 * by + ly - NODE_SHIFT,
            4 * bz + lz - NODE_SHIFT,
        ]
    )
    return origin + spacing * index - center


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_follow(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's preconditioned residual `z = z0 + H^-1 K A z_frame` (`node_precondition`), `A z_frame` its
    frame's at the node (`system_precondition`), and the workgroup's share of `r . z` in its partial sums' first."""
    a = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    h = settings[SET_STEP]
    zero = h * 0.0
    sums = vd.Vector([zero, zero, zero, zero, zero])
    if a < blocks.counts[1] and not done:
        g = gid[0]
        z = node.precond[g]
        b = node.frame[g]
        if b >= 0:
            origin, spacing = grid_frame(settings)
            r = node_offset(
                blocks, a, lane, origin, spacing, body_center(bodies, b)
            )
            row = body.mapped[b]
            z = z + unpacked(node.inverse[g]) @ (
                unpacked(node.spring[g]) @ (row[3:6] + vd.cross(row[0:3], r))
            )
        node.precond[g] = z
        sums = vd.Vector([vd.dot(node.residual[g], z), zero, zero, zero, zero])
    partial[lane] = sums
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        node.partials[a] = partial[0]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_precondition(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    first: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    """Each node's residual on its block alone, `z0 = H^-1 r`, and the pull `K z0` of its spring on its frame, after
    the last conjugate gradients iteration's step (`node_step`) unless `first`."""
    if group[0] < blocks.counts[1] and solve.state[SOLVE_DONE] == 0.0:
        g = gid[0]
        if first == 0:
            node_step(solve, node, g)
        z = apply_symmetric(node.inverse[g], node.residual[g])
        node.precond[g] = z
        node.held[g] = apply_symmetric(node.spring[g], z)


@vd.func
def conjugate_step(solve):
    """The conjugate gradients' step `r . z / p . H p`, zero once the direction vanishes."""
    alpha = solve.state[SOLVE_RHO] * 0.0
    if solve.state[SOLVE_CURVE] > 0.0:
        alpha = solve.state[SOLVE_RHO] / solve.state[SOLVE_CURVE]
    return alpha


@vd.func
def node_step(solve, node, g):
    """`d += alpha p` and `r -= alpha H p` at node `g`."""
    alpha = conjugate_step(solve)
    node.direction[g] = node.direction[g] + alpha * node.conjugate[g]
    node.residual[g] = node.residual[g] - alpha * node.product[g]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_product(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    contacts: PointContacts,
    solve: ContactSolve,
    node: NodeSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each cone's `G u` in world axes, `u` the velocity at the point relative to its body's of the conjugate
    direction `p = z + beta p` the products update to (`node_product`, `system_product`), and their sum per point."""
    q = gid[0]
    if q < solve.total[0] and solve.state[SOLVE_DONE] == 0.0:
        p = solve.points[q]
        beta = solve.state[SOLVE_BETA]
        origin, spacing = grid_frame(settings)
        sx, sy, sz, f = base_node(x[p], origin, spacing)
        block = blocks.point_block[p]
        blend = blended_velocity(
            blocks, node.precond, block, sx, sy, sz, f
        ) + beta * blended_velocity(
            blocks, node.conjugate, block, sx, sy, sz, f
        )
        total = blend * 0.0
        for s in vd.static(range(CONTACT_SLOTS)):
            if vd.u32(s) < contacts.counts[p]:
                record = contacts.records[p, s]
                motion = body_motion(
                    record, x[p], bodies, body, body.mapped
                ) + beta * body_motion(
                    record, x[p], bodies, body, body.conjugate
                )
                y = apply_symmetric(solve.hessians[q, s], blend - motion)
                total = total + y
                for k in vd.static(range(3)):
                    solve.slot_product[q, s, k] = y[k]
        solve.product[q] = total


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_product(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    nodes: GridNodes,
    solve: ContactSolve,
    node: NodeSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's conjugate direction `p = z + beta p` and its Hessian product `m p + sum w G u`
    (`contact_product`), gathered as `node_newton` does, and the workgroup's share of `p . H p` in its partial sums'
    first."""
    a = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    h = settings[SET_STEP]
    zero = h * 0.0
    sums = vd.Vector([zero, zero, zero, zero, zero])
    if a < blocks.counts[1] and not done:
        origin, spacing = grid_frame(settings)
        bx, by, bz = key_block(blocks.active[a])
        lx, ly, lz = lane_node(vd.i32(lane))
        nx = 4 * bx + lx
        ny = 4 * by + ly
        nz = 4 * bz + lz
        pushed = vd.Vector([zero, zero, zero])
        for oz in vd.static(range(3)):
            for oy in vd.static(range(3)):
                for ox in vd.static(range(3)):
                    cx = nx - ox
                    cy = ny - oy
                    cz = nz - oz
                    t = (
                        (bx - (cx >> 2))
                        + 2 * (by - (cy >> 2))
                        + 4 * (bz - (cz >> 2))
                    )
                    k = blocks.sources[a, t]
                    if k >= 0:
                        cell = (cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)
                        corner = vd.Vector(
                            [
                                REAL(cx - NODE_SHIFT),
                                REAL(cy - NODE_SHIFT),
                                REAL(cz - NODE_SHIFT),
                            ]
                        )
                        for q in range(
                            vd.i32(solve.cells[k, cell]),
                            vd.i32(solve.cells[k, cell + 1]),
                        ):
                            f = (x[solve.points[q]] - origin) / spacing - corner
                            w = (
                                spline_weight(f[0], ox)
                                * spline_weight(f[1], oy)
                                * spline_weight(f[2], oz)
                            )
                            pushed = pushed + w * solve.product[q]
        g = gid[0]
        conjugate = (
            node.precond[g] + solve.state[SOLVE_BETA] * node.conjugate[g]
        )
        node.conjugate[g] = conjugate
        product = nodes.mass[g] * conjugate + pushed
        node.product[g] = product
        sums = vd.Vector([vd.dot(conjugate, product), zero, zero, zero, zero])
    partial[lane] = sums
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        node.partials[a] = partial[0]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_search_sums(
    blocks: GridBlocks,
    nodes: GridNodes,
    solve: ContactSolve,
    node: NodeSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's direction after the last conjugate gradients iteration's step, and the workgroup's partial sums
    of the momentum terms along it, `m (v - v*) . d` and `m |d|^2`."""
    a = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    h = settings[SET_STEP]
    zero = h * 0.0
    sums = vd.Vector([zero, zero, zero, zero, zero])
    if a < blocks.counts[1] and not done:
        g = gid[0]
        node_step(solve, node, g)
        m = nodes.mass[g]
        d = node.direction[g]
        sums = vd.Vector(
            [
                zero,
                zero,
                zero,
                m * vd.dot(nodes.v[g] - nodes.free[g], d),
                m * vd.dot(d, d),
            ]
        )
    partial[lane] = sums
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        node.partials[a] = partial[0]


@vd.func
def body_center(bodies, b):
    return vd.Vector(
        [
            bodies[b, BODY_CENTER],
            bodies[b, BODY_CENTER + 1],
            bodies[b, BODY_CENTER + 2],
        ]
    )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def body_shares(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    contacts: PointContacts,
    solve: ContactSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider's share of its body's gradient `sum A^T P` over its contacts (torque, then force), `P` a cone's
    impulse on its point and `A = [-[r]x, I]` the body's velocity there from its spin and push, `r` from the body's
    center. A workgroup per collider; the lanes' sums over the contact points in sorted order reduce in a fixed
    tree."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, 6))
    b = body.owner[c]
    h = settings[SET_STEP]
    torque = vd.Vector([h * 0.0, h * 0.0, h * 0.0])
    force = torque
    if b >= 0 and solve.state[SOLVE_DONE] == 0.0:
        center = body_center(bodies, b)
        source = REAL(c)
        q = lane
        while q < solve.total[0]:
            p = solve.points[q]
            for s in vd.static(range(CONTACT_SLOTS)):
                if vd.u32(s) < contacts.counts[p]:
                    record = contacts.records[p, s]
                    if (
                        record[SLOT_COLLIDER] > source - 0.5
                        and record[SLOT_COLLIDER] < source + 0.5
                    ):
                        normal, first, second = cone_frame(record)
                        cone = solve.cone[q, s]
                        push = (
                            cone[0] * normal
                            + cone[1] * first
                            + cone[2] * second
                        )
                        force = force + push
                        torque = torque + vd.cross(x[p] - center, push)
            q += GRID_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        body.shares[c] = partial[0]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def body_product(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    contacts: PointContacts,
    solve: ContactSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider's share of its body's Hessian product `-sum A^T G u` over its contacts (`contact_product`), as
    `body_shares`."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, 6))
    b = body.owner[c]
    h = settings[SET_STEP]
    torque = vd.Vector([h * 0.0, h * 0.0, h * 0.0])
    force = torque
    if b >= 0 and solve.state[SOLVE_DONE] == 0.0:
        center = body_center(bodies, b)
        source = REAL(c)
        q = lane
        while q < solve.total[0]:
            p = solve.points[q]
            for s in vd.static(range(CONTACT_SLOTS)):
                if vd.u32(s) < contacts.counts[p]:
                    record = contacts.records[p, s]
                    if (
                        record[SLOT_COLLIDER] > source - 0.5
                        and record[SLOT_COLLIDER] < source + 0.5
                    ):
                        push = -solve.slot_product[q, s]
                        force = force + push
                        torque = torque + vd.cross(x[p] - center, push)
            q += GRID_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        body.shares[c] = partial[0]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def frame_coupling(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each frame's coupling share `sum A^T K z0` over the nodes it holds (`node_precondition`), as
    `frame_hessian`'s."""
    f = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, 6))
    h = settings[SET_STEP]
    torque = vd.Vector([h * 0.0, h * 0.0, h * 0.0])
    force = torque
    if solve.state[SOLVE_DONE] == 0.0:
        center = body_center(bodies, f)
        origin, spacing = grid_frame(settings)
        a = vd.u32(0)
        while a < blocks.counts[1]:
            g = a * vd.u32(GRID_LANES) + lane
            if node.frame[g] == vd.i32(f):
                pull = node.held[g]
                force = force + pull
                torque = torque + vd.cross(
                    node_offset(blocks, a, lane, origin, spacing, center), pull
                )
            a += vd.u32(1)
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = partial[0]
        for k in vd.static(range(6)):
            body.frame_shares[f, SHARE_COUPLED + k] = total[k]


@vd.func
def add_frame_hessian(values, start, world, r):
    """`values` plus `A^T W A` packed from `start` (lower triangle over spin, then push), `W` a world Hessian at `r`
    from the frame's center and `A = [-[r]x, I]` the frame's velocity there."""
    zero = r[0] * 0.0
    turn = vd.Matrix(
        [[zero, r[2], -r[1]], [-r[2], zero, r[0]], [r[1], -r[0], zero]]
    )
    moved = world @ turn
    spun = (
        vd.Matrix(
            [
                [turn[0, 0], turn[1, 0], turn[2, 0]],
                [turn[0, 1], turn[1, 1], turn[2, 1]],
                [turn[0, 2], turn[1, 2], turn[2, 2]],
            ]
        )
        @ moved
    )
    result = values
    for i in vd.static(range(3)):
        for j in vd.static(range(3)):
            result = result.at[start + (i + 3) * (i + 4) // 2 + j].add(
                moved[i, j]
            )
        for j in vd.static(range(i + 1)):
            result = result.at[start + i * (i + 1) // 2 + j].add(spun[i, j])
            result = result.at[start + (i + 3) * (i + 4) // 2 + j + 3].add(
                world[i, j]
            )
    return result


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def frame_hessian(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each frame's shares: its colliders' gradient shares summed in their order, and over the nodes it holds
    (`node_newton`) the Schur Hessian `sum A^T (K - K H^-1 K) A`, `A = [-[r]x, I]` the frame's velocity at the
    node, `r` from its center. A workgroup per frame; the lanes stride the active blocks' nodes and reduce in a
    fixed tree."""
    f = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, SHARE_FIELDS))
    values = vd.tensor.zeros(REAL, (SHARE_FIELDS,))
    if solve.state[SOLVE_DONE] == 0.0:
        center = body_center(bodies, f)
        origin, spacing = grid_frame(settings)
        a = vd.u32(0)
        while a < blocks.counts[1]:
            g = a * vd.u32(GRID_LANES) + lane
            if node.frame[g] == vd.i32(f):
                r = node_offset(blocks, a, lane, origin, spacing, center)
                values = add_frame_hessian(
                    values, SHARE_HESSIAN, unpacked(node.schur[g]), r
                )
            a += vd.u32(1)
    partial[lane] = values
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = partial[0]
        for m in range(offsets[f], offsets[f + 1]):
            share = body.shares[members[m]]
            for k in vd.static(range(6)):
                total = total.at[k].add(share[k])
        body.frame_shares[f] = total


@vd.func
def packed(i, j):
    """The entry of (i, j) in a packed symmetric triangle."""
    upper = vd.max(i, j)
    return upper * (upper + 1) // 2 + vd.min(i, j)


@vd.func
def factor_system(hessian, y, n):
    """`H = L D L^T` in place in row `y`'s packed triangle over its first `n` dofs, column `col` keeping `D L`
    below the pivot as `islands.factor_block`."""
    for col in range(n):
        inverse_pivot = 1.0 / hessian[y, col * (col + 3) // 2]
        for j in range(col + 1, n):
            factor = hessian[y, j * (j + 1) // 2 + col] * inverse_pivot
            for i in range(j, n):
                entry = i * (i + 1) // 2 + j
                vd.scatter(
                    hessian,
                    (y, entry),
                    hessian[y, entry]
                    - hessian[y, i * (i + 1) // 2 + col] * factor,
                )


@vd.func
def solve_system(hessian, y, n, values):
    """`values[y] <- H^-1 values[y]` over the first `n` dofs on `factor_system`'s factor."""
    for col in range(n):
        value = values[y, col] / hessian[y, col * (col + 3) // 2]
        for j in range(col + 1, n):
            vd.scatter(
                values,
                (y, j),
                values[y, j] - hessian[y, j * (j + 1) // 2 + col] * value,
            )
    k = n - 1
    while k >= 0:
        value = values[y, k] / hessian[y, k * (k + 3) // 2]
        vd.scatter(values, (y, k), value)
        for i in range(k):
            vd.scatter(
                values,
                (y, i),
                values[y, i] - hessian[y, k * (k + 1) // 2 + i] * value,
            )
        k -= 1


@vd.func
def system_inertia(system, y, n, values, i):
    """Row `i` of `A values[y]`."""
    total = system.mass[y, 0] * 0.0
    for j in range(n):
        total = total + system.mass[y, packed(i, j)] * values[y, j]
    return total


@vd.func
def system_pushed(body, system, y, i, share):
    """Entry `i` of `sum J^T s` over the system's frames, `s` a frame's six shares from `share`."""
    total = system.mass[y, 0] * 0.0
    for m in range(system.offsets[y], system.offsets[y + 1]):
        f = system.members[m]
        for a in vd.static(range(6)):
            total = (
                total
                + system.jacobian[f, a, i] * body.frame_shares[f, share + a]
            )
    return total


@vd.func
def map_frames(system, y, n, values, frames):
    """`frames[f] = J values[y]` for each of the system's frames."""
    for m in range(system.offsets[y], system.offsets[y + 1]):
        f = system.members[m]
        for a in vd.static(range(6)):
            total = values[y, 0] * 0.0
            for e in range(n):
                total = total + system.jacobian[f, a, e] * values[y, e]
            vd.scatter(frames, (f, a), total)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_newton(
    body: BodySolve,
    system: SystemSolve,
    solve: ContactSolve,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's gradient `g = A change + sum J^T s` as the conjugate gradients' residual `-g` from a zero
    direction, its preconditioner's Schur complement `S = A + sum J^T S_f J` factored, `s` and `S_f` its frames'
    gradient and Schur Hessian shares (`frame_hessian`), and its sums of the convergence test as a node's with
    `D = L^-1`.

    The preconditioner is the exact block elimination of a model whose nodes are tied to their frames by the
    springs `K` their Hessian blocks hold, positive definite: `z0 = H^-1 r` per node, the systems' `S^-1` of their
    residual plus their nodes' pull `sum J^T A^T K z0` (`system_precondition`), and each held node following its
    frame, `z = z0 + H^-1 K A z_frame` (`node_follow`). A frame and the nodes it holds stiffly move together along
    it, and the frame meets their mass once each. A block-diagonal preconditioner stops each against the other held
    still and stalls; a Schur complement per contact point counts a node once per point on it, and overshoots."""
    y = gid[0]
    if y < count and solve.state[SOLVE_DONE] == 0.0:
        n = system.dofs[y]
        start = system.offsets[y]
        end = system.offsets[y + 1]
        for i in range(n):
            gradient = system_inertia(
                system, y, n, system.change, i
            ) + system_pushed(body, system, y, i, 0)
            vd.scatter(system.gradient, (y, i), gradient)
            vd.scatter(system.residual, (y, i), -gradient)
            vd.scatter(system.direction, (y, i), gradient * 0.0)
            for j in range(i + 1):
                value = system.mass[y, i * (i + 1) // 2 + j]
                for m in range(start, end):
                    f = system.members[m]
                    for a in vd.static(range(6)):
                        column = value * 0.0
                        for b in vd.static(range(6)):
                            entry = (
                                SHARE_HESSIAN
                                + max(a, b) * (max(a, b) + 1) // 2
                                + min(a, b)
                            )
                            column = (
                                column
                                + body.frame_shares[f, entry]
                                * system.jacobian[f, b, j]
                            )
                        value = value + system.jacobian[f, a, i] * column
                vd.scatter(system.hessian, (y, i * (i + 1) // 2 + j), value)
        factor_system(system.hessian, y, n)
        zero = system.mass[y, 0] * 0.0
        sums = vd.Vector([zero, zero, zero, zero, zero])
        for i in range(n):
            scaled = zero
            scaled_pushed = zero
            for j in range(i + 1):
                entry = system.inverse[y, i * (i + 1) // 2 + j]
                scaled = scaled + entry * system.gradient[y, j]
                scaled_pushed = scaled_pushed + entry * system_pushed(
                    body, system, y, j, 0
                )
            sums = sums + vd.Vector(
                [
                    scaled * scaled,
                    system.change[y, i]
                    * system_inertia(system, y, n, system.change, i),
                    scaled_pushed * scaled_pushed,
                    zero,
                    zero,
                ]
            )
        system.sums[y] = sums


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_precondition(
    body: BodySolve,
    system: SystemSolve,
    solve: ContactSolve,
    count: vd.u32,
    first: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's preconditioned residual `z = S^-1 (r + sum J^T k)`, `k` its frames' coupling shares
    (`frame_coupling`), its frames' `J z`, and its share of `r . z` in its sums' first, after the last conjugate
    gradients iteration's step unless `first`."""
    y = gid[0]
    if y < count and solve.state[SOLVE_DONE] == 0.0:
        n = system.dofs[y]
        if first == 0:
            system_step(solve, system, y, n)
        for i in range(n):
            vd.scatter(
                system.precond,
                (y, i),
                system.residual[y, i]
                + system_pushed(body, system, y, i, SHARE_COUPLED),
            )
        solve_system(system.hessian, y, n, system.precond)
        dot = system.mass[y, 0] * 0.0
        for i in range(n):
            dot = dot + system.residual[y, i] * system.precond[y, i]
        system.sums[y] = vd.Vector(
            [dot, dot * 0.0, dot * 0.0, dot * 0.0, dot * 0.0]
        )
        map_frames(system, y, n, system.precond, body.mapped)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_product(
    body: BodySolve,
    system: SystemSolve,
    solve: ContactSolve,
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's conjugate direction `p = z + beta p`, its frames' `J p`, its Hessian product
    `A p + sum J^T c`, `c` its frames' colliders' shares (`body_product`) summed in their order, and its share of
    `p . H p` in its sums' first."""
    y = gid[0]
    if y < count and solve.state[SOLVE_DONE] == 0.0:
        n = system.dofs[y]
        beta = solve.state[SOLVE_BETA]
        for i in range(n):
            vd.scatter(
                system.conjugate,
                (y, i),
                system.precond[y, i] + beta * system.conjugate[y, i],
            )
        map_frames(system, y, n, system.conjugate, body.conjugate)
        dot = system.mass[y, 0] * 0.0
        for i in range(n):
            value = system_inertia(system, y, n, system.conjugate, i)
            for m in range(system.offsets[y], system.offsets[y + 1]):
                f = system.members[m]
                for k in range(offsets[f], offsets[f + 1]):
                    share = body.shares[members[k]]
                    for a in vd.static(range(6)):
                        value = value + system.jacobian[f, a, i] * share[a]
            vd.scatter(system.product, (y, i), value)
            dot = dot + system.conjugate[y, i] * value
        system.sums[y] = vd.Vector(
            [dot, dot * 0.0, dot * 0.0, dot * 0.0, dot * 0.0]
        )


@vd.func
def system_step(solve, system, y, n):
    """`d += alpha p` and `r -= alpha H p` of system `y`."""
    alpha = conjugate_step(solve)
    for i in range(n):
        vd.scatter(
            system.direction,
            (y, i),
            system.direction[y, i] + alpha * system.conjugate[y, i],
        )
        vd.scatter(
            system.residual,
            (y, i),
            system.residual[y, i] - alpha * system.product[y, i],
        )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_search_sums(
    body: BodySolve,
    system: SystemSolve,
    solve: ContactSolve,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's direction after the last conjugate gradients iteration's step, its momentum terms along it as
    a node's and its frames' directions `J d`."""
    y = gid[0]
    if y < count and solve.state[SOLVE_DONE] == 0.0:
        n = system.dofs[y]
        system_step(solve, system, y, n)
        zero = system.mass[y, 0] * 0.0
        linear = zero
        quadratic = zero
        for i in range(n):
            moved = system_inertia(system, y, n, system.direction, i)
            linear = linear + system.change[y, i] * moved
            quadratic = quadratic + system.direction[y, i] * moved
        system.sums[y] = vd.Vector([zero, zero, zero, linear, quadratic])
        map_frames(system, y, n, system.direction, body.direction)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_update(
    body: BodySolve,
    system: SystemSolve,
    solve: ContactSolve,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    y = gid[0]
    if y < count and solve.state[SOLVE_DONE] == 0.0:
        n = system.dofs[y]
        for i in range(n):
            vd.scatter(
                system.change,
                (y, i),
                system.change[y, i]
                + solve.state[SOLVE_STEP] * system.direction[y, i],
            )
        map_frames(system, y, n, system.change, body.change)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_reset(
    body: BodySolve,
    system: SystemSolve,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    y = gid[0]
    if y < count:
        n = system.dofs[y]
        for i in range(n):
            vd.scatter(system.change, (y, i), system.change[y, i] * 0.0)
        map_frames(system, y, n, system.change, body.change)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def system_take(
    system: SystemSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's solved change, added to what it took over the step, and the substep's displacement at all it
    took so far, as `respond_bodies` moves its frames."""
    y = gid[0]
    if y < count:
        h = settings[SET_STEP]
        for i in range(system.dofs[y]):
            taken = system.taken[y, i] + system.change[y, i]
            vd.scatter(system.taken, (y, i), taken)
            vd.scatter(system.moved, (y, i), system.moved[y, i] + h * taken)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def free_systems(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    free: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read_write],
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    width: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each free system's tables from its frame's row, its world inertia about its center on the spin and its mass
    on the push; a particle (no inverse inertia) has the push alone. Every system's `taken` and `moved` clear, an
    articulation's tables are its loader's."""
    y = gid[0]
    if y < count:
        for e in range(width):
            vd.scatter(taken, (y, e), REAL(0.0))
            vd.scatter(moved, (y, e), REAL(0.0))
        if free[y] >= 0:
            f = members[offsets[y]]
            row = bodies[f]
            i = row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6]
            turning = i[0] + i[1] + i[2] > 0.0
            shift = 0
            if turning:
                shift = 3
            for e in range(width):
                for a in vd.static(range(6)):
                    value = REAL(0.0)
                    if a < 3:
                        if turning and e == a:
                            value = REAL(1.0)
                    elif e == a - 3 + shift:
                        value = REAL(1.0)
                    vd.scatter(jacobian, (f, a, e), value)
            for e in range(width * (width + 1) // 2):
                vd.scatter(mass, (y, e), REAL(0.0))
                vd.scatter(inverse, (y, e), REAL(0.0))
            m = 1.0 / row[BODY_INVERSE_MASS]
            root = 1.0 / vd.sqrt(m)
            for k in vd.static(range(3)):
                diagonal = (k + shift) * (k + shift + 3) // 2
                vd.scatter(mass, (y, diagonal), m)
                vd.scatter(inverse, (y, diagonal), root)
            if turning:
                s = symmetric_inverse(i[0], i[1], i[2], i[3], i[4], i[5])
                l00 = vd.sqrt(s[0])
                l10 = s[3] / l00
                l20 = s[4] / l00
                l11 = vd.sqrt(s[1] - l10 * l10)
                l21 = (s[5] - l20 * l10) / l11
                l22 = vd.sqrt(s[2] - l20 * l20 - l21 * l21)
                a00 = 1.0 / l00
                a11 = 1.0 / l11
                a22 = 1.0 / l22
                a10 = -l10 * a00 * a11
                a21 = -l21 * a11 * a22
                a20 = -(l20 * a00 + l21 * a10) * a22
                inertia = vd.Vector([s[0], s[3], s[1], s[4], s[5], s[2]])
                factor = vd.Vector([a00, a10, a11, a20, a21, a22])
                for k in vd.static(range(6)):
                    vd.scatter(mass, (y, k), inertia[k])
                    vd.scatter(inverse, (y, k), factor[k])
                dofs[y] = 6
            else:
                dofs[y] = 3


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def respond_bodies(
    colliders: ColliderRows,
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each body's solved change of velocity, added to its colliders' velocities for the next substep and to its
    row, whose center moves to where the substep ends."""
    g = gid[0]
    if g < count:
        h = settings[SET_STEP]
        row = bodies[g]
        center = row[BODY_CENTER : BODY_CENTER + 3] + h * (
            row[BODY_LINEAR : BODY_LINEAR + 3]
            + row[BODY_PUSHED : BODY_PUSHED + 3]
        )
        change = body.change[g]
        spin = change[0:3]
        push = change[3:6]
        for k in vd.static(range(3)):
            bodies[g, BODY_CENTER + k] = center[k]
            bodies[g, BODY_TURNED + k] = row[BODY_TURNED + k] + spin[k]
            bodies[g, BODY_PUSHED + k] = row[BODY_PUSHED + k] + push[k]
        for m in range(offsets[g], offsets[g + 1]):
            c = members[m]
            origin = vd.Vector(
                [
                    colliders.spans[c, SPAN_END + 9],
                    colliders.spans[c, SPAN_END + 10],
                    colliders.spans[c, SPAN_END + 11],
                ]
            )
            linear = push + vd.cross(spin, origin - center)
            for k in vd.static(range(3)):
                vd.scatter(
                    colliders.motion,
                    (c, POSE_LINEAR + k),
                    colliders.motion[c, POSE_LINEAR + k] + linear[k],
                )
                vd.scatter(
                    colliders.motion,
                    (c, POSE_ANGULAR + k),
                    colliders.motion[c, POSE_ANGULAR + k] + spin[k],
                )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def solve_reset(
    solve: ContactSolve,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    if local[0] == 0:
        vd.scatter(solve.state, SOLVE_DONE, REAL(0.0))
        vd.scatter(solve.state, SOLVE_ITERATIONS, REAL(0.0))


@vd.func
def node_sum(counts, partials, lane):
    """A lane's share of the active blocks' partial sums (`blocks.counts`, `node.partials`), before the tree."""
    total = partials[0] * 0.0
    b = lane
    while b < counts[1]:
        total = total + partials[b]
        b += GRID_LANES
    return total


@vd.func
def converged_sums(sums, settings):
    scale = vd.max(vd.sqrt(sums[1]), vd.sqrt(sums[2]))
    return (
        vd.sqrt(sums[0])
        <= settings[SET_ABSOLUTE_TOLERANCE]
        + settings[SET_RELATIVE_TOLERANCE] * scale
    )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def newton_reduce(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    system: SystemSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
    system_count: vd.u32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The convergence test `|D g| <= abs + rel max(|D M v|, |D J^T gamma|)` with `D = M^-1/2` (Castro et al.
    2022) over the nodes and the systems together and over each system alone, since a light system's residual is
    lost in a bed's momentum scale."""
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    total = node.partials[0] * 0.0
    if not done:
        total = node_sum(blocks.counts, node.partials, lane)
    partial[lane] = total
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0 and not done:
        sums = partial[0]
        converged = True
        for y in range(vd.i32(system_count)):
            own = system.sums[y]
            sums = sums + own
            if not converged_sums(own, settings):
                converged = False
        if converged and converged_sums(sums, settings):
            vd.scatter(solve.state, SOLVE_DONE, REAL(1.0))
        else:
            iterations = solve.state[SOLVE_ITERATIONS] + 1.0
            vd.scatter(solve.state, SOLVE_ITERATIONS, iterations)
            vd.scatter(
                stats,
                STAT_ITERATIONS,
                vd.max(stats[STAT_ITERATIONS], vd.u32(iterations)),
            )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def cg_reduce(
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    system: SystemSolve,
    system_count: vd.u32,
    mode: vd.u32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A conjugate gradients' dot product over the nodes' and systems' first sums: `p . H p` for `CG_CURVE`,
    else `r . z` with `beta` its ratio to the last (zero for `CG_FIRST`)."""
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    done = solve.state[SOLVE_DONE] != 0.0
    total = node.partials[0] * 0.0
    if not done:
        total = node_sum(blocks.counts, node.partials, lane)
    partial[lane] = total
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0 and not done:
        value = partial[0][0]
        for y in range(vd.i32(system_count)):
            value = value + system.sums[y, 0]
        if mode == vd.u32(CG_CURVE):
            vd.scatter(solve.state, SOLVE_CURVE, value)
        else:
            beta = value * 0.0
            if mode == vd.u32(CG_NEXT) and solve.state[SOLVE_RHO] > 0.0:
                beta = value / solve.state[SOLVE_RHO]
            vd.scatter(solve.state, SOLVE_BETA, beta)
            vd.scatter(solve.state, SOLVE_RHO, value)


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_changes(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    contacts: PointContacts,
    solve: ContactSolve,
    node: NodeSolve,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each cone's velocity change along the nodes' and bodies' direction, in its frame, and the workgroup's share
    of the slope `-sum gamma . dv_c`."""
    q = gid[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, 2))
    h = settings[SET_STEP]
    slope = h * 0.0
    if q < solve.total[0] and solve.state[SOLVE_DONE] == 0.0:
        p = solve.points[q]
        origin, spacing = grid_frame(settings)
        sx, sy, sz, f = base_node(x[p], origin, spacing)
        change = blended_velocity(
            blocks, node.direction, blocks.point_block[p], sx, sy, sz, f
        )
        for s in vd.static(range(CONTACT_SLOTS)):
            if vd.u32(s) < contacts.counts[p]:
                record = contacts.records[p, s]
                normal, first, second = cone_frame(record)
                relative = change - body_motion(
                    record, x[p], bodies, body, body.direction
                )
                dv = vd.Vector(
                    [
                        vd.dot(normal, relative),
                        vd.dot(first, relative),
                        vd.dot(second, relative),
                    ]
                )
                for k in vd.static(range(3)):
                    solve.change[q, s, k] = dv[k]
                    slope = slope - solve.cone[q, s, k] * dv[k]
    partial[lane] = vd.Vector([slope, h * 0.0])
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        solve.partials[group[0]] = partial[0]


@vd.func
def contact_sum(total, partials, lane):
    """A lane's share of the contact workgroups' partial sums (`solve.total`, `solve.partials`), before the tree."""
    groups = (total[0] + vd.u32(GRID_LANES - 1)) // vd.u32(GRID_LANES)
    value = partials[0] * 0.0
    b = lane
    while b < groups:
        value = value + partials[b]
        b += GRID_LANES
    return value


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def line_search(
    active_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contacts: PointContacts,
    state: vd.TensorView[REAL, (SOLVE_FIELDS,), vd.read_write],
    total: vd.TensorView[vd.u32, (1,), vd.read],
    points: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    partials: vd.TensorView[REAL, (vd.dyn, 2), vd.read],
    velocities: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read],
    changes: vd.TensorView[REAL, (vd.dyn, CONTACT_SLOTS, 3), vd.read],
    node_partials: vd.TensorView[REAL, (vd.dyn, NODE_PARTIALS), vd.read],
    system_sums: vd.TensorView[REAL, (vd.dyn, NODE_PARTIALS), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    system_count: vd.u32,
    iterations: vd.u32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The exact line search along the direction: its start from the momentum terms (`node_search_sums`,
    `system_search_sums`) and the cones' slope (`contact_changes`), ending the solve once the direction vanishes,
    then `iterations` iterations on the cones' first and second derivatives at the trial step. One workgroup; the
    lanes stride the contact points and reduce in a fixed tree, and lane 0 keeps the search's state in workgroup
    storage (trial, searching, step, low, high, attempt, linear, quadratic, slope), since the device state it
    writes is not visible to the workgroup until the next kernel.

    It takes `ContactSolve`'s, `NodeSolve`'s and `SystemSolve`'s fields it reads, not the groups: every view of a
    group is a kernel parameter, and with the groups the kernel's exceeded the 4352 bytes CUDA accepts below
    sm_70."""
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, NODE_PARTIALS))
    shared = vd.workgroup_storage(REAL, shape=(1, 9))
    h = settings[SET_STEP]
    zero = h * 0.0
    done = state[SOLVE_DONE] != 0.0
    start = vd.Vector([zero, zero, zero, zero, zero])
    if not done:
        slope = contact_sum(total, partials, lane)
        start = node_sum(active_counts, node_partials, lane) + vd.Vector(
            [slope[0], zero, zero, zero, zero]
        )
    partial[lane] = start
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        sums = partial[0]
        for y in range(vd.i32(system_count)):
            sums = sums + system_sums[y]
        live = zero
        if not done:
            if sums[4] <= 0.0:
                vd.scatter(state, SOLVE_DONE, REAL(1.0))
            else:
                live = REAL(1.0)
        top = REAL(SEARCH_MAX_STEP)
        shared[0] = vd.Vector(
            [
                top,
                live,
                top,
                zero,
                top,
                zero,
                sums[3],
                sums[4],
                sums[3] + sums[0],
            ]
        )
    vd.workgroup_barrier()
    for _ in range(vd.i32(iterations)):
        search = shared[0]
        alpha = search[0]
        first_sum = zero
        second_sum = zero
        if search[1] != 0.0:
            q = lane
            while q < total[0]:
                p = points[q]
                delassus = contacts.delassus[p]
                for s in vd.static(range(CONTACT_SLOTS)):
                    if vd.u32(s) < contacts.counts[p]:
                        record = contacts.records[p, s]
                        velocity = vd.Vector(
                            [
                                velocities[q, s, 0],
                                velocities[q, s, 1],
                                velocities[q, s, 2],
                            ]
                        )
                        dv = vd.Vector(
                            [
                                changes[q, s, 0],
                                changes[q, s, 1],
                                changes[q, s, 2],
                            ]
                        )
                        impulse, g = slot_cone(
                            record, delassus, velocity + alpha * dv, h
                        )
                        for i in vd.static(range(3)):
                            first_sum = first_sum - impulse[i] * dv[i]
                            for j in vd.static(range(3)):
                                second_sum = (
                                    second_sum + dv[i] * g[i, j] * dv[j]
                                )
                q += GRID_LANES
        partial[lane] = vd.Vector([first_sum, second_sum, zero, zero, zero])
        vd.workgroup_barrier()
        for level in vd.static(range(REDUCE_LEVELS)):
            width = vd.u32((GRID_LANES // 2) >> level)
            if lane < width:
                partial[lane] = partial[lane] + partial[lane + width]
            vd.workgroup_barrier()
        if lane == 0:
            advanced = search
            if search[1] != 0.0:
                first = search[6] + alpha * search[7] + partial[0][0]
                second = search[7] + partial[0][1]
                attempt = vd.i32(search[5])
                trial, step, low, high, searching = search_advance(
                    attempt,
                    first,
                    second,
                    search[8],
                    settings[SET_SEARCH_TOLERANCE],
                    alpha,
                    search[2],
                    search[3],
                    search[4],
                )
                going = zero
                if searching:
                    going = REAL(1.0)
                advanced = vd.Vector(
                    [
                        trial,
                        going,
                        step,
                        low,
                        high,
                        REAL(attempt + 1),
                        search[6],
                        search[7],
                        search[8],
                    ]
                )
            shared[0] = advanced
        vd.workgroup_barrier()
    if lane == 0 and not done:
        search = shared[0]
        vd.scatter(state, SOLVE_TRIAL, search[0])
        vd.scatter(state, SOLVE_SEARCHING, search[1])
        vd.scatter(state, SOLVE_STEP, search[2])
        vd.scatter(state, SOLVE_LOW, search[3])
        vd.scatter(state, SOLVE_HIGH, search[4])
        vd.scatter(state, SOLVE_ATTEMPT, search[5])
        vd.scatter(state, SOLVE_LINEAR, search[6])
        vd.scatter(state, SOLVE_QUADRATIC, search[7])
        vd.scatter(state, SOLVE_SLOPE, search[8])


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_update(
    blocks: GridBlocks,
    nodes: GridNodes,
    solve: ContactSolve,
    node: NodeSolve,
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    if group[0] < blocks.counts[1] and solve.state[SOLVE_DONE] == 0.0:
        g = gid[0]
        nodes.v[g] = nodes.v[g] + solve.state[SOLVE_STEP] * node.direction[g]


@vd.func
def node_points(x, blocks, solve, settings, a, lane):
    """Over the contact points of the 27 cells whose kernels reach active block `a`'s node `lane`: their weights'
    sum and `sum w gamma` of their impulses at the current solution."""
    origin, spacing = grid_frame(settings)
    bx, by, bz = key_block(blocks.active[a])
    lx, ly, lz = lane_node(vd.i32(lane))
    nx = 4 * bx + lx
    ny = 4 * by + ly
    nz = 4 * bz + lz
    zero = spacing * 0.0
    weight = zero
    pushed = vd.Vector([zero, zero, zero])
    for oz in vd.static(range(3)):
        for oy in vd.static(range(3)):
            for ox in vd.static(range(3)):
                cx = nx - ox
                cy = ny - oy
                cz = nz - oz
                t = (
                    (bx - (cx >> 2))
                    + 2 * (by - (cy >> 2))
                    + 4 * (bz - (cz >> 2))
                )
                k = blocks.sources[a, t]
                if k >= 0:
                    cell = (cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)
                    corner = vd.Vector(
                        [
                            REAL(cx - NODE_SHIFT),
                            REAL(cy - NODE_SHIFT),
                            REAL(cz - NODE_SHIFT),
                        ]
                    )
                    for q in range(
                        vd.i32(solve.cells[k, cell]),
                        vd.i32(solve.cells[k, cell + 1]),
                    ):
                        p = solve.points[q]
                        f = (x[p] - origin) / spacing - corner
                        w = (
                            spline_weight(f[0], ox)
                            * spline_weight(f[1], oy)
                            * spline_weight(f[2], oz)
                        )
                        weight = weight + w
                        pushed = pushed + w * solve.impulse[q]
    return weight, pushed


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_balance(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    nodes: GridNodes,
    solve: ContactSolve,
    node: NodeSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's residual at the solution `m (v - v*) - sum w gamma`, the momentum it took that its contact
    points' cones do not account for, per unit of their weights, in `node.residual`. A node no contact point reaches
    keeps its free velocity, so its residual is zero."""
    a = group[0]
    if a < blocks.counts[1]:
        weight, pushed = node_points(x, blocks, solve, settings, a, local[0])
        g = gid[0]
        m = nodes.mass[g]
        share = pushed * 0.0
        if m > 0.0 and weight > 0.0:
            share = (m * (nodes.v[g] - nodes.free[g]) - pushed) / weight
        node.residual[g] = share


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def point_balance(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    blocks: GridBlocks,
    solve: ContactSolve,
    node: NodeSolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    launch: vd.TensorView[vd.u32, (3,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each contact point's share `sum w r` of its nodes' residuals (`node_balance`) in `solve.product`. Over the
    points the shares sum to the nodes' residuals, so with the cones' impulses they sum to the momentum the
    contacts gave the material whether or not the solve converged."""
    q = gid[0]
    if q < solve.total[0]:
        p = solve.points[q]
        origin, spacing = grid_frame(settings)
        sx, sy, sz, f = base_node(x[p], origin, spacing)
        solve.product[q] = blended_velocity(
            blocks, node.residual, blocks.point_block[p], sx, sy, sz, f
        )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def contact_reactions(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    contacts: PointContacts,
    solve: ContactSolve,
    spans: vd.TensorView[REAL, (vd.dyn, 24), vd.read],
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider's impulse over the substep from its contacts, added to `reactions`: the torque about its
    origin where the substep ends, then the force, in world axes. A slot's impulse is its cone's and its share of
    the point's balance (`point_balance`) by the norms of the point's cones, evenly if all vanish, so the colliders
    take the momentum the material took. A workgroup per collider; the lanes' sums over the contact points in
    sorted order reduce in a fixed tree."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(GRID_LANES, 6))
    source = REAL(c)
    origin = vd.Vector([spans[c, 12 + 9], spans[c, 12 + 10], spans[c, 12 + 11]])
    torque = origin * 0.0
    force = origin * 0.0
    q = lane
    while q < solve.total[0]:
        p = solve.points[q]
        count = contacts.counts[p]
        norms = force[0] * 0.0
        for s in vd.static(range(CONTACT_SLOTS)):
            if vd.u32(s) < count:
                cone = vd.Vector(
                    [
                        solve.cone[q, s, 0],
                        solve.cone[q, s, 1],
                        solve.cone[q, s, 2],
                    ]
                )
                norms = norms + vd.sqrt(vd.dot(cone, cone))
        balance = solve.product[q]
        for s in vd.static(range(CONTACT_SLOTS)):
            if vd.u32(s) < count:
                record = contacts.records[p, s]
                if (
                    record[SLOT_COLLIDER] > source - 0.5
                    and record[SLOT_COLLIDER] < source + 0.5
                ):
                    normal, first, second = cone_frame(record)
                    cone = vd.Vector(
                        [
                            solve.cone[q, s, 0],
                            solve.cone[q, s, 1],
                            solve.cone[q, s, 2],
                        ]
                    )
                    share = 1.0 / REAL(count)
                    if norms > 0.0:
                        share = vd.sqrt(vd.dot(cone, cone)) / norms
                    push = -(
                        cone[0] * normal
                        + cone[1] * first
                        + cone[2] * second
                        + share * balance
                    )
                    force = force + push
                    torque = torque + vd.cross(x[p] - origin, push)
        q += GRID_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = vd.u32((GRID_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = partial[0]
        for k in vd.static(range(6)):
            reactions[c, k] = reactions[c, k] + total[k]


class ContactSolver(vd.Module):
    """The substep's contacts and their solve on the grid's node velocities and the `systems` responding systems'
    changes of velocity, which move their `frames` frames: `newton` iterations, ending early once converged, each a
    direction from `conjugate` preconditioned conjugate gradients iterations and `search` line search iterations
    along it, then the cones at the solution, the colliders' impulses from them and the systems' response."""

    def __init__(
        self,
        real,
        points: int,
        capacity: int,
        colliders: int,
        frames: int,
        systems: int,
        newton: int,
        conjugate: int,
        search: int,
    ) -> None:
        super().__init__()
        self.real = real
        self.points = points
        self.capacity = capacity
        self.colliders = colliders
        self.frames = frames
        self.systems = systems
        self.frame_grid = (max(-(-frames // GRID_LANES), 1), 1, 1)
        self.frame_groups = (max(frames, 1), 1, 1)
        self.system_grid = (max(-(-systems // GRID_LANES), 1), 1, 1)
        self.newton = newton
        self.conjugate = max(conjugate, 1)
        self.precondition = Precondition(real, frames, systems)
        self.search = search
        self.real_specializations = {REAL: real}
        self.cone_specializations = {REAL: real, CONE_SIZE: 3}
        self.point_grid = (-(-points // GRID_LANES), 1, 1)
        self.reaction_grid = (max(colliders, 1), 1, 1)
        self.heads = lib.Compact(points)
        self.contact_groups = lib.WorkgroupCounts(GRID_LANES, points)
        self.block_groups = lib.WorkgroupCounts(GRID_LANES, capacity)

    def forward(
        self,
        x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
        model: ContinuumModel,
        blocks: GridBlocks,
        nodes: GridNodes,
        colliders: ColliderRows,
        normals: ColliderNormals,
        friction: vd.TensorView[REAL, (vd.dyn,), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        contacts: PointContacts,
        solve: ContactSolve,
        node: NodeSolve,
        node_groups: vd.TensorView[vd.u32, (3,), vd.read],
        occupied_count: vd.TensorView[vd.u32, (1,), vd.read],
        stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        body: BodySolve,
        system: SystemSolve,
    ) -> None:
        real = self.real_specializations
        cones = self.cone_specializations
        count = np.uint32(self.points)
        point_grid = self.point_grid
        detect_points(
            x,
            blocks,
            nodes,
            colliders,
            normals,
            friction,
            settings,
            contacts,
            model,
            count,
            np.uint32(self.colliders),
            grid=point_grid,
            specializations=real,
        )
        flags = vd.storage.zeros(dtype=vd.u32, shape=(self.points,))
        contact_flags(
            blocks.order, contacts.counts, flags, count, grid=point_grid
        )
        total = self.heads(flags, solve.slots)
        copy_total(total, solve, grid=(1, 1, 1), specializations=real)
        cell_groups = self.block_groups(occupied_count)
        contact_cells(
            blocks,
            solve,
            stats,
            cell_groups,
            grid=cell_groups,
            specializations=real,
        )
        groups = self.contact_groups(total)
        contact_points(
            blocks.order, solve, groups, grid=groups, specializations=real
        )
        solve_reset(solve, grid=(1, 1, 1), specializations=real)
        frame_count = np.uint32(self.frames)
        system_count = np.uint32(self.systems)
        if self.systems:
            system_reset(
                body,
                system,
                system_count,
                grid=self.system_grid,
                specializations=real,
            )
        first = np.uint32(0)
        for _ in range(self.newton):
            contact_terms(
                x,
                blocks,
                nodes,
                contacts,
                solve,
                bodies,
                body,
                settings,
                groups,
                first,
                grid=groups,
                specializations=cones,
            )
            node_newton(
                x,
                blocks,
                nodes,
                solve,
                node,
                settings,
                node_groups,
                grid=node_groups,
                specializations=real,
            )
            if self.systems:
                body_shares(
                    x,
                    contacts,
                    solve,
                    bodies,
                    body,
                    settings,
                    grid=self.reaction_grid,
                    specializations=real,
                )
                frame_hessian(
                    blocks,
                    solve,
                    node,
                    bodies,
                    body,
                    body_offsets,
                    body_members,
                    settings,
                    grid=self.frame_groups,
                    specializations=real,
                )
                system_newton(
                    body,
                    system,
                    solve,
                    system_count,
                    grid=self.system_grid,
                    specializations=real,
                )
            newton_reduce(
                blocks,
                solve,
                node,
                system,
                settings,
                stats,
                system_count,
                grid=(1, 1, 1),
                specializations=real,
            )
            for k in range(self.conjugate):
                mode = np.uint32(CG_NEXT if k else CG_FIRST)
                opening = np.uint32(0 if k else 1)
                self.precondition(
                    blocks,
                    solve,
                    node,
                    bodies,
                    body,
                    system,
                    settings,
                    node_groups,
                    opening,
                )
                cg_reduce(
                    blocks,
                    solve,
                    node,
                    system,
                    system_count,
                    mode,
                    grid=(1, 1, 1),
                    specializations=real,
                )
                contact_product(
                    x,
                    blocks,
                    contacts,
                    solve,
                    node,
                    bodies,
                    body,
                    settings,
                    groups,
                    grid=groups,
                    specializations=real,
                )
                if self.systems:
                    body_product(
                        x,
                        contacts,
                        solve,
                        bodies,
                        body,
                        settings,
                        grid=self.reaction_grid,
                        specializations=real,
                    )
                    system_product(
                        body,
                        system,
                        solve,
                        body_offsets,
                        body_members,
                        system_count,
                        grid=self.system_grid,
                        specializations=real,
                    )
                node_product(
                    x,
                    blocks,
                    nodes,
                    solve,
                    node,
                    settings,
                    node_groups,
                    grid=node_groups,
                    specializations=real,
                )
                curve = np.uint32(CG_CURVE)
                cg_reduce(
                    blocks,
                    solve,
                    node,
                    system,
                    system_count,
                    curve,
                    grid=(1, 1, 1),
                    specializations=real,
                )
            node_search_sums(
                blocks,
                nodes,
                solve,
                node,
                settings,
                node_groups,
                grid=node_groups,
                specializations=real,
            )
            if self.systems:
                system_search_sums(
                    body,
                    system,
                    solve,
                    system_count,
                    grid=self.system_grid,
                    specializations=real,
                )
            contact_changes(
                x,
                blocks,
                contacts,
                solve,
                node,
                bodies,
                body,
                settings,
                groups,
                grid=groups,
                specializations=real,
            )
            line_search(
                blocks.counts,
                contacts,
                solve.state,
                solve.total,
                solve.points,
                solve.partials,
                solve.velocity,
                solve.change,
                node.partials,
                system.sums,
                settings,
                system_count,
                np.uint32(self.search),
                grid=(1, 1, 1),
                specializations=cones,
            )
            node_update(
                blocks,
                nodes,
                solve,
                node,
                node_groups,
                grid=node_groups,
                specializations=real,
            )
            if self.systems:
                system_update(
                    body,
                    system,
                    solve,
                    system_count,
                    grid=self.system_grid,
                    specializations=real,
                )
        last = np.uint32(1)
        contact_terms(
            x,
            blocks,
            nodes,
            contacts,
            solve,
            bodies,
            body,
            settings,
            groups,
            last,
            grid=groups,
            specializations=cones,
        )
        if self.colliders:
            node_balance(
                x,
                blocks,
                nodes,
                solve,
                node,
                settings,
                node_groups,
                grid=node_groups,
                specializations=real,
            )
            point_balance(
                x,
                blocks,
                solve,
                node,
                settings,
                groups,
                grid=groups,
                specializations=real,
            )
            contact_reactions(
                x,
                contacts,
                solve,
                colliders.spans,
                reactions,
                grid=self.reaction_grid,
                specializations=real,
            )
        if self.systems:
            respond_bodies(
                colliders,
                body_offsets,
                body_members,
                bodies,
                body,
                settings,
                frame_count,
                grid=self.frame_grid,
                specializations=real,
            )
            system_take(
                system,
                settings,
                system_count,
                grid=self.system_grid,
                specializations=real,
            )


class Precondition(vd.Module):
    """`z = P r` on `system_newton`'s preconditioner over `frames` frames of `systems` systems, and `r . z` in the
    nodes' and systems' first sums."""

    def __init__(self, real, frames: int, systems: int) -> None:
        super().__init__()
        self.real_specializations = {REAL: real}
        self.systems = systems
        self.frame_groups = (max(frames, 1), 1, 1)
        self.system_grid = (max(-(-systems // GRID_LANES), 1), 1, 1)

    def forward(
        self,
        blocks: GridBlocks,
        solve: ContactSolve,
        node: NodeSolve,
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        body: BodySolve,
        system: SystemSolve,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        node_groups: vd.TensorView[vd.u32, (3,), vd.read],
        first: vd.u32,
    ) -> None:
        """After the last iteration's step unless `first`."""
        real = self.real_specializations
        node_precondition(
            blocks,
            solve,
            node,
            node_groups,
            first,
            grid=node_groups,
            specializations=real,
        )
        if self.systems:
            frame_coupling(
                blocks,
                solve,
                node,
                bodies,
                body,
                settings,
                grid=self.frame_groups,
                specializations=real,
            )
            system_precondition(
                body,
                system,
                solve,
                np.uint32(self.systems),
                first,
                grid=self.system_grid,
                specializations=real,
            )
        node_follow(
            blocks,
            solve,
            node,
            bodies,
            body,
            settings,
            node_groups,
            grid=node_groups,
            specializations=real,
        )


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def copy_total(
    total: vd.TensorView[vd.u32, (1,), vd.read],
    solve: ContactSolve,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    if local[0] == 0:
        vd.scatter(solve.total, 0, total[0])
