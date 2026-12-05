"""Vertex Block Descent (Chen et al., SIGGRAPH 2024), the block descent solver family (architecture.md 7.2), over
the particle DoF kind (`particles.py`) and the element kinds of `elements.py`, on the pooled deformables of every
world (`deformable_pool.py`).

A substep predicts, runs a fixed number of iterations, each one Gauss-Seidel sweep over the colors with one
invocation per vertex of the color in every world, then takes velocities from the positions. A vertex lowers its
local incremental potential `m / (2 h^2) |x - y|^2` plus its elements' energies and its contacts'
(`deformable_contact.py`) with one backtracked Newton step on its own 3x3 system, kept within its displacement
bound, so every sweep lowers the substep's potential and nothing passes through a collider. A color's vertices share
no element, so they step independently and every sum is a gather over the vertex's element list, with no float
atomics.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated

import numpy as np
import vernon_dsl as vd

from .deformable_contact import (
    ATTACH_FIELDS,
    ATTACHMENT,
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BODY_PUSHED,
    BODY_TURNED,
    BOUND,
    BOUND_CARRIER,
    BOUND_CONTACTS,
    BOUND_FIELDS,
    BOUND_SELF,
    BOUND_SHARE,
    BOUND_SHIFT,
    CONTACT_A,
    CONTACT_B,
    CONTACT_COLLIDER,
    CONTACT_KIND,
    CONTACT_LANES,
    CONTACT_VELOCITY,
    FEATURE_EDGE,
    FEATURE_FACE,
    FEATURE_POINT,
    NO_COLLIDERS,
    POSE_ANGULAR,
    POSE_LINEAR,
    REACTION_LANES,
    REACTION_LEVELS,
    SPAN_END,
    SPAN_FIELDS,
    Carriers,
    ColliderCapacity,
    ColliderRows,
    VertexContacts,
    advance_colliders,
    bounded_step,
    carry_particles,
    detect_contacts,
    detect_surface_contacts,
    displacement,
    end_frame,
    friction_change,
    friction_terms,
    ignored,
    normal_force,
    offset_change,
    offset_terms,
    span_colliders,
    start_frame,
    to_local,
    to_world,
    write_attachments,
)
from .elements import (
    HINGE_DAMPING,
    HINGE_FIELDS,
    ROD_DAMPING,
    ROD_FIELDS,
    SPRING_DAMPING,
    SPRING_FIELDS,
    TET_DAMPING,
    TET_FIELDS,
    TRI_DAMPING,
    TRIANGLE_FIELDS,
    hinge_change,
    hinge_terms,
    rod_change,
    rod_terms,
    scaled_identity,
    spring_change,
    spring_terms,
    tet_change,
    tet_terms,
    triangle_change,
    triangle_terms,
)
from .particles import (
    PARTICLE_LANES,
    PARTICLE_SETTINGS,
    SET_CHEBYSHEV,
    SET_CONTACT_QUERY,
    SET_CONTACT_RADIUS,
    SET_CONTACT_STIFFNESS,
    SET_FRICTION,
    SET_FRICTION_SPEED,
    SET_STEP,
    WORLD_CONTACT,
    WORLD_FIELDS,
    ParticleModel,
    ParticleState,
    fixed,
    integrate_particles,
    predict_particles,
)
from .self_contact import (
    SurfaceRows,
    attachment_pull,
    detect_self_surfaces,
    detect_self_vertices,
    refit_surface,
    surface_pair_shift,
    vertex_contact_change,
    vertex_contact_terms,
    vertex_pair_shift,
)
from .spatial import (
    BODY_DOFS,
    REAL,
    add_frame_hessian,
    axis_angle_matrix,
    factor_system,
    packed,
    solve_system,
)

# The solve element kinds, in the order of each vertex's entries (`VertexElements`) and of a deformable's solve rows.
SPRINGS = "springs"
TRIANGLES = "triangles"
HINGES = "hinges"
TETS = "tets"
RODS = "rods"

VBD_LANES = 64
# Lanes per vertex in the solve, a power of two up to `VBD_LANES` (`solve_team`). A lane walks its vertex's
# elements in a chain of dependent loads, so on a GPU a color of a few hundred vertices waits on memory unless a
# vertex's elements spread over lanes.
TEAM = vd.specialization("VBD_TEAM", vd.i32)
GPU_TEAM = 16
# A team of one solves with `solve_color_alone`, whose workgroups are this small so that a color of a few dozen
# vertices still spreads over the CPU's workers.
LONE_LANES = 8
# A lane's sums in the solve's workgroup storage: the force and the Hessian's upper triangle.
TERMS = 9
TEAM_SUMS = 576
assert TEAM_SUMS == VBD_LANES * TERMS
# A vertex skips its step when its system's determinant is below this share of the cube of its mean diagonal.
SINGULAR = 1e-12
LINE_SEARCH_STEPS = 8


# The element kinds share one vertex table and one record table, in `SOLVE_KINDS` order, so the solve binds 15
# storage buffers, within OpenGL's portable 16; a pair of tables per kind took 25. The surface faces and edges that
# collide with colliders follow as rows of corners only.
SOLVE_KINDS = (SPRINGS, TRIANGLES, HINGES, TETS, RODS)
SURFACE_FACES = "surface faces"
SURFACE_EDGES = "surface edges"
ROW_KINDS = (*SOLVE_KINDS, SURFACE_FACES, SURFACE_EDGES)
FACE_COLUMN = ROW_KINDS.index(SURFACE_FACES)
ELEMENT_CORNERS = 4
ENTRY_FIELDS = 2 + ELEMENT_CORNERS
RECORD_FIELDS = 13
assert RECORD_FIELDS == max(
    SPRING_FIELDS, TRIANGLE_FIELDS, HINGE_FIELDS, TET_FIELDS, ROD_FIELDS
)
KIND_OFFSETS = 8
assert KIND_OFFSETS == len(ROW_KINDS) + 1

# A responding frame's step in the sweeps (`solve_systems`): its turn and shift from where its colliders' motion
# takes it at the substep's end, the last pass's turn and shift about `STEP_FROM`, its center where the steps take
# it, the center before the last pass, the room its colliders' points may move, `BOUND_SHARE` of the nearest
# contact's distance at the substep's start (`warm_systems`), and the farthest corner of its
# colliders' root boxes from its center.
STEP_TURN = 0
STEP_SHIFT = 3
STEP_LAST_TURN = 6
STEP_LAST_SHIFT = 9
STEP_PIVOT = 12
STEP_FROM = 15
STEP_ROOM = 18
STEP_REACH = 19
STEP_FIELDS = 20
# A collider slot's share of its frame's terms at its contacts and carried particles: the gradient over (turn,
# shift) about the frame's pivot, the Gauss-Newton Hessian's packed lower triangle, and the nearest contact's
# distance at the substep's start.
TERM_GRADIENT = 0
TERM_HESSIAN = BODY_DOFS
TERM_GAP = BODY_DOFS + BODY_DOFS * (BODY_DOFS + 1) // 2
TERM_FIELDS = TERM_GAP + 1


@vd.params
class BodyRows:
    """The responding frames' steps (`STEP_*`), and each slot's terms (`TERM_*`) and frame (-1 for none)."""

    steps: vd.TensorView[REAL, (vd.dyn, STEP_FIELDS), vd.read_write]
    terms: vd.TensorView[REAL, (vd.dyn, TERM_FIELDS), vd.read_write]
    slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class SystemRows:
    """The responding systems, a free body's or an articulation's, each the unknowns of one block in the sweeps
    (`solve_systems`). Per system its dofs, its frames (rows of `bodies`) in `offsets` and `members`, its free
    frame's row's mark (-1 for an articulation or an empty system), its inertia `A` and `L^-1` for `A = L L^T`
    (packed lower triangles, entry (i, j <= i) at i (i + 1) / 2 + j; a free system's from its frame's row
    (`deformable_contact.free_systems`), an articulation's its loader's (`coupling.load_articulations`)), its
    dofs' displacement over the substep from its frames' given motion, the block's Hessian factored in place and
    its gradient then step, the change of velocity it took over the step's substeps and the displacement that moved
    it by, and the last substep's displacement it starts the next from (`warm_systems`); per frame the Jacobian
    from its system's dofs to its spin and the push of its center."""

    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    free: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read_write]
    change: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    hessian: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    solution: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    warm: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]


@vd.params
class ElementRows:
    """Every element's vertices (unused corners 0) and record (unused fields 0), each kind's a range of rows."""

    vertices: vd.TensorView[vd.i32, (vd.dyn, ELEMENT_CORNERS), vd.read_write]
    records: vd.TensorView[REAL, (vd.dyn, RECORD_FIELDS), vd.read_write]


@vd.params
class VertexElements:
    """A CSR over particles of (row, corner, the row's vertices) entries, each vertex's grouped by kind: vertex `i`'s
    entries of the `k`-th of `ROW_KINDS` are `entries[offsets[i, k]:offsets[i, k + 1]]`. An entry repeats its row's
    vertices so that the solve reads the corners' positions with the entry rather than after it."""

    offsets: vd.TensorView[vd.i32, (vd.dyn, KIND_OFFSETS), vd.read_write]
    entries: vd.TensorView[vd.i32, (vd.dyn, ENTRY_FIELDS), vd.read_write]


@vd.params
class ColorRows:
    """The particles of every world sorted by color (`deformable_pool.sort_buckets`): color `c`'s are
    `vertices[offsets[c]:offsets[c + 1]]`, ascending. A row no deformable holds has no color and is not listed."""

    vertices: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.func
def entry_of(adjacency, e):
    """Entry `e`'s element row, the vertex's corner in it and the row's vertices."""
    entry = adjacency.entries[e]
    return (
        entry[0],
        entry[1],
        vd.Vector([entry[2], entry[3], entry[4], entry[5]]),
    )


@vd.func
def corner(positions, v, i, p):
    """The position of corner vertex `v`, with the solved vertex `i` at `p`."""
    q = positions[v]
    if v == i:
        q = p
    return q


@vd.func
def element_item(positions, elements, adjacency, i, p, h, e):
    """The vertex `i`'s element entry `e`, with `i` at `p` and the other corners at `positions`: the force and block
    weighted by `1 + damping / h`, and the gradient weighted by `damping / h`."""
    row, own, corners = entry_of(adjacency, e)
    record = elements.records[row]
    x0 = corner(positions, corners[0], i, p)
    x1 = corner(positions, corners[1], i, p)
    zero = p[0] * 0.0
    g = p * 0.0
    block = scaled_identity(zero)
    damping = zero
    if e < adjacency.offsets[i, 1]:
        _term, g, block = spring_terms(x0, x1, record, own)
        damping = record[SPRING_DAMPING]
    elif e < adjacency.offsets[i, 2]:
        _term, g, block = triangle_terms(
            x0, x1, corner(positions, corners[2], i, p), record, own
        )
        damping = record[TRI_DAMPING]
    elif e < adjacency.offsets[i, 3]:
        x2 = corner(positions, corners[2], i, p)
        _term, g, block = hinge_terms(
            x0, x1, x2, corner(positions, corners[3], i, p), record, own
        )
        damping = record[HINGE_DAMPING]
    elif e < adjacency.offsets[i, 4]:
        x2 = corner(positions, corners[2], i, p)
        _term, g, block = tet_terms(
            x0, x1, x2, corner(positions, corners[3], i, p), record, own
        )
        damping = record[TET_DAMPING]
    else:
        _term, g, block = rod_terms(
            x0, x1, corner(positions, corners[2], i, p), record, own
        )
        damping = record[ROD_DAMPING]
    viscous = damping / h
    weight = 1.0 + viscous
    return -weight * g, weight * block, viscous * g


@vd.func
def element_change(positions, elements, adjacency, i, p, s, h, e):
    """The energy change of the vertex `i`'s element entry `e` as `i` moves from `p` by `s`, weighted by
    `1 + damping / h`."""
    row, own, corners = entry_of(adjacency, e)
    record = elements.records[row]
    x0 = corner(positions, corners[0], i, p)
    x1 = corner(positions, corners[1], i, p)
    change = p[0] * 0.0
    damping = change
    if e < adjacency.offsets[i, 1]:
        change = spring_change(x0, x1, record, own, s)
        damping = record[SPRING_DAMPING]
    elif e < adjacency.offsets[i, 2]:
        change = triangle_change(
            x0, x1, corner(positions, corners[2], i, p), record, own, s
        )
        damping = record[TRI_DAMPING]
    elif e < adjacency.offsets[i, 3]:
        x2 = corner(positions, corners[2], i, p)
        change = hinge_change(
            x0, x1, x2, corner(positions, corners[3], i, p), record, own, s
        )
        damping = record[HINGE_DAMPING]
    elif e < adjacency.offsets[i, 4]:
        x2 = corner(positions, corners[2], i, p)
        change = tet_change(
            x0, x1, x2, corner(positions, corners[3], i, p), record, own, s
        )
        damping = record[TET_DAMPING]
    else:
        change = rod_change(
            x0, x1, corner(positions, corners[2], i, p), record, own, s
        )
        damping = record[ROD_DAMPING]
    return (1.0 + damping / h) * change


@vd.func
def surface_item(
    positions, starts, adjacency, contacts, settings, i, p, shift, e
):
    """The contacts of the vertex `i`'s surface face or edge entry `e` at `p`, friction lagged at `p`: a contact
    point on a face or edge moves by its barycentric weight of the vertex's motion. Row `r`'s contacts are in
    contact row `r + shift`."""
    zero = p[0] * 0.0
    energy = zero
    force = p * 0.0
    hessian = scaled_identity(zero)
    row, own, corners = entry_of(adjacency, e)
    target = row + shift
    face = e < adjacency.offsets[i, FACE_COLUMN + 1]
    x0 = corner(positions, corners[0], i, p)
    x1 = corner(positions, corners[1], i, p)
    x2 = corner(positions, corners[2], i, p)
    m0 = x0 - starts[corners[0]]
    m1 = x1 - starts[corners[1]]
    m2 = x2 - starts[corners[2]]
    still = p * 0.0
    for c in range(vd.i32(contacts.bounds[target, BOUND_CONTACTS])):
        d, n, w, _delta, moved = surface_pair_shift(
            contacts.records[target, c],
            positions,
            starts,
            settings,
            x0,
            x1,
            x2,
            m0,
            m1,
            m2,
            face,
            own,
            still,
        )
        weight = w[0]
        if own == 1:
            weight = w[1]
        elif own == 2:
            weight = w[2]
        term, f, block = offset_terms(d, n, weight, settings)
        slip, slip_force, slip_block = friction_terms(
            normal_force(d, settings), n, moved, weight, settings
        )
        energy = energy + term + slip
        force = force + f + slip_force
        hessian = hessian + block + slip_block
    return energy, force, hessian


@vd.func
def surface_change(
    positions, starts, adjacency, contacts, settings, i, p, s, shift, e
):
    """The energy change of the contacts of the vertex `i`'s surface face or edge entry `e` (`surface_item`) as the
    vertex moves from `p` by `s`, friction lagged at `p`."""
    change = p[0] * 0.0
    row, own, corners = entry_of(adjacency, e)
    target = row + shift
    face = e < adjacency.offsets[i, FACE_COLUMN + 1]
    x0 = corner(positions, corners[0], i, p)
    x1 = corner(positions, corners[1], i, p)
    x2 = corner(positions, corners[2], i, p)
    m0 = x0 - starts[corners[0]]
    m1 = x1 - starts[corners[1]]
    m2 = x2 - starts[corners[2]]
    for c in range(vd.i32(contacts.bounds[target, BOUND_CONTACTS])):
        d, n, w, delta, moved = surface_pair_shift(
            contacts.records[target, c],
            positions,
            starts,
            settings,
            x0,
            x1,
            x2,
            m0,
            m1,
            m2,
            face,
            own,
            s,
        )
        weight = w[0]
        if own == 1:
            weight = w[1]
        elif own == 2:
            weight = w[2]
        change = (
            change
            + offset_change(d, delta, settings)
            + friction_change(
                normal_force(d, settings), n, moved, weight * s, settings
            )
        )
    return change


@vd.func
def item_count(adjacency, contacts, i):
    """The vertex `i`'s items: its element and surface entries, then its own contacts."""
    return (
        adjacency.offsets[i, KIND_OFFSETS - 1]
        - adjacency.offsets[i, 0]
        + vd.i32(contacts.bounds[i, BOUND_CONTACTS])
    )


@vd.func
def vertex_item(
    positions,
    starts,
    elements,
    adjacency,
    contacts,
    settings,
    i,
    p,
    start,
    h,
    shift,
    j,
):
    """Item `j` of the vertex `i` (`item_count`) at `p`, friction lagged at `p`: its force (the negative gradient)
    and PSD block. Damping weights an element's energy by `1 + kd/h`; the constant `(kd/h) dE(start)` of the
    damping potential `(1 + kd/h) E(p) - (kd/h) dE(start).p` is in the inertial target (`damp_targets`)."""
    force = p * 0.0
    hessian = scaled_identity(p[0] * 0.0)
    e = adjacency.offsets[i, 0] + j
    if e < adjacency.offsets[i, FACE_COLUMN]:
        force, hessian, _ = element_item(
            positions, elements, adjacency, i, p, h, e
        )
    elif e < adjacency.offsets[i, KIND_OFFSETS - 1]:
        _energy, force, hessian = surface_item(
            positions, starts, adjacency, contacts, settings, i, p, shift, e
        )
    else:
        _energy, force, hessian = vertex_contact_terms(
            contacts.records[i, e - adjacency.offsets[i, KIND_OFFSETS - 1]],
            positions,
            starts,
            settings,
            p,
            start,
        )
    return force, hessian


@vd.func
def vertex_change(
    positions,
    starts,
    elements,
    adjacency,
    contacts,
    settings,
    i,
    p,
    s,
    start,
    h,
    shift,
    j,
):
    """Item `j`'s energy change as the vertex `i` moves from `p` by `s`, friction lagged at `p`."""
    change = p[0] * 0.0
    e = adjacency.offsets[i, 0] + j
    if e < adjacency.offsets[i, FACE_COLUMN]:
        change = element_change(positions, elements, adjacency, i, p, s, h, e)
    elif e < adjacency.offsets[i, KIND_OFFSETS - 1]:
        change = surface_change(
            positions, starts, adjacency, contacts, settings, i, p, s, shift, e
        )
    else:
        change = vertex_contact_change(
            contacts.records[i, e - adjacency.offsets[i, KIND_OFFSETS - 1]],
            positions,
            starts,
            settings,
            p,
            s,
            start,
        )
    return change


@vd.func
def solve_inverse(m):
    """The inverse of the symmetric 3x3 `m` by cofactors, and whether its determinant clears `SINGULAR`."""
    c00 = m[1, 1] * m[2, 2] - m[1, 2] * m[1, 2]
    c01 = m[0, 2] * m[1, 2] - m[0, 1] * m[2, 2]
    c02 = m[0, 1] * m[1, 2] - m[0, 2] * m[1, 1]
    c11 = m[0, 0] * m[2, 2] - m[0, 2] * m[0, 2]
    c12 = m[0, 1] * m[0, 2] - m[0, 0] * m[1, 2]
    c22 = m[0, 0] * m[1, 1] - m[0, 1] * m[0, 1]
    determinant = m[0, 0] * c00 + m[0, 1] * c01 + m[0, 2] * c02
    mean = (m[0, 0] + m[1, 1] + m[2, 2]) / 3.0
    regular = determinant > SINGULAR * mean * mean * mean
    s = determinant * 0.0
    if regular:
        s = 1.0 / determinant
    inverse = vd.Matrix(
        [
            [s * c00, s * c01, s * c02],
            [s * c01, s * c11, s * c12],
            [s * c02, s * c12, s * c22],
        ]
    )
    return inverse, regular


@vd.func
def moves(x, step):
    """Whether `x + step` rounds to a position other than `x`."""
    moved = x + step
    return moved[0] != x[0] or moved[1] != x[1] or moved[2] != x[2]


@vd.func
def chebyshev_weight(rho, iteration):
    """The Chebyshev semi-iterative weight of sweep `iteration` (from 0) for spectral radius `rho` (Wang 2015)."""
    omega = rho * 0.0 + 1.0
    rr = rho * rho
    for n in range(1, iteration + 1):
        if n == 1:
            omega = 2.0 / (2.0 - rr)
        else:
            omega = 4.0 / (4.0 - rr * omega)
    return omega


@vd.func
def vertex_start(state, model, adjacency, contacts, colors, settings, color, k):
    """The `k`-th vertex `i` of color `color` (`ColorRows`): whether it steps, its position, its position where the
    substep started, its inertial target, its inertia `m / h^2` and its items (`item_count`)."""
    first = colors.offsets[color]
    live = k < colors.offsets[color + 1] - first
    i = 0
    if live:
        i = colors.vertices[first + k]
        live = not fixed(model, i)
    h = settings[SET_STEP]
    inertia = h * 0.0
    items = 0
    if live:
        inertia = 1.0 / (model.inverse_mass[i] * h * h)
        items = item_count(adjacency, contacts, i)
    return (
        live,
        i,
        state.x[i],
        state.previous[i],
        state.inertial[i],
        inertia,
        items,
    )


@vd.func
def vertex_sums(
    state,
    elements,
    adjacency,
    contacts,
    settings,
    i,
    x,
    start,
    h,
    shift,
    items,
    lane,
    stride,
):
    """The force and block of the vertex `i`'s every `stride`-th item from `lane` at `x`."""
    force = x * 0.0
    hessian = scaled_identity(h * 0.0)
    # SPIR-V has no range with a run-time step.
    for m in range((items - lane + stride - 1) // stride):
        j = lane + m * stride
        f, block = vertex_item(
            state.x,
            state.previous,
            elements,
            adjacency,
            contacts,
            settings,
            i,
            x,
            start,
            h,
            shift,
            j,
        )
        force = force + f
        hessian = hessian + block
    return force, hessian


@vd.func
def vertex_change_sum(
    state,
    elements,
    adjacency,
    contacts,
    settings,
    i,
    x,
    step,
    start,
    h,
    shift,
    items,
    lane,
    stride,
):
    """The energy change of the vertex `i`'s every `stride`-th item from `lane` as it moves from `x` by `step`."""
    change = h * 0.0
    for m in range((items - lane + stride - 1) // stride):
        change = change + vertex_change(
            state.x,
            state.previous,
            elements,
            adjacency,
            contacts,
            settings,
            i,
            x,
            step,
            start,
            h,
            shift,
            lane + m * stride,
        )
    return change


@vd.func
def vertex_newton(contacts, i, live, x, start, target, inertia, force, hessian):
    """The vertex `i`'s Newton step on its local potential cut to its displacement bound: its offset from its
    inertial target, the step, whether it moves `x`, its slope, and the bound's center and radius."""
    zero = inertia * 0.0
    offset = x - target
    net = force - inertia * offset
    inverse, regular = solve_inverse(hessian + scaled_identity(inertia))
    pending = live and regular
    center = start
    bound = zero
    if live:
        center = start + vd.Vector(
            [
                contacts.bounds[i, BOUND_SHIFT],
                contacts.bounds[i, BOUND_SHIFT + 1],
                contacts.bounds[i, BOUND_SHIFT + 2],
            ]
        )
        bound = contacts.bounds[i, BOUND]
    step = x * 0.0
    if pending:
        step = bounded_step(inverse @ net, x - center, bound)
        pending = moves(x, step)
    return offset, step, pending, vd.dot(step, net), center, bound


@vd.func
def vertex_try(x, step, slope, total):
    """One try of a pending step whose potential changes by `total`: taken when it does not increase the potential,
    else shrunk by the quadratic fit of the slope and the change within [0.1, 0.5]. The position, the step, its
    slope, whether it still searches and whether it was taken."""
    pending = False
    accepted = False
    if total <= 0.0:
        accepted = True
        x = x + step
    else:
        shrink = 0.5
        if total + slope > 0.0:
            shrink = vd.clamp(0.5 * slope / (total + slope), 0.1, 0.5)
        step = shrink * step
        slope = shrink * slope
        pending = moves(x, step)
    return x, step, slope, pending, accepted


@vd.func
def vertex_finish(
    state, settings, live, i, x, begin, center, bound, iteration, accepted
):
    """Writes the vertex `i`'s sweep: with a spectral radius the Chebyshev extrapolation from two sweeps back and the
    position it started the sweep at, and its position when it moved."""
    rho = settings[SET_CHEBYSHEV]
    if live and rho > 0.0:
        if iteration > 0:
            back = state.lagged[i]
            blended = chebyshev_weight(rho, iteration) * (x - back) + back
            x = x + bounded_step(blended - x, x - center, bound)
            accepted = True
        for c in vd.static(range(3)):
            vd.scatter(state.lagged, (i, c), begin[c])
    if accepted:
        for c in vd.static(range(3)):
            vd.scatter(state.x, (i, c), x[c])


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def solve_color(
    state: ParticleState,
    model: ParticleModel,
    elements: ElementRows,
    adjacency: VertexElements,
    contacts: VertexContacts,
    colors: ColorRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    color: vd.u32,
    shift: vd.i32,
    iteration: vd.i32,
    lid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    """One VBD step of each vertex of color `color` in every world; the launch covers the particles' capacity and
    its teams past the color's count stay idle. A vertex takes a Newton step on its local potential, cut to the vertex's displacement bound, then halved until the potential does
    not increase (`LINE_SEARCH_STEPS` tries, else the vertex stays). The blocks are PSD, so with the inertia term
    the system is positive definite unless the vertex has no mass and the step is a descent direction. The bound's
    ball is convex and holds `x`, so every halving stays within it. A try sums its items' energy changes
    (`vertex_change`) rather than comparing two potentials, which near rest differ by less than their rounding,
    so a vertex near rest neither takes an uphill step nor spends its tries on noise. A surface row `r`'s contacts
    are in contact row `r + shift`.

    With a spectral radius estimate `rho` in the settings, sweep `iteration` then extrapolates the vertex from its
    position two sweeps back, `w (x - lagged) + lagged` with the Chebyshev weight `w` (Wang 2015, as in the VBD
    paper), and pulls the result back within the bound, so the acceleration keeps the bound's guarantees; the first
    sweep's weight is 1 and it only records `lagged`.

    A team of `TEAM` consecutive lanes steps a vertex: each lane sums every `TEAM`-th of its items and every lane of
    the team adds the team's sums in lane order, so the team agrees on each step and each try. Every lane runs the
    tries, as they hold barriers, until no team of the workgroup still searches."""
    sums = vd.workgroup_storage(REAL, shape=(TEAM_SUMS,))
    flags = vd.workgroup_storage(vd.i32, shape=(VBD_LANES,))
    local = vd.i32(lid[0])
    lane = local % TEAM
    team = local - lane
    k = vd.i32(group[0]) * (VBD_LANES // TEAM) + local // TEAM
    live, i, x, start, target, inertia, items = vertex_start(
        state,
        model,
        adjacency,
        contacts,
        colors,
        settings,
        color,
        k,
    )
    h = settings[SET_STEP]
    zero = h * 0.0
    force, hessian = vertex_sums(
        state,
        elements,
        adjacency,
        contacts,
        settings,
        i,
        x,
        start,
        h,
        shift,
        items,
        lane,
        TEAM,
    )
    at = local * TERMS
    for c in vd.static(range(3)):
        sums[at + c] = force[c]
    sums[at + 3] = hessian[0, 0]
    sums[at + 4] = hessian[0, 1]
    sums[at + 5] = hessian[0, 2]
    sums[at + 6] = hessian[1, 1]
    sums[at + 7] = hessian[1, 2]
    sums[at + 8] = hessian[2, 2]
    vd.workgroup_barrier()
    force = x * 0.0
    hessian = scaled_identity(zero)
    for m in range(TEAM):
        at = (team + m) * TERMS
        force = force + vd.Vector([sums[at], sums[at + 1], sums[at + 2]])
        hessian = hessian + vd.Matrix(
            [
                [sums[at + 3], sums[at + 4], sums[at + 5]],
                [sums[at + 4], sums[at + 6], sums[at + 7]],
                [sums[at + 5], sums[at + 7], sums[at + 8]],
            ]
        )
    vd.workgroup_barrier()
    offset, step, pending, slope, center, bound = vertex_newton(
        contacts, i, live, x, start, target, inertia, force, hessian
    )
    begin = x
    accepted = False
    tries = 0
    searching = 1
    while searching > 0 and tries < LINE_SEARCH_STEPS:
        change = zero
        if pending:
            change = vertex_change_sum(
                state,
                elements,
                adjacency,
                contacts,
                settings,
                i,
                x,
                step,
                start,
                h,
                shift,
                items,
                lane,
                TEAM,
            )
        sums[local] = change
        vd.workgroup_barrier()
        total = 0.5 * inertia * vd.dot(step, step + 2.0 * offset)
        for m in range(TEAM):
            total = total + sums[team + m]
        if pending:
            x, step, slope, pending, accepted = vertex_try(
                x, step, slope, total
            )
        flag = 0
        if pending:
            flag = 1
        flags[local] = flag
        vd.workgroup_barrier()
        waiting = 0
        for t in range(VBD_LANES // TEAM):
            waiting = waiting + flags[t * TEAM]
        searching = vd.workgroup_uniform(waiting)
        tries = tries + 1
    if lane == 0:
        vertex_finish(
            state,
            settings,
            live,
            i,
            x,
            begin,
            center,
            bound,
            iteration,
            accepted,
        )


@vd.kernel(workgroup_size=(LONE_LANES, 1, 1))
def solve_color_alone(
    state: ParticleState,
    model: ParticleModel,
    elements: ElementRows,
    adjacency: VertexElements,
    contacts: VertexContacts,
    colors: ColorRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    color: vd.u32,
    shift: vd.i32,
    iteration: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """`solve_color` with one lane per vertex, which needs no barrier: each lane runs its own vertex's tries. Its
    sums and steps are `solve_color`'s for a team of one."""
    live, i, x, start, target, inertia, items = vertex_start(
        state,
        model,
        adjacency,
        contacts,
        colors,
        settings,
        color,
        vd.i32(gid[0]),
    )
    h = settings[SET_STEP]
    force, hessian = vertex_sums(
        state,
        elements,
        adjacency,
        contacts,
        settings,
        i,
        x,
        start,
        h,
        shift,
        items,
        0,
        1,
    )
    offset, step, pending, slope, center, bound = vertex_newton(
        contacts, i, live, x, start, target, inertia, force, hessian
    )
    begin = x
    accepted = False
    tries = 0
    while pending and tries < LINE_SEARCH_STEPS:
        change = vertex_change_sum(
            state,
            elements,
            adjacency,
            contacts,
            settings,
            i,
            x,
            step,
            start,
            h,
            shift,
            items,
            0,
            1,
        )
        total = 0.5 * inertia * vd.dot(step, step + 2.0 * offset) + change
        x, step, slope, pending, accepted = vertex_try(x, step, slope, total)
        tries = tries + 1
    vertex_finish(
        state, settings, live, i, x, begin, center, bound, iteration, accepted
    )


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def damp_targets(
    state: ParticleState,
    model: ParticleModel,
    elements: ElementRows,
    adjacency: VertexElements,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Moves each free vertex's inertial target by `h^2/m (kd/h) dE(start)`, so the inertia term `m/(2h^2)
    |x - y|^2` holds the damping potential's linear term `-(kd/h) dE(start).x` up to a constant. The term is fixed
    over the substep and the solve then never evaluates elements at the start positions."""
    i = vd.i32(gid[0])
    if i < vd.i32(count):
        if not fixed(model, i):
            h = settings[SET_STEP]
            p = state.previous[i]
            drag = p * 0.0
            for e in range(
                adjacency.offsets[i, 0], adjacency.offsets[i, FACE_COLUMN]
            ):
                _force, _block, damped = element_item(
                    state.previous, elements, adjacency, i, p, h, e
                )
                drag = drag + damped
            state.inertial[i] = (
                state.inertial[i] + (model.inverse_mass[i] * h * h) * drag
            )


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def bound_vertices(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write],
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    model: ParticleModel,
    adjacency: VertexElements,
    bounds: vd.TensorView[REAL, (vd.dyn, BOUND_FIELDS), vd.read_write],
    colliders: ColliderRows,
    ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    worlds: vd.TensorView[REAL, (vd.dyn, WORLD_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    per_world: vd.u32,
    world_colliders: vd.u32,
    world_blocks: vd.u32,
    shift: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each vertex's displacement bound and its center, then a free vertex's initial guess pulled back within it.
    The vertex's carrier is the collider nearest the vertex or its surface faces and edges, at the least distance
    `d` the detection wrote; the bound is centered where the carrier's motion takes the vertex's start, so a pushed
    vertex keeps up. Every other collider of its world its deformable does not ignore whose root box lies within the
    query radius, and its world's
    ground when it collides, moves relative to the carrier by up to `m` at the vertex, so the radius is
    `BOUND_SHARE d - m`: relative to each, a vertex then moves at most `BOUND_SHARE d`, and its faces' and edges'
    points, which move by blends of their vertices' motion, as much. The least self distance (`self_contact.py`)
    takes `d`'s place when it is less, with the carrier's own motion in `m`, since the other side's vertices may
    have another carrier or none; they are bounded alike, and with `BOUND_SHARE` below 1/2 the two sides do not
    close the gap. It writes only vertex rows, so the face and edge rows it reads stay the detection's. A fixed
    vertex keeps the position its holder gives it."""
    i = gid[0]
    if i < count:
        nearest = bounds[i, BOUND]
        carrier = bounds[i, BOUND_CARRIER]
        closest = bounds[i, BOUND_SELF]
        for e in range(
            adjacency.offsets[i, FACE_COLUMN],
            adjacency.offsets[i, FACE_COLUMN + 2],
        ):
            row = adjacency.entries[e, 0] + shift
            if bounds[row, BOUND] < nearest:
                nearest = bounds[row, BOUND]
                carrier = bounds[row, BOUND_CARRIER]
            closest = vd.min(closest, bounds[row, BOUND_SELF])
        k = vd.i32(carrier)
        p = previous[i]
        query = settings[SET_CONTACT_QUERY]
        carried = p * 0.0
        if k >= 0:
            carried = displacement(colliders.spans[k], p)
        w = i // per_world
        relative = query * 0.0
        if worlds[w, WORLD_CONTACT] > 0.0:
            relative = vd.sqrt(vd.dot(carried, carried))
        first = vd.i32(w * world_colliders)
        block = model.block[i]
        for c in range(first, first + vd.i32(world_colliders)):
            root = colliders.roots[c]
            if (
                c != k
                and root[0] < root[1]
                and not ignored(ignores, c, block, w, world_blocks)
            ):
                r0, r1, r2, origin = start_frame(colliders.spans[c])
                local = to_local(r0, r1, r2, origin, p)
                box = colliders.bounds[root[0]]
                low = vd.Vector([box[0], box[1], box[2]])
                high = vd.Vector([box[3], box[4], box[5]])
                outside = local - vd.clamp(local, low, high)
                if vd.dot(outside, outside) <= query * query:
                    apart = carried - displacement(colliders.spans[c], p)
                    relative = vd.max(relative, vd.sqrt(vd.dot(apart, apart)))
        bound = vd.max(BOUND_SHARE * nearest - relative, 0.0)
        if closest < nearest:
            drift = vd.max(relative, vd.sqrt(vd.dot(carried, carried)))
            bound = vd.min(bound, vd.max(BOUND_SHARE * closest - drift, 0.0))
        bounds[i, BOUND] = bound
        for a in vd.static(range(3)):
            bounds[i, BOUND_SHIFT + a] = carried[a]
        if not fixed(model, i):
            center = p + carried
            moved = x[i] - center
            length = vd.sqrt(vd.dot(moved, moved))
            if length > bound:
                x[i] = center + (bound / vd.max(length, 1.0e-30)) * moved


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def spring_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    elements: ElementRows,
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 2, 3), vd.write],
    blocks: vd.TensorView[REAL, (vd.dyn, 2, 3, 3), vd.write],
    first: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each spring's energy and every corner's gradient and block, as the solve sees them; the springs are the
    `count` element rows from `first`."""
    s = gid[0]
    if s < count:
        ends = elements.vertices[first + s]
        record = elements.records[first + s]
        for c in vd.static(range(2)):
            energy, gradient, block = spring_terms(
                x[ends[0]], x[ends[1]], record, c
            )
            energies[s] = energy
            gradients[s, c] = gradient
            blocks[s, c] = block


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def triangle_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    elements: ElementRows,
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.write],
    blocks: vd.TensorView[REAL, (vd.dyn, 3, 3, 3), vd.write],
    first: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    t = gid[0]
    if t < count:
        corners = elements.vertices[first + t]
        record = elements.records[first + t]
        for c in vd.static(range(3)):
            energy, gradient, block = triangle_terms(
                x[corners[0]], x[corners[1]], x[corners[2]], record, c
            )
            energies[t] = energy
            gradients[t, c] = gradient
            blocks[t, c] = block


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def hinge_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    elements: ElementRows,
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 4, 3), vd.write],
    blocks: vd.TensorView[REAL, (vd.dyn, 4, 3, 3), vd.write],
    first: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    b = gid[0]
    if b < count:
        corners = elements.vertices[first + b]
        record = elements.records[first + b]
        for c in vd.static(range(4)):
            energy, gradient, block = hinge_terms(
                x[corners[0]],
                x[corners[1]],
                x[corners[2]],
                x[corners[3]],
                record,
                c,
            )
            energies[b] = energy
            gradients[b, c] = gradient
            blocks[b, c] = block


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def tet_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    elements: ElementRows,
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 4, 3), vd.write],
    blocks: vd.TensorView[REAL, (vd.dyn, 4, 3, 3), vd.write],
    first: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    t = gid[0]
    if t < count:
        corners = elements.vertices[first + t]
        record = elements.records[first + t]
        for c in vd.static(range(4)):
            energy, gradient, block = tet_terms(
                x[corners[0]],
                x[corners[1]],
                x[corners[2]],
                x[corners[3]],
                record,
                c,
            )
            energies[t] = energy
            gradients[t, c] = gradient
            blocks[t, c] = block


@vd.kernel(workgroup_size=(VBD_LANES, 1, 1))
def rod_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    elements: ElementRows,
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.write],
    blocks: vd.TensorView[REAL, (vd.dyn, 3, 3, 3), vd.write],
    first: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    b = gid[0]
    if b < count:
        corners = elements.vertices[first + b]
        record = elements.records[first + b]
        for c in vd.static(range(3)):
            energy, gradient, block = rod_terms(
                x[corners[0]], x[corners[1]], x[corners[2]], record, c
            )
            energies[b] = energy
            gradients[b, c] = gradient
            blocks[b, c] = block


ENERGY_KERNELS = {
    SPRINGS: spring_energies,
    TRIANGLES: triangle_energies,
    HINGES: hinge_energies,
    TETS: tet_energies,
    RODS: rod_energies,
}


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def delivery_partials(
    state: ParticleState,
    model: ParticleModel,
    elements: ElementRows,
    adjacency: VertexElements,
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    partials: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    count: vd.u32,
    shift: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup's sums over its vertices of the momentum rate the substep delivered to the deformables, then of
    the contact forces where the sweeps stop (`delivery_factor`). A free vertex took up `m (x - y) / h^2`; a fixed
    one passes its element and contact forces on to what holds it."""
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    i = vd.i32(group[0] * REACTION_LANES + lane)
    h = settings[SET_STEP]
    delivered = vd.Vector([h * 0.0, h * 0.0, h * 0.0])
    contact = delivered
    if i < vd.i32(count):
        x = state.x[i]
        start = state.previous[i]
        held = fixed(model, i)
        first = 0
        if not held:
            first = adjacency.offsets[i, FACE_COLUMN] - adjacency.offsets[i, 0]
            delivered = (x - state.inertial[i]) / (
                model.inverse_mass[i] * h * h
            )
        for j in range(first, item_count(adjacency, contacts, i)):
            f, _block = vertex_item(
                state.x,
                state.previous,
                elements,
                adjacency,
                contacts,
                settings,
                i,
                x,
                start,
                h,
                shift,
                j,
            )
            if adjacency.offsets[i, 0] + j >= adjacency.offsets[i, FACE_COLUMN]:
                contact = contact + f
            if held:
                delivered = delivered + f
    partial[lane] = vd.Vector([delivered, contact])
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        partials[group[0]] = partial[0]


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def delivery_factor(
    partials: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    factor: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    per_world: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each world's share of the contact forces `R` that the substep delivered as momentum `D`, `D.R / |R|^2` in
    [0, 1], over the world's `per_world` workgroup sums (`delivery_partials`). The sweeps stop before an impact's
    impulse spreads through a sheet, and the momentum it does not reach is lost from the deformables, so the contact
    forces overstate their impulse, at a cloth's impact by a factor of 2; a collider handed them gains energy. Both
    sums take every vertex of the world, so the factor is one for all its colliders; at rest it is 1. A workgroup
    per world."""
    w = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    total = partials[0] * 0.0
    first = vd.i32(w * per_world)
    k = vd.i32(lane)
    while k < vd.i32(per_world):
        total = total + partials[first + k]
        k += REACTION_LANES
    partial[lane] = total
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        sums = partial[0]
        delivered = sums[0:3]
        contact = sums[3:6]
        magnitude = vd.dot(contact, contact)
        share = magnitude * 0.0 + 1.0
        if magnitude > 0.0:
            share = vd.clamp(vd.dot(delivered, contact) / magnitude, 0.0, 1.0)
        vd.scatter(factor, (w,), share)


@vd.func
def slot_origin(colliders, c):
    """Collider slot `c`'s origin where the substep ends."""
    return vd.Vector(
        [
            colliders.spans[c, SPAN_END + 9],
            colliders.spans[c, SPAN_END + 10],
            colliders.spans[c, SPAN_END + 11],
        ]
    )


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def collider_reactions(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    contacts: VertexContacts,
    colliders: ColliderRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    factor: vd.TensorView[REAL, (vd.dyn,), vd.read],
    frames: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    first_row: vd.u32,
    faces: vd.u32,
    particles: vd.u32,
    per_world: vd.u32,
    world_faces: vd.u32,
    world_edges: vd.u32,
    world_colliders: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider slot's impulse over the substep from its world's deformable contacts with it, at `x` with
    friction from the substep's `starts`, scaled by its world's delivered share (`delivery_factor`) unless the slot
    has a responding frame (`frames`, `BodyRows.slots`), which took these forces in the sweeps: the torque
    about its origin where the substep ends, then the force, in `impulses` and added to `reactions`. The `faces`
    then the edges are the corner rows from `first_row`, `world_faces` and `world_edges` per world, and their contact
    rows follow the `particles` vertices', `per_world` per world. A workgroup per slot, an empty slot's impulse
    zero; each lane sums its rows in a fixed order and the lanes' sums reduce in a fixed tree, so the sum does not
    depend on scheduling."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    h = settings[SET_STEP]
    w = c // world_colliders
    source = REAL(c)
    origin = slot_origin(colliders, c)
    torque = origin * 0.0
    force = origin * 0.0
    still = origin * 0.0
    rows = vd.i32(per_world + world_faces + world_edges)
    if colliders.roots[c, 0] >= colliders.roots[c, 1]:
        rows = 0
    edge_base = vd.i32(faces + w * world_edges)
    j = vd.i32(lane)
    while j < rows:
        r = vd.i32(w * per_world) + j
        s = vd.i32(w * world_faces) + j - vd.i32(per_world)
        if j >= vd.i32(per_world + world_faces):
            s = edge_base + j - vd.i32(per_world + world_faces)
        if j >= vd.i32(per_world):
            r = vd.i32(particles) + s
        count = vd.i32(contacts.bounds[r, BOUND_CONTACTS])
        if j < vd.i32(per_world):
            p = x[r]
            for k in range(count):
                record = contacts.records[r, k]
                if (
                    record[CONTACT_COLLIDER] > source - 0.5
                    and record[CONTACT_COLLIDER] < source + 0.5
                ):
                    if record[CONTACT_KIND] > ATTACHMENT - 0.5:
                        stiffness, offset = attachment_pull(record, p)
                        push = stiffness * offset
                        force = force + push
                        torque = torque + vd.cross(p - offset - origin, push)
                    else:
                        d, n, _delta, moved = vertex_pair_shift(
                            record, x, starts, settings, p, still, starts[r]
                        )
                        _term, f, _block = offset_terms(d, n, 1.0, settings)
                        _slip, slip_force, _slip_block = friction_terms(
                            normal_force(d, settings), n, moved, 1.0, settings
                        )
                        push = -(f + slip_force)
                        force = force + push
                        torque = torque + vd.cross(p - d * n - origin, push)
        elif count > 0:
            row = vd.i32(first_row) + s
            i0 = corners[row, 0]
            i1 = corners[row, 1]
            i2 = corners[row, 2]
            x0 = x[i0]
            x1 = x[i1]
            x2 = x[i2]
            m0 = x0 - starts[i0]
            m1 = x1 - starts[i1]
            m2 = x2 - starts[i2]
            for k in range(count):
                record = contacts.records[r, k]
                if (
                    record[CONTACT_COLLIDER] > source - 0.5
                    and record[CONTACT_COLLIDER] < source + 0.5
                ):
                    d, n, wt, _delta, moved = surface_pair_shift(
                        record,
                        x,
                        starts,
                        settings,
                        x0,
                        x1,
                        x2,
                        m0,
                        m1,
                        m2,
                        s < vd.i32(faces),
                        0,
                        still,
                    )
                    _term, f, _block = offset_terms(d, n, 1.0, settings)
                    _slip, slip_force, _slip_block = friction_terms(
                        normal_force(d, settings), n, moved, 1.0, settings
                    )
                    push = -(f + slip_force)
                    force = force + push
                    point = wt[0] * x0 + wt[1] * x1 + wt[2] * x2 - d * n
                    torque = torque + vd.cross(point - origin, push)
        j += REACTION_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        share = factor[w]
        if frames[c] >= 0:
            share = share * 0.0 + 1.0
        total = h * share * partial[0]
        for k in vd.static(range(6)):
            impulses[c, k] = total[k]
            reactions[c, k] = reactions[c, k] + total[k]


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def carried_reactions(
    state: ParticleState,
    elements: ElementRows,
    adjacency: VertexElements,
    contacts: VertexContacts,
    carriers: Carriers,
    colliders: ColliderRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    per_world: vd.u32,
    world_colliders: vd.u32,
    shift: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Adds to each collider slot's impulse and reactions (after `collider_reactions`) the element and contact
    forces on the particles it carries (`carry_particles`) where the substep ends, which it holds in place of their
    inertia. They are what the carrier exerts, not momentum the sweeps may fail to deliver, so the delivered share
    does not scale them. A workgroup per slot, summed as `collider_reactions` sums."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    h = settings[SET_STEP]
    w = c // world_colliders
    origin = slot_origin(colliders, c)
    torque = origin * 0.0
    force = origin * 0.0
    rows = vd.i32(per_world)
    if colliders.roots[c, 0] >= colliders.roots[c, 1]:
        rows = 0
    j = vd.i32(lane)
    while j < rows:
        i = vd.i32(w * per_world) + j
        if carriers.collider[i] == vd.i32(c):
            x = state.x[i]
            for item in range(item_count(adjacency, contacts, i)):
                f, _block = vertex_item(
                    state.x,
                    state.previous,
                    elements,
                    adjacency,
                    contacts,
                    settings,
                    i,
                    x,
                    state.previous[i],
                    h,
                    shift,
                    item,
                )
                force = force + f
                torque = torque + vd.cross(x - origin, f)
        j += REACTION_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = h * partial[0]
        for k in vd.static(range(6)):
            impulses[c, k] = impulses[c, k] + total[k]
            reactions[c, k] = reactions[c, k] + total[k]


@vd.func
def row_point(row, start):
    return vd.Vector([row[start], row[start + 1], row[start + 2]])


@vd.func
def body_point_terms(values, gradient, hessian, r):
    """`values` (`TERM_*` without the gap) plus a point's terms at `r` from the body's pivot: `gradient` and
    `hessian` the energy's over the point, which moves with the body as `[-[r]x, I]` its (turn, shift)."""
    arm = vd.cross(r, gradient)
    result = values
    for k in vd.static(range(3)):
        result = result.at[TERM_GRADIENT + k].add(arm[k])
        result = result.at[TERM_GRADIENT + 3 + k].add(gradient[k])
    return add_frame_hessian(result, TERM_HESSIAN, hessian, r)


@vd.func
def last_body_pass(steps, b):
    """Frame `b`'s last pass (`solve_systems`): its rotation, the point it turned about and its shift."""
    turn = row_point(steps[b], STEP_LAST_TURN)
    angle = vd.sqrt(vd.dot(turn, turn))
    rotation = scaled_identity(angle * 0.0 + 1.0)
    if angle > 0.0:
        rotation = axis_angle_matrix(turn / angle, angle)
    return (
        rotation,
        row_point(steps[b], STEP_FROM),
        row_point(steps[b], STEP_LAST_SHIFT),
    )


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def begin_body_steps(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    body: BodyRows,
    system: SystemRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    slots: vd.u32,
    world_bodies: vd.u32,
    world_colliders: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each frame's step at zero, its pivot its center where its colliders' motion takes it at the substep's end,
    each system's displacement at zero and the last kept to start from (systems are no more than frames), and each
    slot's frame, -1 for none or a frame that holds to its motion (inverse mass 0)."""
    g = gid[0]
    if g < count:
        for e in range(system.dofs[g]):
            system.warm[g, e] = system.change[g, e]
            system.change[g, e] = REAL(0.0)
        h = settings[SET_STEP]
        row = bodies[g]
        center = row_point(row, BODY_CENTER) + h * (
            row_point(row, BODY_LINEAR) + row_point(row, BODY_PUSHED)
        )
        for k in vd.static(range(STEP_FIELDS)):
            body.steps[g, k] = REAL(0.0)
        for k in vd.static(range(3)):
            body.steps[g, STEP_PIVOT + k] = center[k]
            body.steps[g, STEP_FROM + k] = center[k]
    if g < slots:
        w = g // world_colliders
        found = vd.i32(-1)
        first = vd.i32(w * world_bodies)
        for b in range(first, first + vd.i32(world_bodies)):
            if bodies[b, BODY_INVERSE_MASS] > 0.0:
                for m in range(offsets[b], offsets[b + 1]):
                    if members[m] == vd.i32(g):
                        found = b
        body.slots[g] = found


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def body_contact_terms(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    body: BodyRows,
    first_row: vd.u32,
    faces: vd.u32,
    particles: vd.u32,
    per_world: vd.u32,
    world_faces: vd.u32,
    world_edges: vd.u32,
    world_colliders: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each moving slot's terms (`TERM_*`) from its world's contacts and attachments with it at `x`, friction
    lagged at `x` as the vertices' are, over the rows `collider_reactions` takes, and the nearest contact's
    distance at the substep's start. A record's energy depends on the vertex's offset from the collider's point,
    so its gradient over that point is the force on the vertex. A workgroup per slot, summed in a fixed tree."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, TERM_GAP))
    nearest = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 1))
    w = c // world_colliders
    source = REAL(c)
    b = body.slots[c]
    pivot = row_point(body.steps[vd.max(b, 0)], STEP_PIVOT)
    still = pivot * 0.0
    values = vd.tensor.zeros(REAL, (TERM_GAP,))
    gap = settings[SET_CONTACT_QUERY]
    rows = vd.i32(per_world + world_faces + world_edges)
    if b < 0:
        rows = 0
    edge_base = vd.i32(faces + w * world_edges)
    j = vd.i32(lane)
    while j < rows:
        r = vd.i32(w * per_world) + j
        s = vd.i32(w * world_faces) + j - vd.i32(per_world)
        if j >= vd.i32(per_world + world_faces):
            s = edge_base + j - vd.i32(per_world + world_faces)
        if j >= vd.i32(per_world):
            r = vd.i32(particles) + s
        count = vd.i32(contacts.bounds[r, BOUND_CONTACTS])
        if j < vd.i32(per_world):
            p = x[r]
            p0 = starts[r]
            for k in range(count):
                record = contacts.records[r, k]
                if (
                    record[CONTACT_COLLIDER] > source - 0.5
                    and record[CONTACT_COLLIDER] < source + 0.5
                ):
                    if record[CONTACT_KIND] > ATTACHMENT - 0.5:
                        stiffness, offset = attachment_pull(record, p)
                        values = body_point_terms(
                            values,
                            -stiffness * offset,
                            scaled_identity(stiffness),
                            p - offset - pivot,
                        )
                    else:
                        d, n, _delta, moved = vertex_pair_shift(
                            record, x, starts, settings, p, still, p0
                        )
                        _term, f, block = offset_terms(d, n, 1.0, settings)
                        _slip, slip_force, slip_block = friction_terms(
                            normal_force(d, settings), n, moved, 1.0, settings
                        )
                        values = body_point_terms(
                            values,
                            f + slip_force,
                            block + slip_block,
                            p - d * n - pivot,
                        )
                        d0, _n0, _delta0, _moved0 = vertex_pair_shift(
                            record, starts, starts, settings, p0, still, p0
                        )
                        gap = vd.min(gap, d0)
        elif count > 0:
            row = vd.i32(first_row) + s
            i0 = corners[row, 0]
            i1 = corners[row, 1]
            i2 = corners[row, 2]
            x0 = x[i0]
            x1 = x[i1]
            x2 = x[i2]
            face = s < vd.i32(faces)
            for k in range(count):
                record = contacts.records[r, k]
                if (
                    record[CONTACT_COLLIDER] > source - 0.5
                    and record[CONTACT_COLLIDER] < source + 0.5
                ):
                    d, n, wt, _delta, moved = surface_pair_shift(
                        record,
                        x,
                        starts,
                        settings,
                        x0,
                        x1,
                        x2,
                        x0 - starts[i0],
                        x1 - starts[i1],
                        x2 - starts[i2],
                        face,
                        0,
                        still,
                    )
                    _term, f, block = offset_terms(d, n, 1.0, settings)
                    _slip, slip_force, slip_block = friction_terms(
                        normal_force(d, settings), n, moved, 1.0, settings
                    )
                    point = wt[0] * x0 + wt[1] * x1 + wt[2] * x2 - d * n
                    values = body_point_terms(
                        values,
                        f + slip_force,
                        block + slip_block,
                        point - pivot,
                    )
                    d0, _n0, _w0, _delta0, _moved0 = surface_pair_shift(
                        record,
                        starts,
                        starts,
                        settings,
                        starts[i0],
                        starts[i1],
                        starts[i2],
                        still,
                        still,
                        still,
                        face,
                        0,
                        still,
                    )
                    gap = vd.min(gap, d0)
        j += REACTION_LANES
    partial[lane] = values
    nearest[lane, 0] = gap
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
            nearest[lane, 0] = vd.min(
                nearest[lane, 0], nearest[lane + width, 0]
            )
        vd.workgroup_barrier()
    if lane == 0:
        total = partial[0]
        for k in vd.static(range(TERM_GAP)):
            body.terms[c, k] = total[k]
        body.terms[c, TERM_GAP] = nearest[0, 0]


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def body_carried_terms(
    state: ParticleState,
    elements: ElementRows,
    adjacency: VertexElements,
    contacts: VertexContacts,
    carriers: Carriers,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    body: BodyRows,
    per_world: vd.u32,
    world_colliders: vd.u32,
    shift: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Adds to each moving slot's terms (after `body_contact_terms`) those of the particles it carries, which move
    with it: their items' gradients and blocks at `x`. A workgroup per slot, summed in a fixed tree."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, TERM_GAP))
    h = settings[SET_STEP]
    w = c // world_colliders
    b = body.slots[c]
    pivot = row_point(body.steps[vd.max(b, 0)], STEP_PIVOT)
    values = vd.tensor.zeros(REAL, (TERM_GAP,))
    rows = vd.i32(per_world)
    if b < 0:
        rows = 0
    j = vd.i32(lane)
    while j < rows:
        i = vd.i32(w * per_world) + j
        if carriers.collider[i] == vd.i32(c):
            p = state.x[i]
            force = p * 0.0
            hessian = scaled_identity(p[0] * 0.0)
            for item in range(item_count(adjacency, contacts, i)):
                f, block = vertex_item(
                    state.x,
                    state.previous,
                    elements,
                    adjacency,
                    contacts,
                    settings,
                    i,
                    p,
                    state.previous[i],
                    h,
                    shift,
                    item,
                )
                force = force + f
                hessian = hessian + block
            values = body_point_terms(values, -force, hessian, p - pivot)
        j += REACTION_LANES
    partial[lane] = values
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = partial[0]
        for k in vd.static(range(TERM_GAP)):
            body.terms[c, k] = body.terms[c, k] + total[k]


@vd.func
def frame_terms(body, colliders, offsets, members, f, pivot, query):
    """Frame `f`'s slots' terms summed (`TERM_*` without the gap), its nearest contact's distance at the substep's
    start (`query` for none), and the farthest corner of its slots' root boxes from `pivot`."""
    values = vd.tensor.zeros(REAL, (TERM_GAP,))
    gap = query
    reach = query * 0.0
    for m in range(offsets[f], offsets[f + 1]):
        c = members[m]
        for k in vd.static(range(TERM_GAP)):
            values = values.at[k].add(body.terms[c, k])
        gap = vd.min(gap, body.terms[c, TERM_GAP])
        e0, e1, e2, origin = end_frame(colliders.spans[c])
        root = colliders.roots[c, 0]
        if root < colliders.roots[c, 1]:
            box = colliders.bounds[root]
            for corner in vd.static(range(8)):
                point = vd.Vector(
                    [
                        box[3 * (corner & 1)],
                        box[1 + 3 * ((corner >> 1) & 1)],
                        box[2 + 3 * ((corner >> 2) & 1)],
                    ]
                )
                arm = to_world(e0, e1, e2, point) + origin - pivot
                reach = vd.max(reach, vd.sqrt(vd.dot(arm, arm)))
    return values, gap, reach


@vd.func
def frame_motion(system, f, values, y, n, scale):
    """Frame `f`'s spin and push of its center from system `y`'s `n` dof values `scale * values[y]`, by its
    Jacobian."""
    spin = vd.Vector([scale * 0.0, scale * 0.0, scale * 0.0])
    push = spin
    for e in range(n):
        value = scale * values[y, e]
        spin = spin + value * vd.Vector(
            [
                system.jacobian[f, 0, e],
                system.jacobian[f, 1, e],
                system.jacobian[f, 2, e],
            ]
        )
        push = push + value * vd.Vector(
            [
                system.jacobian[f, 3, e],
                system.jacobian[f, 4, e],
                system.jacobian[f, 5, e],
            ]
        )
    return spin, push


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def solve_systems(
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    colliders: ColliderRows,
    body: BodyRows,
    system: SystemRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each responding system's block step, a free body's or an articulation's: one Newton step on its dofs'
    displacement `u` over the substep from where its colliders' motion takes it, on `A u / h^2` and `A / h^2` plus
    each frame's slots' gradient `J^T g` and Gauss-Newton Hessian `J^T H J`, `A` the system's inertia (with an
    articulation's drives and damping as the rigid step built it) and `J` a frame's Jacobian to its spin and push.
    A rigid body is AVBD's block (Giles et al. 2025), an articulation the same block in its joints' coordinates,
    so its joints hold exactly. Each frame's colliders' points move at most the frame's room over the substep, the
    spin's share at the farthest point of their trees' root boxes; the contacts' vertices move at most
    `BOUND_SHARE` of the same distances, so the two together cannot close a gap. The step moves each frame's
    colliders where the substep ends."""
    y = gid[0]
    if y < count:
        n = system.dofs[y]
        first = system.offsets[y]
        last = system.offsets[y + 1]
        if n > 0 and first < last:
            h = settings[SET_STEP]
            scale = 1.0 / (h * h)
            query = settings[SET_CONTACT_QUERY]
            for i in range(n):
                inertia = scale * 0.0
                for j in range(n):
                    inertia = (
                        inertia
                        + system.mass[y, packed(i, j)] * system.change[y, j]
                    )
                vd.scatter(system.solution, (y, i), scale * inertia)
                for j in range(i + 1):
                    entry = i * (i + 1) // 2 + j
                    vd.scatter(
                        system.hessian,
                        (y, entry),
                        scale * system.mass[y, entry],
                    )
            for m in range(first, last):
                f = system.members[m]
                pivot = row_point(body.steps[f], STEP_PIVOT)
                values, gap, reach = frame_terms(
                    body, colliders, offsets, members, f, pivot, query
                )
                vd.scatter(body.steps, (f, STEP_REACH), reach)
                for i in range(n):
                    pushed = scale * 0.0
                    for a in vd.static(range(BODY_DOFS)):
                        pushed = (
                            pushed
                            + system.jacobian[f, a, i]
                            * values[TERM_GRADIENT + a]
                        )
                    vd.scatter(
                        system.solution, (y, i), system.solution[y, i] + pushed
                    )
                    for j in range(i + 1):
                        value = scale * 0.0
                        for a in vd.static(range(BODY_DOFS)):
                            column = scale * 0.0
                            for b in vd.static(range(BODY_DOFS)):
                                entry = (
                                    TERM_HESSIAN
                                    + max(a, b) * (max(a, b) + 1) // 2
                                    + min(a, b)
                                )
                                column = (
                                    column
                                    + values[entry] * system.jacobian[f, b, j]
                                )
                            value = value + system.jacobian[f, a, i] * column
                        entry = i * (i + 1) // 2 + j
                        vd.scatter(
                            system.hessian,
                            (y, entry),
                            system.hessian[y, entry] + value,
                        )
            factor_system(system.hessian, y, n)
            solve_system(system.hessian, y, n, system.solution)
            alpha = system_room(
                system, body, y, n, system.solution, scale * 0.0 - 1.0
            )
            for e in range(n):
                vd.scatter(
                    system.change,
                    (y, e),
                    system.change[y, e] - alpha * system.solution[y, e],
                )
            for m in range(first, last):
                f = system.members[m]
                spin, push = frame_motion(
                    system, f, system.solution, y, n, -alpha
                )
                move_frame(body, colliders, offsets, members, f, spin, push)


@vd.func
def system_room(system, body, y, n, values, scale):
    """The share of system `y`'s step `scale * values[y]` its frames' rooms allow: each frame's colliders' points
    move at most its room over the substep from where its given motion takes them, its turn's share at its
    reach. A step that brings a frame back toward its given motion is not held to it."""
    alpha = scale * 0.0 + 1.0
    for m in range(system.offsets[y], system.offsets[y + 1]):
        f = system.members[m]
        step = body.steps[f]
        spin, push = frame_motion(system, f, values, y, n, scale)
        turn = row_point(step, STEP_TURN)
        shift = row_point(step, STEP_SHIFT)
        reach = step[STEP_REACH]
        used = vd.sqrt(vd.dot(shift, shift)) + reach * vd.sqrt(
            vd.dot(turn, turn)
        )
        turned = turn + spin
        shifted = shift + push
        total = vd.sqrt(vd.dot(shifted, shifted)) + reach * vd.sqrt(
            vd.dot(turned, turned)
        )
        moving = vd.sqrt(vd.dot(push, push)) + reach * vd.sqrt(
            vd.dot(spin, spin)
        )
        if total > step[STEP_ROOM] and total > used:
            alpha = vd.min(alpha, vd.max(step[STEP_ROOM] - used, 0.0) / moving)
    return alpha


@vd.func
def move_frame(body, colliders, offsets, members, f, spin, push):
    """Frame `f`'s step on by `spin` about its pivot and `push`, its colliders' frames where the substep ends with
    it."""
    step = body.steps[f]
    pivot = row_point(step, STEP_PIVOT)
    turned = row_point(step, STEP_TURN) + spin
    shifted = row_point(step, STEP_SHIFT) + push
    center = pivot + push
    for k in vd.static(range(3)):
        vd.scatter(body.steps, (f, STEP_TURN + k), turned[k])
        vd.scatter(body.steps, (f, STEP_SHIFT + k), shifted[k])
        vd.scatter(body.steps, (f, STEP_LAST_TURN + k), spin[k])
        vd.scatter(body.steps, (f, STEP_LAST_SHIFT + k), push[k])
        vd.scatter(body.steps, (f, STEP_FROM + k), pivot[k])
        vd.scatter(body.steps, (f, STEP_PIVOT + k), center[k])
    rotation, _from, _shift = last_body_pass(body.steps, f)
    for k in range(offsets[f], offsets[f + 1]):
        c = members[k]
        e0, e1, e2, origin = end_frame(colliders.spans[c])
        frame = rotation @ vd.Matrix(
            [
                [e0[0], e0[1], e0[2]],
                [e1[0], e1[1], e1[2]],
                [e2[0], e2[1], e2[2]],
            ]
        )
        placed = center + rotation @ (origin - pivot)
        for a in vd.static(range(3)):
            for b in vd.static(range(3)):
                vd.scatter(
                    colliders.spans, (c, SPAN_END + 3 * a + b), frame[a, b]
                )
            vd.scatter(colliders.spans, (c, SPAN_END + 9 + a), placed[a])


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def warm_systems(
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    colliders: ColliderRows,
    body: BodyRows,
    system: SystemRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each responding system's start before the sweeps: its frames' rooms and reaches at the substep's start, and
    its displacement the last substep's as far as the rooms allow, so its contacts persist with the change they
    made (VBD's initial guess from the last acceleration, Chen et al. 2024, for the blocks). The block step takes
    the same Newton step from any start on its linearized terms; the warm start is for the sweeps' vertices,
    which see it before their first sweep."""
    y = gid[0]
    if y < count:
        n = system.dofs[y]
        first = system.offsets[y]
        last = system.offsets[y + 1]
        if n > 0 and first < last:
            query = settings[SET_CONTACT_QUERY]
            for m in range(first, last):
                f = system.members[m]
                pivot = row_point(body.steps[f], STEP_PIVOT)
                _values, gap, reach = frame_terms(
                    body, colliders, offsets, members, f, pivot, query
                )
                vd.scatter(body.steps, (f, STEP_REACH), reach)
                vd.scatter(body.steps, (f, STEP_ROOM), BOUND_SHARE * gap)
            alpha = system_room(
                system, body, y, n, system.warm, query * 0.0 + 1.0
            )
            for e in range(n):
                vd.scatter(system.change, (y, e), alpha * system.warm[y, e])
            for m in range(first, last):
                f = system.members[m]
                spin, push = frame_motion(system, f, system.warm, y, n, alpha)
                move_frame(body, colliders, offsets, members, f, spin, push)


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def take_systems(
    system: SystemRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's displacement over the substep as its change of velocity, added to what it took over the step,
    and the substep's displacement at all it took so far, as the frames' colliders move on (`take_body_steps`)."""
    y = gid[0]
    if y < count:
        h = settings[SET_STEP]
        for i in range(system.dofs[y]):
            taken = system.taken[y, i] + system.change[y, i] / h
            vd.scatter(system.taken, (y, i), taken)
            vd.scatter(system.moved, (y, i), system.moved[y, i] + h * taken)


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def move_body_records(
    state: ParticleState,
    carriers: Carriers,
    contacts: VertexContacts,
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read],
    body: BodyRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    rows: vd.u32,
    particles: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Moves each contact row's records of moving colliders with their bodies' last pass, the collider's velocity
    at a contact by the point's move over `h`, and each particle a moving collider carries to its point in the
    collider's frame where the substep now ends. A face's B is its normal, an edge's its other end, a point's and
    an attachment's not a point."""
    r = gid[0]
    if r < rows:
        h = settings[SET_STEP]
        count = vd.i32(contacts.bounds[r, BOUND_CONTACTS])
        for k in range(count):
            record = contacts.records[r, k]
            kind = record[CONTACT_KIND]
            if record[CONTACT_COLLIDER] > -0.5 and (
                kind < FEATURE_POINT + 0.5 or kind > ATTACHMENT - 0.5
            ):
                b = body.slots[vd.i32(record[CONTACT_COLLIDER])]
                if b >= 0:
                    rotation, origin, shift = last_body_pass(body.steps, b)
                    a = row_point(record, CONTACT_A)
                    placed = origin + shift + rotation @ (a - origin)
                    for c in vd.static(range(3)):
                        contacts.records[r, k, CONTACT_A + c] = placed[c]
                    if kind < ATTACHMENT - 0.5:
                        second = row_point(record, CONTACT_B)
                        if kind < FEATURE_FACE + 0.5:
                            second = rotation @ second
                        elif kind < FEATURE_EDGE + 0.5:
                            second = (
                                origin + shift + rotation @ (second - origin)
                            )
                        velocity = (
                            row_point(record, CONTACT_VELOCITY)
                            + (placed - a) / h
                        )
                        for c in vd.static(range(3)):
                            contacts.records[r, k, CONTACT_B + c] = second[c]
                            contacts.records[r, k, CONTACT_VELOCITY + c] = (
                                velocity[c]
                            )
        if r < particles:
            carrier = carriers.collider[r]
            if carrier >= 0:
                if body.slots[carrier] >= 0:
                    e0, e1, e2, end_origin = end_frame(spans[carrier])
                    target = (
                        to_world(e0, e1, e2, carriers.point[r]) + end_origin
                    )
                    state.x[r] = target
                    state.inertial[r] = target


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def take_body_steps(
    colliders: ColliderRows,
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
    body: BodyRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each body's step over the substep as its change of velocity, added to its row and to its colliders'
    velocities for the next substep; its center moves to where the substep ends."""
    g = gid[0]
    if g < count:
        h = settings[SET_STEP]
        step = body.steps[g]
        spin = row_point(step, STEP_TURN) / h
        push = row_point(step, STEP_SHIFT) / h
        center = row_point(step, STEP_PIVOT)
        for k in vd.static(range(3)):
            bodies[g, BODY_CENTER + k] = center[k]
            bodies[g, BODY_TURNED + k] = bodies[g, BODY_TURNED + k] + spin[k]
            bodies[g, BODY_PUSHED + k] = bodies[g, BODY_PUSHED + k] + push[k]
        for m in range(offsets[g], offsets[g + 1]):
            c = members[m]
            linear = push + vd.cross(spin, slot_origin(colliders, c) - center)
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


def _groups(count: int, lanes: int) -> tuple[int, int, int]:
    return (max(-(-count // lanes), 1), 1, 1)


def solve_team() -> int:
    """The solve's lanes per vertex on the current device: one on the CPU, whose lanes run in turn, so a team only
    adds turns."""
    session = vd.current_session()
    return 1 if session is not None and session.arch == vd.cpu else GPU_TEAM


@dataclass(frozen=True)
class DeformableTier:
    """The capacities a pooled deformable substep cooks for. Every pool is `worlds` world-major slabs (world `w`
    holds rows `[w n, (w + 1) n)` of a pool of `n` rows per world), so a world's rows are contiguous and its result
    does not depend on the batch. Per world: `particles` (a multiple of `REACTION_LANES`, so a world's delivery sums
    are whole workgroups), `rows` solve element rows of any kind, `faces` and `edges` of colliding surface, `entries`
    per-vertex element entries (`VertexElements`), `neighbors` self-contact neighbor entries, `blocks` deformables,
    `attachments` soft attachment rows and the `colliders` (`ColliderCapacity`). Over every world: `colors` and the
    surface trees' `heights`, 0 for no trees. A world's surface trees have `2 faces` nodes; a continuum meets a
    deformable's surface by its tree, and self-contact needs the trees.

    The element table holds the solve rows, then the face rows, then the edge rows; the contact table the particle
    rows, then the face rows, then the edge rows."""

    worlds: int = 1
    particles: int = 0
    rows: int = 0
    faces: int = 0
    edges: int = 0
    entries: int = 0
    neighbors: int = 0
    blocks: int = 0
    attachments: int = 0
    colliders: ColliderCapacity = NO_COLLIDERS
    colors: int = 8
    heights: int = 0

    def __post_init__(self) -> None:
        if self.particles % REACTION_LANES:
            raise ValueError(
                f"a world's particles are a multiple of {REACTION_LANES}, not {self.particles}"
            )
        if self.worlds < 1 or self.colors < 1:
            raise ValueError("a tier has at least one world and one color")
        if self.neighbors > 0 and self.heights == 0:
            raise ValueError("self-contact needs the surface trees' heights")

    @property
    def nodes(self) -> int:
        return 2 * self.faces

    @property
    def self_contact(self) -> bool:
        return self.neighbors > 0

    @property
    def all_particles(self) -> int:
        return self.worlds * self.particles

    @property
    def first_row(self) -> int:
        """The element row of the first surface face."""
        return self.worlds * self.rows

    @property
    def element_rows(self) -> int:
        return self.worlds * (self.rows + self.faces + self.edges)

    @property
    def contact_rows(self) -> int:
        return self.worlds * (self.particles + self.faces + self.edges)

    @property
    def shift(self) -> int:
        """A surface element row's contact row less the row."""
        return self.worlds * (self.particles - self.rows)

    @property
    def slots(self) -> int:
        return self.worlds * self.colliders.colliders

    @property
    def pooled_colliders(self) -> ColliderCapacity:
        """The collider tables' capacity over every world."""
        c = self.colliders
        w = self.worlds
        return ColliderCapacity(
            w * c.colliders,
            w * c.vertices,
            w * c.triangles,
            w * c.bodies,
            w * self.attachments,
        )


@dataclass(frozen=True)
class VbdOptions:
    """`substeps` per step and a fixed `iterations` per substep. The ground and the colliders hold a vertex with an
    offset energy of stiffness `contact_stiffness` (N/m per contact) within `contact_radius`, and `friction`
    smoothed below `friction_speed` (m/s). A vertex moves at most `BOUND_SHARE` of its distance to the nearest
    surface within `contact_query` per substep, so no vertex moves faster than `BOUND_SHARE contact_query / h`.
    `chebyshev` is the spectral radius estimate in [0, 1) of the sweeps' Chebyshev acceleration, 0 for none.
    `reactions` sums each collider's impulse from the deformables over a step and lets responding bodies take them.
    `team` is the solve's lanes per vertex, None for the device's (`solve_team`). Gravity and the ground are each
    world's (`WORLD_*`), air drag each particle's."""

    substeps: int = 10
    iterations: int = 10
    contact_stiffness: float = 1.0e4
    contact_radius: float = 0.005
    contact_query: float = 0.05
    friction: float = 0.5
    friction_speed: float = 0.01
    chebyshev: float = 0.0
    reactions: bool = False
    team: int | None = None

    def solve_team(self) -> int:
        team = solve_team() if self.team is None else self.team
        if team < 1 or team > VBD_LANES or team & (team - 1):
            raise ValueError(
                f"the solve's team is a power of two up to {VBD_LANES} lanes, not {team}"
            )
        return team

    def settings_row(self, h: float) -> np.ndarray:
        """The `settings` row (`SET_*`) for substeps of `h` seconds."""
        values = np.zeros(PARTICLE_SETTINGS)
        values[SET_STEP] = h
        values[SET_CONTACT_STIFFNESS] = self.contact_stiffness
        values[SET_CONTACT_RADIUS] = self.contact_radius
        values[SET_CONTACT_QUERY] = self.contact_query
        values[SET_FRICTION] = self.friction
        values[SET_FRICTION_SPEED] = self.friction_speed
        values[SET_CHEBYSHEV] = self.chebyshev
        return values


class BodyPass(vd.Module):
    """The responding systems' pass of a sweep: each slot's terms at the sweep's vertices, each system's block
    step, then the moved colliders' records and carried particles. A `warm` pass before the sweeps starts each
    system where the last substep's displacement takes it instead (`warm_systems`)."""

    def __init__(self, real, tier: DeformableTier, warm: bool = False) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.warm = bool(warm)

    def forward(
        self,
        state: ParticleState,
        carriers: Carriers,
        elements: ElementRows,
        adjacency: VertexElements,
        contacts: VertexContacts,
        colliders: ColliderRows,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body: BodyRows,
        system: SystemRows,
    ) -> None:
        tier = self.tier
        w = tier.worlds
        slots = tier.slots
        count = w * tier.colliders.bodies
        body_contact_terms(
            state.x,
            state.previous,
            elements.vertices,
            contacts,
            settings,
            body,
            np.uint32(tier.first_row),
            np.uint32(w * tier.faces),
            np.uint32(tier.all_particles),
            np.uint32(tier.particles),
            np.uint32(tier.faces),
            np.uint32(tier.edges),
            np.uint32(tier.colliders.colliders),
            grid=(slots, 1, 1),
            specializations={REAL: self.real},
        )
        if self.warm:
            warm_systems(
                body_offsets,
                body_members,
                colliders,
                body,
                system,
                settings,
                np.uint32(count),
                grid=_groups(count, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        else:
            body_carried_terms(
                state,
                elements,
                adjacency,
                contacts,
                carriers,
                settings,
                body,
                np.uint32(tier.particles),
                np.uint32(tier.colliders.colliders),
                np.int32(tier.shift),
                grid=(slots, 1, 1),
                specializations={REAL: self.real},
            )
            solve_systems(
                body_offsets,
                body_members,
                colliders,
                body,
                system,
                settings,
                np.uint32(count),
                grid=_groups(count, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        move_body_records(
            state,
            carriers,
            contacts,
            colliders.spans,
            body,
            settings,
            np.uint32(tier.contact_rows),
            np.uint32(tier.all_particles),
            grid=_groups(tier.contact_rows, CONTACT_LANES),
            specializations={REAL: self.real},
        )


class VbdIterations(vd.Module):
    """`iterations` sweeps over the tier's colors, each color one launch over every world's particles, `team` lanes
    per vertex; with `moving` systems each sweep ends with the systems' pass (`BodyPass`), which sees the sweep's
    vertices and which the next sweep's vertices see."""

    def __init__(
        self,
        real,
        tier: DeformableTier,
        iterations: int,
        team: int,
        moving: bool,
    ) -> None:
        super().__init__()
        self.real = real
        self.colors = tier.colors
        self.iterations = int(iterations)
        self.shift = int(tier.shift)
        self.team = int(team)
        self.moving = bool(moving)
        self.bodies = BodyPass(real, tier)
        lanes = LONE_LANES if self.team == 1 else VBD_LANES // self.team
        self.grid = _groups(tier.all_particles, lanes)

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        carriers: Carriers,
        elements: ElementRows,
        adjacency: VertexElements,
        contacts: VertexContacts,
        colors: ColorRows,
        colliders: ColliderRows,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body: BodyRows,
        system: SystemRows,
    ) -> None:
        for iteration in range(self.iterations):
            for color in range(self.colors):
                if self.team == 1:
                    solve_color_alone(
                        state,
                        model,
                        elements,
                        adjacency,
                        contacts,
                        colors,
                        settings,
                        np.uint32(color),
                        np.int32(self.shift),
                        np.int32(iteration),
                        grid=self.grid,
                        specializations={REAL: self.real},
                    )
                else:
                    solve_color(
                        state,
                        model,
                        elements,
                        adjacency,
                        contacts,
                        colors,
                        settings,
                        np.uint32(color),
                        np.int32(self.shift),
                        np.int32(iteration),
                        grid=self.grid,
                        specializations={REAL: self.real, TEAM: self.team},
                    )
            if self.moving:
                self.bodies(
                    state,
                    carriers,
                    elements,
                    adjacency,
                    contacts,
                    colliders,
                    settings,
                    body_offsets,
                    body_members,
                    body,
                    system,
                )


class ContactDetection(vd.Module):
    """The collider contacts and distances of the vertices, then of the surface faces and edges; with self-contact
    the surface trees refit a height at a time and the self pairs and distances of both; the attachments' records;
    then the vertices' bounds from them all, which also pull back predict's initial guesses."""

    def __init__(self, real, tier: DeformableTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.world_faces = max(tier.faces, 1)
        self.world_edges = max(tier.edges, 1)

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        elements: ElementRows,
        adjacency: VertexElements,
        colliders: ColliderRows,
        ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        surface: SurfaceRows,
        contacts: VertexContacts,
        worlds: vd.TensorView[REAL, (vd.dyn, WORLD_FIELDS), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read],
    ) -> None:
        tier = self.tier
        w = tier.worlds
        particles = np.uint32(tier.all_particles)
        faces = np.uint32(w * tier.faces)
        edges = np.uint32(w * tier.edges)
        first_row = np.uint32(tier.first_row)
        world_colliders = np.uint32(tier.colliders.colliders)
        world_blocks = np.uint32(tier.blocks)
        detect_contacts(
            state.previous,
            model.pinned,
            model.block,
            colliders,
            ignores,
            contacts,
            worlds,
            settings,
            particles,
            np.uint32(tier.particles),
            world_colliders,
            world_blocks,
            grid=_groups(tier.all_particles, CONTACT_LANES),
            specializations={REAL: self.real},
        )
        surfaces = w * (tier.faces + tier.edges)
        if surfaces:
            detect_surface_contacts(
                state.previous,
                elements.vertices,
                model.block,
                colliders,
                ignores,
                contacts,
                settings,
                first_row,
                faces,
                edges,
                particles,
                np.uint32(self.world_faces),
                np.uint32(self.world_edges),
                world_colliders,
                world_blocks,
                grid=_groups(surfaces, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        if tier.self_contact:
            for height in range(tier.heights):
                refit_surface(
                    state.previous,
                    elements.vertices,
                    surface,
                    first_row,
                    np.uint32(height),
                    grid=_groups(w * tier.nodes, CONTACT_LANES),
                    specializations={REAL: self.real},
                )
            detect_self_vertices(
                state.previous,
                elements.vertices,
                surface,
                contacts,
                settings,
                model.block,
                first_row,
                faces,
                particles,
                world_blocks,
                grid=_groups(tier.all_particles, CONTACT_LANES),
                specializations={REAL: self.real},
            )
            detect_self_surfaces(
                state.previous,
                elements.vertices,
                surface,
                contacts,
                settings,
                model.block,
                first_row,
                faces,
                edges,
                particles,
                world_blocks,
                grid=_groups(surfaces, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        if tier.attachments:
            write_attachments(
                attachments,
                colliders.spans,
                contacts,
                np.uint32(w * tier.attachments),
                grid=_groups(w * tier.attachments, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        bound_vertices(
            state.x,
            state.previous,
            model,
            adjacency,
            contacts.bounds,
            colliders,
            ignores,
            worlds,
            settings,
            particles,
            np.uint32(tier.particles),
            world_colliders,
            world_blocks,
            np.int32(tier.shift),
            grid=_groups(tier.all_particles, VBD_LANES),
            specializations={REAL: self.real},
        )


class VbdSubstep(vd.Module):
    """One substep of every world: the colliders' frames over it, predict, the carried particles moved with their
    carriers, damping's move of the inertial targets, the contact detection, the sweeps, integrate, with
    `options.reactions` the colliders' reactions, and the colliders moved on to where the next substep starts.
    With reactions the responding systems start from the last substep's displacement after the detection, which
    their rooms need, step in the sweeps (`VbdIterations`) and take their steps as velocity after them. A Program unrolls its launches and its compile grows with them, so the host runs the substeps
    rather than one Program unrolling them all. The detection reads the substep's start positions, which predict
    writes, and pulls back predict's initial guess, so it runs between them; the carried particles move before it,
    so their surfaces are detected where their carriers take them."""

    def __init__(self, real, tier: DeformableTier, options: VbdOptions) -> None:
        super().__init__()
        self.real = real
        self.tier = tier
        self.reacting = bool(options.reactions) and tier.colliders.colliders > 0
        self.moving = self.reacting and tier.colliders.bodies > 0
        self.body_grid = _groups(
            max(tier.worlds * tier.colliders.bodies, tier.slots), CONTACT_LANES
        )
        self.detection = ContactDetection(real, tier)
        self.warm = BodyPass(real, tier, warm=True)
        self.sweeps = VbdIterations(
            real, tier, options.iterations, options.solve_team(), self.moving
        )

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        carriers: Carriers,
        elements: ElementRows,
        adjacency: VertexElements,
        colors: ColorRows,
        colliders: ColliderRows,
        ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        surface: SurfaceRows,
        contacts: VertexContacts,
        worlds: vd.TensorView[REAL, (vd.dyn, WORLD_FIELDS), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read],
        partials: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        factor: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
        impulses: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        body: BodyRows,
        system: SystemRows,
    ) -> None:
        tier = self.tier
        w = tier.worlds
        count = np.uint32(tier.all_particles)
        grid = _groups(tier.all_particles, PARTICLE_LANES)
        slots = tier.slots
        slot_grid = _groups(slots, CONTACT_LANES)
        bodies_count = w * tier.colliders.bodies
        if slots:
            span_colliders(
                colliders,
                settings,
                np.uint32(slots),
                grid=slot_grid,
                specializations={REAL: self.real},
            )
        if self.moving:
            begin_body_steps(
                bodies,
                body_offsets,
                body_members,
                body,
                system,
                settings,
                np.uint32(bodies_count),
                np.uint32(slots),
                np.uint32(tier.colliders.bodies),
                np.uint32(tier.colliders.colliders),
                grid=self.body_grid,
                specializations={REAL: self.real},
            )
        predict_particles(
            state,
            model,
            worlds,
            settings,
            count,
            np.uint32(tier.particles),
            grid=grid,
            specializations={REAL: self.real},
        )
        if slots:
            carry_particles(
                state,
                carriers,
                colliders.spans,
                count,
                grid=_groups(tier.all_particles, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        damp_targets(
            state,
            model,
            elements,
            adjacency,
            settings,
            count,
            grid=_groups(tier.all_particles, VBD_LANES),
            specializations={REAL: self.real},
        )
        self.detection(
            state,
            model,
            elements,
            adjacency,
            colliders,
            ignores,
            surface,
            contacts,
            worlds,
            settings,
            attachments,
        )
        if self.moving:
            self.warm(
                state,
                carriers,
                elements,
                adjacency,
                contacts,
                colliders,
                settings,
                body_offsets,
                body_members,
                body,
                system,
            )
        self.sweeps(
            state,
            model,
            carriers,
            elements,
            adjacency,
            contacts,
            colors,
            colliders,
            settings,
            body_offsets,
            body_members,
            body,
            system,
        )
        integrate_particles(
            state,
            model,
            settings,
            count,
            grid=grid,
            specializations={REAL: self.real},
        )
        if self.reacting:
            groups = _groups(tier.all_particles, REACTION_LANES)
            delivery_partials(
                state,
                model,
                elements,
                adjacency,
                contacts,
                settings,
                partials,
                count,
                np.int32(tier.shift),
                grid=groups,
                specializations={REAL: self.real},
            )
            delivery_factor(
                partials,
                factor,
                np.uint32(tier.particles // REACTION_LANES),
                grid=(w, 1, 1),
                specializations={REAL: self.real},
            )
            collider_reactions(
                state.x,
                state.previous,
                elements.vertices,
                contacts,
                colliders,
                settings,
                factor,
                body.slots,
                impulses,
                reactions,
                np.uint32(tier.first_row),
                np.uint32(w * tier.faces),
                count,
                np.uint32(tier.particles),
                np.uint32(tier.faces),
                np.uint32(tier.edges),
                np.uint32(tier.colliders.colliders),
                grid=(slots, 1, 1),
                specializations={REAL: self.real},
            )
            carried_reactions(
                state,
                elements,
                adjacency,
                contacts,
                carriers,
                colliders,
                settings,
                impulses,
                reactions,
                np.uint32(tier.particles),
                np.uint32(tier.colliders.colliders),
                np.int32(tier.shift),
                grid=(slots, 1, 1),
                specializations={REAL: self.real},
            )
            if self.moving:
                take_body_steps(
                    colliders,
                    body_offsets,
                    body_members,
                    bodies,
                    body,
                    settings,
                    np.uint32(bodies_count),
                    grid=_groups(bodies_count, CONTACT_LANES),
                    specializations={REAL: self.real},
                )
                take_systems(
                    system,
                    settings,
                    np.uint32(bodies_count),
                    grid=_groups(bodies_count, CONTACT_LANES),
                    specializations={REAL: self.real},
                )
        if slots:
            advance_colliders(
                colliders,
                np.uint32(slots),
                grid=slot_grid,
                specializations={REAL: self.real},
            )
