"""Vertex Block Descent (Chen et al., SIGGRAPH 2024), the block descent solver family (architecture.md 7.2), over
the particle DoF kind (`particles.py`) and the element kinds of `elements.py`.

A substep predicts, runs a fixed number of iterations, each one Gauss-Seidel sweep over the cooked colors with one
invocation per vertex of the color, then takes velocities from the positions. A vertex lowers its local
incremental potential `m / (2 h^2) |x - y|^2` plus its elements' energies and its contacts' (`deformable_contact.py`)
with one backtracked Newton step on its own 3x3 system, kept within its displacement bound, so every sweep lowers
the substep's potential and nothing passes through a collider. A color's vertices share no element, so they step
independently and every sum is a gather over the vertex's cooked element list, with no float atomics.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Sequence

import numpy as np
import vernon_dsl as vd

from .deformable_contact import (
    ATTACH_COLLIDER,
    ATTACH_FIELDS,
    ATTACH_VERTEX,
    ATTACHMENT,
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BOUND,
    BOUND_CARRIER,
    BOUND_CONTACTS,
    BOUND_FIELDS,
    BOUND_SELF,
    BOUND_SHARE,
    BOUND_SHIFT,
    CONTACT_COLLIDER,
    CONTACT_FIELDS,
    CONTACT_KIND,
    CONTACT_LANES,
    NO_COLLIDERS,
    REACTION_LANES,
    REACTION_LEVELS,
    SPAN_END,
    SPAN_FIELDS,
    UNBOUNDED,
    VERTEX_CONTACTS,
    Attachment,
    ColliderCapacity,
    ColliderMesh,
    ColliderRows,
    VertexContacts,
    advance_colliders,
    attachment_row,
    bounded_step,
    clear_reactions,
    collider_tables,
    detect_contacts,
    detect_surface_contacts,
    displacement,
    friction_change,
    friction_terms,
    normal_force,
    offset_change,
    offset_terms,
    pose_row,
    respond_colliders,
    span_colliders,
    start_frame,
    surface_primitives,
    to_local,
    write_attachments,
)
from .deformable_cook import (
    HINGES,
    KINDS,
    RODS,
    SPRINGS,
    TETS,
    TRIANGLES,
    CookedDeformables,
    vertex_adjacency,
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
from .model import FLAT_GROUND, Plane
from .particles import (
    PARTICLE_LANES,
    PARTICLE_SETTINGS,
    SET_CHEBYSHEV,
    SET_CONTACT,
    SET_CONTACT_QUERY,
    SET_CONTACT_RADIUS,
    SET_CONTACT_STIFFNESS,
    SET_DECAY,
    SET_FRICTION,
    SET_FRICTION_SPEED,
    SET_GRAVITY,
    SET_PLANE_NORMAL,
    SET_PLANE_OFFSET,
    SET_STEP,
    ParticleModel,
    ParticleState,
    fixed,
    integrate_particles,
    predict_particles,
)
from .self_contact import (
    EDGE_FIELDS,
    FACE_FIELDS,
    CookedSurface,
    SurfaceRows,
    attachment_pull,
    contact_energies,
    cook_surface,
    detect_self_surfaces,
    detect_self_vertices,
    refit_surface,
    surface_pair_shift,
    vertex_contact_change,
    vertex_contact_terms,
    vertex_pair_shift,
)
from .spatial import REAL
from .template import GRAVITY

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
RECORD_FIELDS = max(
    SPRING_FIELDS, TRIANGLE_FIELDS, HINGE_FIELDS, TET_FIELDS, ROD_FIELDS
)
KIND_OFFSETS = len(ROW_KINDS) + 1


@vd.params
class ElementRows:
    """Every element's vertices (unused corners 0) and record (unused fields 0), each kind's a range of rows."""

    vertices: vd.TensorView[vd.i32, (vd.dyn, ELEMENT_CORNERS), vd.read]
    records: vd.TensorView[REAL, (vd.dyn, RECORD_FIELDS), vd.read]


@vd.params
class VertexElements:
    """A CSR over particles of (row, corner, the row's vertices) entries, each vertex's grouped by kind: vertex `i`'s
    entries of the `k`-th of `ROW_KINDS` are `entries[offsets[i, k]:offsets[i, k + 1]]`. An entry repeats its row's
    vertices so that the solve reads the corners' positions with the entry rather than after it."""

    offsets: vd.TensorView[vd.i32, (vd.dyn, KIND_OFFSETS), vd.read]
    entries: vd.TensorView[vd.i32, (vd.dyn, ENTRY_FIELDS), vd.read]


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
def vertex_start(
    state, model, adjacency, contacts, color_vertices, settings, first, count, k
):
    """The `k`-th vertex `i` of the color's `count` from `first`: whether it steps, its position, its position where
    the substep started, its inertial target, its inertia `m / h^2` and its items (`item_count`)."""
    live = k < vd.i32(count)
    i = 0
    if live:
        i = color_vertices[vd.i32(first) + k]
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
    color_vertices: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    first: vd.u32,
    count: vd.u32,
    shift: vd.i32,
    iteration: vd.i32,
    lid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    """One VBD step of each vertex of a color, the `count` vertices from `first` in `color_vertices`: a Newton step
    on the vertex's local potential, cut to the vertex's displacement bound, then halved until the potential does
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
        color_vertices,
        settings,
        first,
        count,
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
    color_vertices: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    first: vd.u32,
    count: vd.u32,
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
        color_vertices,
        settings,
        first,
        count,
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
    adjacency: VertexElements,
    bounds: vd.TensorView[REAL, (vd.dyn, BOUND_FIELDS), vd.read_write],
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read],
    roots: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    tree_bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    collider_count: vd.u32,
    shift: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each vertex's displacement bound and its center, then its initial guess pulled back within it. The vertex's
    carrier is the collider nearest the vertex or its surface faces and edges, at the least distance `d` the
    detection wrote; the bound is centered where the carrier's motion takes the vertex's start, so a pushed vertex
    keeps up. Every other collider whose root box lies within the query radius, and the ground when it collides,
    moves relative to the carrier by up to `m` at the vertex, so the radius is `BOUND_SHARE d - m`: relative to each,
    a vertex then moves at most `BOUND_SHARE d`, and its faces' and edges' points, which move by blends of their
    vertices' motion, as much. The least self distance (`self_contact.py`) takes `d`'s place when it is less, with
    the carrier's own motion in `m`, since the other side's vertices may have another carrier or none; they are
    bounded alike, and with `BOUND_SHARE` below 1/2 the two sides do not close the gap. It writes only vertex rows,
    so the face and edge rows it reads stay the detection's."""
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
            carried = displacement(spans[k], p)
        relative = query * 0.0
        if settings[SET_CONTACT] > 0.0:
            relative = vd.sqrt(vd.dot(carried, carried))
        for c in range(vd.i32(collider_count)):
            root = roots[c]
            if c != k and root[0] < root[1]:
                r0, r1, r2, origin = start_frame(spans[c])
                local = to_local(r0, r1, r2, origin, p)
                box = tree_bounds[root[0]]
                low = vd.Vector([box[0], box[1], box[2]])
                high = vd.Vector([box[3], box[4], box[5]])
                outside = local - vd.clamp(local, low, high)
                if vd.dot(outside, outside) <= query * query:
                    apart = carried - displacement(spans[c], p)
                    relative = vd.max(relative, vd.sqrt(vd.dot(apart, apart)))
        bound = vd.max(BOUND_SHARE * nearest - relative, 0.0)
        if closest < nearest:
            drift = vd.max(relative, vd.sqrt(vd.dot(carried, carried)))
            bound = vd.min(bound, vd.max(BOUND_SHARE * closest - drift, 0.0))
        bounds[i, BOUND] = bound
        for a in vd.static(range(3)):
            bounds[i, BOUND_SHIFT + a] = carried[a]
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
    factor: vd.TensorView[REAL, (1,), vd.read_write],
    count: vd.u32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The share of the contact forces `R` that the substep delivered as momentum `D`, `D.R / |R|^2` in [0, 1]. The
    sweeps stop before an impact's impulse spreads through a sheet, and the momentum it does not reach is lost from
    the deformables, so the contact forces overstate their impulse, at a cloth's impact by a factor of 2; a collider
    handed them gains energy. Both sums take every vertex, so the factor is one for all colliders; at rest it is 1."""
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    total = partials[0] * 0.0
    k = vd.i32(lane)
    while k < vd.i32(count):
        total = total + partials[k]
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
        vd.scatter(factor, (0,), share)


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def collider_reactions(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    contacts: VertexContacts,
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    factor: vd.TensorView[REAL, (1,), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    first_row: vd.u32,
    faces: vd.u32,
    particles: vd.u32,
    rows: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider's impulse over the substep from the deformables' contacts with it, at `x` with friction from
    the substep's `starts`, scaled by the delivered share (`delivery_factor`): the torque about its origin where the
    substep ends, then the force, in `impulses` and added to `reactions`. A workgroup per collider; each lane sums
    its rows in a fixed order and the lanes' sums reduce in a fixed tree, so the sum does not depend on
    scheduling."""
    c = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(REACTION_LANES, 6))
    h = settings[SET_STEP]
    source = REAL(c)
    origin = vd.Vector(
        [
            spans[c, SPAN_END + 9],
            spans[c, SPAN_END + 10],
            spans[c, SPAN_END + 11],
        ]
    )
    torque = origin * 0.0
    force = origin * 0.0
    still = origin * 0.0
    r = vd.i32(lane)
    while r < vd.i32(rows):
        count = vd.i32(contacts.bounds[r, BOUND_CONTACTS])
        if r < vd.i32(particles):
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
        else:
            s = r - vd.i32(particles)
            row = vd.i32(first_row) + s
            x0 = x[corners[row, 0]]
            x1 = x[corners[row, 1]]
            x2 = x[corners[row, 2]]
            m0 = x0 - starts[corners[row, 0]]
            m1 = x1 - starts[corners[row, 1]]
            m2 = x2 - starts[corners[row, 2]]
            for k in range(count):
                record = contacts.records[r, k]
                if (
                    record[CONTACT_COLLIDER] > source - 0.5
                    and record[CONTACT_COLLIDER] < source + 0.5
                ):
                    d, n, w, _delta, moved = surface_pair_shift(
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
                    point = w[0] * x0 + w[1] * x1 + w[2] * x2 - d * n
                    torque = torque + vd.cross(point - origin, push)
        r += REACTION_LANES
    partial[lane] = vd.Vector([torque, force])
    vd.workgroup_barrier()
    for level in vd.static(range(REACTION_LEVELS)):
        width = vd.u32((REACTION_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        total = h * factor[0] * partial[0]
        for k in vd.static(range(6)):
            impulses[c, k] = total[k]
            reactions[c, k] = reactions[c, k] + total[k]


def _groups(count: int, lanes: int) -> tuple[int, int, int]:
    return (max(-(-count // lanes), 1), 1, 1)


def solve_team() -> int:
    """The solve's lanes per vertex on the current device: one on the CPU, whose lanes run in turn, so a team only
    adds turns."""
    session = vd.current_session()
    return 1 if session is not None and session.arch == vd.cpu else GPU_TEAM


class VbdIterations(vd.Module):
    """`iterations` sweeps over the colors, each color one launch over its vertices, `team` lanes per vertex."""

    def __init__(
        self,
        real,
        color_offsets: np.ndarray,
        iterations: int,
        shift: int,
        team: int,
    ) -> None:
        super().__init__()
        self.real = real
        self.iterations = int(iterations)
        self.shift = int(shift)
        self.team = int(team)
        lanes = LONE_LANES if self.team == 1 else VBD_LANES // self.team
        self.colors = tuple(
            (int(first), int(last - first), _groups(int(last - first), lanes))
            for first, last in zip(
                color_offsets[:-1], color_offsets[1:], strict=True
            )
            if last > first
        )

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        elements: ElementRows,
        adjacency: VertexElements,
        contacts: VertexContacts,
        color_vertices: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    ) -> None:
        for iteration in range(self.iterations):
            for first, count, grid in self.colors:
                if self.team == 1:
                    solve_color_alone(
                        state,
                        model,
                        elements,
                        adjacency,
                        contacts,
                        color_vertices,
                        settings,
                        np.uint32(first),
                        np.uint32(count),
                        np.int32(self.shift),
                        np.int32(iteration),
                        grid=grid,
                        specializations={REAL: self.real},
                    )
                else:
                    solve_color(
                        state,
                        model,
                        elements,
                        adjacency,
                        contacts,
                        color_vertices,
                        settings,
                        np.uint32(first),
                        np.uint32(count),
                        np.int32(self.shift),
                        np.int32(iteration),
                        grid=grid,
                        specializations={REAL: self.real, TEAM: self.team},
                    )


@dataclass(frozen=True)
class ContactLayout:
    """The contact table's rows: `particles` vertices', then `faces` surface faces' and `edges` surface edges',
    whose corners are the element rows from `first_row`; and the collider and attachment counts."""

    particles: int
    first_row: int
    faces: int
    edges: int
    colliders: int
    attachments: int

    @property
    def shift(self) -> int:
        """A surface element row's contact row less the row."""
        return self.particles - self.first_row

    @property
    def rows(self) -> int:
        return self.particles + self.faces + self.edges


class ContactDetection(vd.Module):
    """The collider contacts and distances of the vertices, then of the surface faces and edges; with self-contact
    the surface tree refit a depth at a time over `levels` (`CookedSurface`) and the self pairs and distances of
    both; the attachments' records; then the vertices' bounds from them all, which also pull back predict's initial
    guesses."""

    def __init__(
        self, real, layout: ContactLayout, levels: np.ndarray | None
    ) -> None:
        super().__init__()
        self.real = real
        self.layout = layout
        self.levels = None
        if levels is not None:
            self.levels = tuple(
                (int(k), int(n))
                for k, n in zip(levels[:-1], np.diff(levels), strict=True)
            )

    def forward(
        self,
        state: ParticleState,
        elements: ElementRows,
        adjacency: VertexElements,
        colliders: ColliderRows,
        surface: SurfaceRows,
        contacts: VertexContacts,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read],
    ) -> None:
        layout = self.layout
        count = np.uint32(layout.particles)
        detect_contacts(
            state.previous,
            colliders,
            contacts,
            settings,
            count,
            np.uint32(layout.colliders),
            grid=_groups(layout.particles, CONTACT_LANES),
            specializations={REAL: self.real},
        )
        if layout.faces + layout.edges:
            detect_surface_contacts(
                state.previous,
                elements.vertices,
                colliders,
                contacts,
                settings,
                np.uint32(layout.first_row),
                np.uint32(layout.faces),
                np.uint32(layout.edges),
                count,
                np.uint32(layout.colliders),
                grid=_groups(layout.faces + layout.edges, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        if self.levels is not None:
            for first, size in self.levels:
                refit_surface(
                    state.previous,
                    elements.vertices,
                    surface,
                    np.uint32(layout.first_row),
                    np.uint32(first),
                    np.uint32(size),
                    grid=_groups(size, CONTACT_LANES),
                    specializations={REAL: self.real},
                )
            detect_self_vertices(
                state.previous,
                elements.vertices,
                surface,
                contacts,
                settings,
                np.uint32(layout.first_row),
                np.uint32(layout.faces),
                count,
                grid=_groups(layout.particles, CONTACT_LANES),
                specializations={REAL: self.real},
            )
            detect_self_surfaces(
                state.previous,
                elements.vertices,
                surface,
                contacts,
                settings,
                np.uint32(layout.first_row),
                np.uint32(layout.faces),
                np.uint32(layout.edges),
                count,
                grid=_groups(layout.faces + layout.edges, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        if layout.attachments:
            write_attachments(
                attachments,
                colliders.spans,
                contacts,
                np.uint32(layout.attachments),
                grid=_groups(layout.attachments, CONTACT_LANES),
                specializations={REAL: self.real},
            )
        bound_vertices(
            state.x,
            state.previous,
            adjacency,
            contacts.bounds,
            colliders.spans,
            colliders.roots,
            colliders.bounds,
            settings,
            count,
            np.uint32(layout.colliders),
            np.int32(layout.shift),
            grid=_groups(layout.particles, VBD_LANES),
            specializations={REAL: self.real},
        )


class VbdSubstep(vd.Module):
    """One substep: the colliders' frames over it, predict, damping's move of the inertial targets when an element
    damps, the contact detection when anything collides, the sweeps, integrate, the colliders' reactions when
    `reacting` and the `bodies` responding bodies' response to them, and the colliders moved on to where the next
    substep starts. A Program unrolls its launches and its compile grows with them, so the host runs the substeps
    rather than one Program unrolling them all. The detection reads the substep's start positions, which
    predict writes, and pulls back predict's initial guess, so it runs between them."""

    def __init__(
        self,
        real,
        color_offsets: np.ndarray,
        iterations: int,
        layout: ContactLayout,
        levels: np.ndarray | None,
        colliding: bool,
        damped: bool,
        reacting: bool,
        bodies: int,
        team: int,
    ) -> None:
        super().__init__()
        self.real = real
        self.layout = layout
        self.bodies = bodies
        self.particles = layout.particles
        self.collider_count = layout.colliders
        self.colliding = bool(colliding)
        self.damped = bool(damped)
        self.reacting = bool(reacting) and layout.colliders > 0
        self.detection = ContactDetection(real, layout, levels)
        self.sweeps = VbdIterations(
            real, color_offsets, iterations, layout.shift, team
        )

    def forward(
        self,
        state: ParticleState,
        model: ParticleModel,
        elements: ElementRows,
        adjacency: VertexElements,
        colliders: ColliderRows,
        surface: SurfaceRows,
        contacts: VertexContacts,
        color_vertices: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read],
        partials: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        factor: vd.TensorView[REAL, (1,), vd.read_write],
        impulses: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
    ) -> None:
        count = np.uint32(self.particles)
        grid = _groups(self.particles, PARTICLE_LANES)
        colliders_count = np.uint32(self.collider_count)
        collider_grid = _groups(self.collider_count, CONTACT_LANES)
        if self.collider_count:
            span_colliders(
                colliders,
                settings,
                colliders_count,
                grid=collider_grid,
                specializations={REAL: self.real},
            )
        predict_particles(
            state,
            model,
            settings,
            count,
            grid=grid,
            specializations={REAL: self.real},
        )
        if self.damped:
            damp_targets(
                state,
                model,
                elements,
                adjacency,
                settings,
                count,
                grid=_groups(self.particles, VBD_LANES),
                specializations={REAL: self.real},
            )
        if self.colliding:
            self.detection(
                state,
                elements,
                adjacency,
                colliders,
                surface,
                contacts,
                settings,
                attachments,
            )
        self.sweeps(
            state,
            model,
            elements,
            adjacency,
            contacts,
            color_vertices,
            settings,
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
            layout = self.layout
            groups = _groups(self.particles, REACTION_LANES)
            delivery_partials(
                state,
                model,
                elements,
                adjacency,
                contacts,
                settings,
                partials,
                count,
                np.int32(layout.shift),
                grid=groups,
                specializations={REAL: self.real},
            )
            delivery_factor(
                partials,
                factor,
                np.uint32(groups[0]),
                grid=(1, 1, 1),
                specializations={REAL: self.real},
            )
            collider_reactions(
                state.x,
                state.previous,
                elements.vertices,
                contacts,
                colliders.spans,
                settings,
                factor,
                impulses,
                reactions,
                np.uint32(layout.first_row),
                np.uint32(layout.faces),
                count,
                np.uint32(layout.rows),
                grid=(layout.colliders, 1, 1),
                specializations={REAL: self.real},
            )
            if self.bodies:
                respond_colliders(
                    impulses,
                    colliders,
                    body_offsets,
                    body_members,
                    bodies,
                    settings,
                    np.uint32(self.bodies),
                    grid=_groups(self.bodies, CONTACT_LANES),
                    specializations={REAL: self.real},
                )
        if self.collider_count:
            advance_colliders(
                colliders,
                colliders_count,
                grid=collider_grid,
                specializations={REAL: self.real},
            )


@dataclass(frozen=True)
class VbdOptions:
    """`substeps` per step and a fixed `iterations` per substep. The ground is a plane (None for none); it and the
    colliders hold a vertex with an offset energy of stiffness `contact_stiffness` (N/m per contact) within
    `contact_radius`, and `friction` smoothed below `friction_speed` (m/s). A vertex moves at most `BOUND_SHARE` of
    its distance to the nearest surface within `contact_query` per substep, so where anything collides no vertex
    moves faster than `BOUND_SHARE contact_query / h`. `drag` (1/s) is air drag on every particle's velocity.
    `chebyshev` is the spectral radius estimate in [0, 1) of the sweeps' Chebyshev acceleration, 0 for none.
    `self_contact` makes the deformable surfaces collide with themselves and each other (`self_contact.py`), so
    every surface vertex is bounded by its distance to its surface's other primitives, near or not to a collider.
    `reactions` sums each collider's impulse from the deformables over a step (`DeformableWorld.reactions`). `team` is the solve's lanes per vertex, None for the device's (`solve_team`)."""

    substeps: int = 10
    iterations: int = 10
    gravity: tuple[float, float, float] = (0.0, 0.0, -GRAVITY)
    drag: float = 0.0
    ground: Plane | None = FLAT_GROUND
    contact_stiffness: float = 1.0e4
    contact_radius: float = 0.005
    contact_query: float = 0.05
    friction: float = 0.5
    friction_speed: float = 0.01
    chebyshev: float = 0.0
    self_contact: bool = False
    reactions: bool = False
    team: int | None = None


_NUMPY = {vd.f64: np.float64, vd.f32: np.float32}


def pack_elements(
    cooked: CookedDeformables, faces: np.ndarray, edges: np.ndarray
):
    """The solve's tables (`ElementRows`, `VertexElements`) from the cooked per-kind ones and the colliding surface
    `faces` and `edges`: the row vertices and records, each kind's first row, and the per-vertex CSR offsets and
    entries."""
    n = cooked.particles
    corners = {
        **{kind: cooked.elements[kind] for kind in SOLVE_KINDS},
        SURFACE_FACES: faces,
        SURFACE_EDGES: edges,
    }
    adjacency = {
        **{kind: cooked.adjacency[kind] for kind in SOLVE_KINDS},
        SURFACE_FACES: vertex_adjacency(faces, n),
        SURFACE_EDGES: vertex_adjacency(edges, n),
    }
    counts = [corners[kind].shape[0] for kind in ROW_KINDS]
    first_rows = dict(
        zip(
            ROW_KINDS,
            np.concatenate([[0], np.cumsum(counts)[:-1]]).astype(int).tolist(),
            strict=True,
        )
    )
    vertices = np.zeros((sum(counts), ELEMENT_CORNERS), dtype=np.int32)
    records = np.zeros((sum(counts), RECORD_FIELDS))
    per_vertex = np.zeros((n, len(ROW_KINDS)), dtype=np.int64)
    keys, rows = [], []
    for k, kind in enumerate(ROW_KINDS):
        first = first_rows[kind]
        elements = corners[kind]
        vertices[first : first + elements.shape[0], : elements.shape[1]] = (
            elements
        )
        if kind in SOLVE_KINDS:
            records[
                first : first + elements.shape[0],
                : cooked.records[kind].shape[1],
            ] = cooked.records[kind]
        offsets, entries = adjacency[kind]
        per_vertex[:, k] = np.diff(offsets)
        keys.append(
            np.repeat(np.arange(n) * len(ROW_KINDS) + k, per_vertex[:, k])
        )
        rows.append(entries.reshape(-1, 2) + np.array([first, 0]))
    order = np.argsort(np.concatenate(keys), kind="stable")
    pairs = np.concatenate(rows).reshape(-1, 2)[order]
    entries = np.concatenate([pairs, vertices[pairs[:, 0]]], axis=1)
    ends = np.cumsum(per_vertex.ravel()).reshape(n, len(ROW_KINDS))
    offsets = np.zeros((n, KIND_OFFSETS), dtype=np.int64)
    offsets[:, :-1] = ends - per_vertex
    offsets[:, -1] = ends[:, -1]
    return vertices, records, first_rows, offsets, entries


_DAMPING_COLUMNS = {
    SPRINGS: SPRING_DAMPING,
    TRIANGLES: TRI_DAMPING,
    HINGES: HINGE_DAMPING,
    TETS: TET_DAMPING,
    RODS: ROD_DAMPING,
}


@dataclass(frozen=True)
class DeformablePlan:
    """A deformable world's element and surface tables and the specialization of its substep, all on the host, so a
    Program cooks without a device or any collider (`substep`) and a world fills its storages from them."""

    cooked: CookedDeformables
    options: VbdOptions
    capacity: ColliderCapacity
    surface_cook: CookedSurface | None
    first_rows: dict
    layout: ContactLayout
    vertices: np.ndarray
    records: np.ndarray
    offsets: np.ndarray
    entries: np.ndarray
    colliding: bool
    damped: bool
    team: int

    @property
    def body_count(self) -> int:
        return self.capacity.bodies

    def substep(self, real) -> "VbdSubstep":
        s = self.surface_cook
        return VbdSubstep(
            real,
            self.cooked.color_offsets,
            self.options.iterations,
            self.layout,
            s.levels if s else None,
            self.colliding,
            self.damped,
            self.options.reactions,
            self.body_count,
            self.team,
        )


def plan_deformables(
    cooked: CookedDeformables,
    options: VbdOptions,
    capacity: ColliderCapacity = NO_COLLIDERS,
) -> DeformablePlan:
    """`DeformableWorld`'s plan for colliders, bodies and attachments up to `capacity`."""
    n = cooked.particles
    # Against the ground alone a face or an edge cannot meet the plane before one of its vertices does.
    faces, edges = (
        np.zeros((0, 3), dtype=np.int64),
        np.zeros((0, 2), dtype=np.int64),
    )
    if capacity.colliders or options.self_contact:
        faces, edges = surface_primitives(cooked)
    s = None
    if options.self_contact and faces.shape[0]:
        s = cook_surface(
            cooked.positions, faces, edges, cooked.elements[TRIANGLES].shape[0]
        )
    vertices, records, first_rows, offsets, entries = pack_elements(
        cooked, faces, edges
    )
    layout = ContactLayout(
        n,
        first_rows[SURFACE_FACES],
        faces.shape[0],
        edges.shape[0],
        capacity.colliders,
        capacity.attachments,
    )
    team = solve_team() if options.team is None else options.team
    if team < 1 or team > VBD_LANES or team & (team - 1):
        raise ValueError(
            f"the solve's team is a power of two up to {VBD_LANES} lanes, not {team}"
        )
    return DeformablePlan(
        cooked=cooked,
        options=options,
        capacity=capacity,
        surface_cook=s,
        first_rows=first_rows,
        layout=layout,
        vertices=vertices,
        records=records,
        offsets=offsets,
        entries=entries,
        colliding=options.ground is not None
        or capacity.colliders > 0
        or s is not None,
        damped=any(
            np.any(cooked.records[kind][:, column] > 0.0)
            for kind, column in _DAMPING_COLUMNS.items()
        ),
        team=team,
    )


def _check_attachments(
    table: np.ndarray, particles: int, colliders: int
) -> None:
    held = table[table[:, ATTACH_COLLIDER] >= 0]
    vertices = held[:, ATTACH_VERTEX].astype(np.int64)
    if np.unique(vertices).size != vertices.size:
        raise ValueError("a vertex has at most one attachment")
    if np.any(vertices >= particles) or np.any(
        held[:, ATTACH_COLLIDER] >= colliders
    ):
        raise ValueError(
            "an attachment names a vertex or a collider that does not exist"
        )


def particle_settings(options: VbdOptions, h: float) -> np.ndarray:
    """The `settings` row (`SET_*`) for substeps of `h` seconds."""
    o = options
    values = np.zeros(PARTICLE_SETTINGS)
    values[SET_STEP] = h
    values[SET_GRAVITY : SET_GRAVITY + 3] = o.gravity
    if o.ground is not None:
        normal = np.asarray(o.ground.normal, dtype=np.float64)
        values[SET_PLANE_NORMAL : SET_PLANE_NORMAL + 3] = (
            normal / np.linalg.norm(normal)
        )
        values[SET_PLANE_OFFSET] = o.ground.offset
        values[SET_CONTACT] = 1.0
    values[SET_CONTACT_STIFFNESS] = o.contact_stiffness
    values[SET_CONTACT_RADIUS] = o.contact_radius
    values[SET_CONTACT_QUERY] = o.contact_query
    values[SET_FRICTION] = o.friction
    values[SET_FRICTION_SPEED] = o.friction_speed
    values[SET_DECAY] = np.exp(-o.drag * h)
    values[SET_CHEBYSHEV] = o.chebyshev
    return values


class DeformableWorld:
    """Cooked deformables on the device, the kinematic colliders they touch and their block descent step. A
    collider's pose is its frame at the start of the next step; a step moves it on by its velocities. The
    `attachments` are rows that `set_attachment` refills or empties. Each of `bodies` lists the colliders of one
    responding body, whose velocities change by its impulses from the deformables each substep
    (`respond_colliders`) when `options.reactions`; its row (`set_body`) holds what it took up since the row was
    written. The tables hold up to `capacity`, by default what the given colliders, bodies and attachments need;
    `set_colliders` replaces the colliders and bodies within it."""

    def __init__(
        self,
        cooked: CookedDeformables,
        real=vd.f64,
        options: VbdOptions | None = None,
        colliders: Sequence[ColliderMesh] = (),
        attachments: Sequence[Attachment] = (),
        bodies: Sequence[Sequence[int]] = (),
        capacity: ColliderCapacity | None = None,
    ) -> None:
        self.cooked = cooked
        self.real = real
        self.options = VbdOptions() if options is None else options
        dtype = _NUMPY[real]
        n = cooked.particles

        def reals(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=dtype)
            )

        def ints(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=np.int32)
            )

        # Storages hold at least one row; the counts and the CSR offsets keep the padding unread.
        def rows(array: np.ndarray) -> np.ndarray:
            return (
                array
                if array.shape[0]
                else np.zeros((1, *array.shape[1:]), dtype=array.dtype)
            )

        self.state = ParticleState(
            x=reals(cooked.positions),
            v=reals(np.zeros((n, 3))),
            previous=reals(cooked.positions),
            inertial=reals(cooked.positions),
            acceleration=reals(np.zeros((n, 3))),
            lagged=reals(cooked.positions),
        )
        self.model = ParticleModel(
            inverse_mass=reals(cooked.inverse_mass), pinned=ints(cooked.pinned)
        )
        if capacity is None:
            capacity = ColliderCapacity.fitting(
                colliders, bodies, len(attachments)
            )
        plan = plan_deformables(cooked, self.options, capacity)
        self.plan = plan
        self.capacity = capacity
        self.surface_cook = plan.surface_cook
        self.first_rows = plan.first_rows
        self.layout = plan.layout
        if len(attachments) > capacity.attachments:
            raise ValueError(
                f"{len(attachments)} attachments exceed the capacity of {capacity.attachments}"
            )
        table = np.array([attachment_row(None)] * capacity.attachments).reshape(
            -1, ATTACH_FIELDS
        )
        table[: len(attachments)] = np.array(
            [attachment_row(a) for a in attachments]
        ).reshape(-1, ATTACH_FIELDS)
        _check_attachments(table, n, len(colliders))
        self.attachments = reals(rows(table))
        self.elements = ElementRows(
            vertices=ints(rows(plan.vertices)),
            records=reals(rows(plan.records)),
        )
        self.adjacency = VertexElements(
            offsets=ints(plan.offsets), entries=ints(rows(plan.entries))
        )
        self.color_vertices = ints(cooked.color_vertices)
        self.settings = vd.storage.zeros(dtype=real, shape=(PARTICLE_SETTINGS,))
        slots = max(capacity.colliders, 1)
        tables = collider_tables(colliders, bodies, capacity)
        self.colliders = ColliderRows(
            vertices=reals(tables["vertices"]),
            triangles=ints(tables["triangles"]),
            sides=reals(tables["sides"]),
            neighbor_offsets=ints(tables["neighbor_offsets"]),
            neighbors=ints(tables["neighbors"]),
            bounds=reals(tables["bounds"]),
            links=ints(tables["links"]),
            roots=ints(tables["roots"]),
            spans=reals(np.zeros((slots, SPAN_FIELDS))),
            motion=reals(
                np.tile(pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1))
            ),
        )
        self.collider_count = len(colliders)
        s = self.surface_cook
        self.surface = SurfaceRows(
            faces=ints(s.face_table if s else np.zeros((1, FACE_FIELDS))),
            edges=ints(s.edge_table if s else np.zeros((1, EDGE_FIELDS))),
            neighbor_offsets=ints(s.neighbor_offsets if s else np.zeros(n + 1)),
            neighbors=ints(rows(s.neighbors) if s else np.zeros(1)),
            bounds=reals(s.bounds if s else np.zeros((1, 6))),
            links=ints(s.links if s else np.zeros((1, 2))),
            refit=ints(s.refit if s else np.zeros(1)),
        )
        unbounded = np.zeros((self.layout.rows, BOUND_FIELDS))
        unbounded[:, BOUND] = UNBOUNDED
        unbounded[:, BOUND_SELF] = UNBOUNDED
        self.contacts = VertexContacts(
            records=reals(
                np.zeros((self.layout.rows, VERTEX_CONTACTS, CONTACT_FIELDS))
            ),
            bounds=reals(unbounded),
        )
        self.colliding = plan.colliding
        self.damped = plan.damped
        team = plan.team
        levels = s.levels if s else None
        self.body_count = len(bodies)
        self.body_offsets = ints(tables["body_offsets"])
        self.body_members = ints(tables["body_members"])
        self.bodies = reals(np.zeros((max(capacity.bodies, 1), BODY_FIELDS)))
        self.substep_module = plan.substep(real)
        # Each collider's impulse from the deformables over the last step: the torque about the collider's origin
        # where each substep ends, then the force, in world axes; `impulses` over the last substep.
        self.reactions = reals(np.zeros((slots, 6)))
        self.impulses = reals(np.zeros((slots, 6)))
        self.delivery_partials = reals(
            np.zeros((_groups(n, REACTION_LANES)[0], 6))
        )
        self.delivery = reals(np.ones(1))
        self.detection_module = ContactDetection(real, self.layout, levels)
        self.sweep_module = VbdIterations(
            real, cooked.color_offsets, 1, self.layout.shift, team
        )
        self.h = 0.0

    def set_colliders(
        self,
        colliders: Sequence[ColliderMesh],
        bodies: Sequence[Sequence[int]] = (),
    ) -> None:
        """Replaces the colliders and the responding bodies within the capacity; every collider starts at the
        identity pose and every body's row is empty, so poses and bodies are set after. Attachments must name
        colliders that remain."""
        tables = collider_tables(colliders, bodies, self.capacity)
        dtype = _NUMPY[self.real]
        for field in ("vertices", "sides", "bounds"):
            getattr(self.colliders, field)[0 : tables[field].shape[0]] = tables[
                field
            ].astype(dtype)
        for field in (
            "triangles",
            "neighbor_offsets",
            "neighbors",
            "links",
            "roots",
        ):
            getattr(self.colliders, field)[0 : tables[field].shape[0]] = tables[
                field
            ].astype(np.int32)
        slots = max(self.capacity.colliders, 1)
        self.colliders.motion[0:slots] = np.tile(
            pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1)
        ).astype(dtype)
        self.body_offsets[0 : tables["body_offsets"].shape[0]] = tables[
            "body_offsets"
        ]
        self.body_members[0 : tables["body_members"].shape[0]] = tables[
            "body_members"
        ]
        self.bodies[0 : max(self.capacity.bodies, 1)] = np.zeros(
            (max(self.capacity.bodies, 1), BODY_FIELDS), dtype
        )
        self.collider_count = len(colliders)
        self.body_count = len(bodies)
        _check_attachments(
            self.attachments.to_numpy()[: self.layout.attachments].astype(
                np.float64
            ),
            self.cooked.particles,
            self.collider_count,
        )

    def set_collider_pose(
        self,
        index: int,
        position,
        orientation=(1.0, 0.0, 0.0, 0.0),
        linear=(0.0, 0.0, 0.0),
        angular=(0.0, 0.0, 0.0),
    ) -> None:
        """Collider `index`'s frame, (w, x, y, z) orientation, and linear and angular velocity (world frame)."""
        row = pose_row(position, orientation, linear, angular)
        self.colliders.motion[index : index + 1] = row[None].astype(
            _NUMPY[self.real]
        )

    def set_body(
        self, index: int, mass: float, inertia, center, linear=(0.0, 0.0, 0.0)
    ) -> None:
        """Responding body `index`'s mass, rotational inertia (3x3, world axes) and center of mass where the next
        step starts, and that center's velocity along its colliders' motion; its response starts at zero. A mass of
        0 holds it to the motion."""
        row = np.zeros(BODY_FIELDS)
        if mass > 0.0:
            row[BODY_INVERSE_MASS] = 1.0 / mass
            i = np.linalg.inv(np.asarray(inertia, dtype=np.float64))
            row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6] = i[
                [0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]
            ]
        row[BODY_CENTER : BODY_CENTER + 3] = center
        row[BODY_LINEAR : BODY_LINEAR + 3] = linear
        self.bodies[index : index + 1] = row[None].astype(_NUMPY[self.real])

    @property
    def body_rows(self) -> np.ndarray:
        """Each responding body's row (`BODY_*`)."""
        return self.bodies.to_numpy()[: self.body_count].astype(np.float64)

    def set_attachment(self, index: int, attachment: Attachment | None) -> None:
        """Refills attachment row `index`, or empties it for None."""
        table = self.attachments.to_numpy()[: self.layout.attachments].astype(
            np.float64
        )
        table[index] = attachment_row(attachment)
        _check_attachments(table, self.cooked.particles, self.collider_count)
        self.attachments[index : index + 1] = table[index][None].astype(
            _NUMPY[self.real]
        )

    @property
    def poses(self) -> np.ndarray:
        """Each collider's motion row (`POSE_*`), where the next substep starts."""
        return self.colliders.motion.to_numpy()[: self.collider_count].astype(
            np.float64
        )

    def _span_colliders(self) -> None:
        if self.layout.colliders:
            span_colliders(
                self.colliders,
                self.settings,
                np.uint32(self.layout.colliders),
                grid=_groups(self.layout.colliders, CONTACT_LANES),
                specializations={REAL: self.real},
            )

    def write_settings(self, h: float) -> None:
        self.settings[0:PARTICLE_SETTINGS] = particle_settings(
            self.options, h
        ).astype(_NUMPY[self.real])
        self.h = h

    def substep_arguments(self) -> tuple:
        """The substep Program's arguments, in `VbdSubstep.forward`'s order."""
        return (
            self.state,
            self.model,
            self.elements,
            self.adjacency,
            self.colliders,
            self.surface,
            self.contacts,
            self.color_vertices,
            self.settings,
            self.attachments,
            self.delivery_partials,
            self.delivery,
            self.impulses,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
        )

    def step(self, dt: float) -> None:
        """One step of `options.substeps` substeps, each with the colliders where they are at its start."""
        h = dt / self.options.substeps
        if h != self.h:
            self.write_settings(h)
        if self.substep_module.reacting:
            clear_reactions(
                self.reactions,
                np.uint32(self.layout.colliders),
                grid=_groups(self.layout.colliders, REACTION_LANES),
                specializations={REAL: self.real},
            )
        arguments = self.substep_arguments()
        for _ in range(self.options.substeps):
            self.substep_module(*arguments)

    # ---- one substep in parts, for tests and diagnostics -------------------------------------------------------------

    def predict(self, h: float) -> None:
        if h != self.h:
            self.write_settings(h)
        n = self.cooked.particles
        predict_particles(
            self.state,
            self.model,
            self.settings,
            np.uint32(n),
            grid=_groups(n, PARTICLE_LANES),
            specializations={REAL: self.real},
        )
        if self.damped:
            damp_targets(
                self.state,
                self.model,
                self.elements,
                self.adjacency,
                self.settings,
                np.uint32(n),
                grid=_groups(n, VBD_LANES),
                specializations={REAL: self.real},
            )

    def detect(self) -> None:
        """The contacts and bounds at the substep's start positions, for the colliders' current poses."""
        self._span_colliders()
        self.detection_module(
            self.state,
            self.elements,
            self.adjacency,
            self.colliders,
            self.surface,
            self.contacts,
            self.settings,
            self.attachments,
        )

    def sweep(self) -> None:
        self.sweep_module(
            self.state,
            self.model,
            self.elements,
            self.adjacency,
            self.contacts,
            self.color_vertices,
            self.settings,
        )

    def integrate(self) -> None:
        n = self.cooked.particles
        integrate_particles(
            self.state,
            self.model,
            self.settings,
            np.uint32(n),
            grid=_groups(n, PARTICLE_LANES),
            specializations={REAL: self.real},
        )

    # ---- readbacks ---------------------------------------------------------------------------------------------------

    @property
    def positions(self) -> np.ndarray:
        return self.state.x.to_numpy().astype(np.float64)

    @positions.setter
    def positions(self, value) -> None:
        self.state.x[0 : self.cooked.particles] = np.asarray(
            value, dtype=_NUMPY[self.real]
        )

    @property
    def velocities(self) -> np.ndarray:
        return self.state.v.to_numpy().astype(np.float64)

    def element_terms(
        self, kind: str, x=None
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Per element of `kind`, its energy and each corner's gradient and PSD block at `x` (default the current
        positions), from the solve's own functions."""
        count = self.cooked.elements[kind].shape[0]
        corners = self.cooked.elements[kind].shape[1]
        rows = max(count, 1)
        energies = vd.storage.zeros(dtype=self.real, shape=(rows,))
        gradients = vd.storage.zeros(dtype=self.real, shape=(rows, corners, 3))
        blocks = vd.storage.zeros(dtype=self.real, shape=(rows, corners, 3, 3))
        positions = self.state.x
        if x is not None:
            positions = vd.storage.from_numpy(
                np.ascontiguousarray(x, dtype=_NUMPY[self.real])
            )
        if count:
            ENERGY_KERNELS[kind](
                positions,
                self.elements,
                energies,
                gradients,
                blocks,
                np.uint32(self.first_rows[kind]),
                np.uint32(count),
                grid=_groups(count, VBD_LANES),
                specializations={REAL: self.real},
            )
        return (
            energies.to_numpy()[:count].astype(np.float64),
            gradients.to_numpy()[:count].astype(np.float64),
            blocks.to_numpy()[:count].astype(np.float64),
        )

    def contact_list(self) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Per contact row (`ContactLayout`), its listed records, its count and its distance, a vertex's replaced by
        its displacement bound."""
        records = self.contacts.records.to_numpy().astype(np.float64)
        bounds = self.contacts.bounds.to_numpy().astype(np.float64)
        return (
            records,
            bounds[:, BOUND_CONTACTS].astype(np.int64),
            bounds[:, BOUND],
        )

    def contact_terms(self, x=None) -> tuple[np.ndarray, np.ndarray]:
        """Per contact row, its contacts' energy at `x` (default the current positions), friction aside, and a vertex
        row's gradient by its vertex, from the solve's own functions."""
        layout = self.layout
        energies = vd.storage.zeros(dtype=self.real, shape=(layout.rows,))
        gradients = vd.storage.zeros(dtype=self.real, shape=(layout.rows, 3))
        positions = self.state.x
        if x is not None:
            positions = vd.storage.from_numpy(
                np.ascontiguousarray(x, dtype=_NUMPY[self.real])
            )
        contact_energies(
            positions,
            self.elements.vertices,
            self.contacts,
            self.settings,
            energies,
            gradients,
            np.uint32(layout.first_row),
            np.uint32(layout.faces),
            np.uint32(layout.edges),
            np.uint32(layout.particles),
            grid=_groups(layout.rows, CONTACT_LANES),
            specializations={REAL: self.real},
        )
        return energies.to_numpy().astype(
            np.float64
        ), gradients.to_numpy().astype(np.float64)

    def potential(self, x=None) -> float:
        """The substep's incremental potential at `x`: inertia about the inertial target of the last predict, the
        elements' energies and the contacts' offset energies. Friction and the damping weight on the elements'
        energies are not in it; damping's move of the inertial targets is."""
        x = self.positions if x is None else np.asarray(x, dtype=np.float64)
        inertial = self.state.inertial.to_numpy().astype(np.float64)
        free = (self.cooked.pinned == 0) & (self.cooked.inverse_mass > 0.0)
        mass = np.divide(
            1.0, self.cooked.inverse_mass, out=np.zeros(x.shape[0]), where=free
        )
        total = 0.5 * np.sum(mass[:, None] * (x - inertial) ** 2) / self.h**2
        for kind in KINDS:
            total += float(self.element_terms(kind, x)[0].sum())
        energies = self.contact_terms(x)[0]
        return total + float(
            energies[: x.shape[0]][free].sum() + energies[x.shape[0] :].sum()
        )
