"""The pooled deformables of every world (world.md 5): particle, element, surface and attachment pools in world-major
slabs of a capacity tier (`vbd.DeformableTier`), the spawn kernels that write a deformable's rows from its derivation
(`physics::DeformableDerivation`) and material, and the host's allocator of each world's rows.

A spawn uploads a derivation's arrays as they are, with the rows the host gave them, into staging storages sized to
one world's capacities; the spawn kernels launch at those capacities, read the staged counts on the device and write
the pool rows: the particles at the spawn pose, each element's corners and its rest record from the material, the
masses gathered over each vertex's elements, the surface rows and self-contact tables offset into the pool, and the
attachments. A despawn empties its rows. After either, the particles are sorted by color and the surface tree nodes
by height, so a color's or a height's launch covers every world. Only the deformable's own rows change, so a world's
other deformables and every other world step on unchanged.

A material row is the physical material (`physics::PhysicsMaterial`): `density` (kg/m^3), `young` (Pa), `poisson`,
`damping`, a shell's `thickness` (m) and `shell_bending` (N m), and a rod's `radius` (m) and `rod_bending` (N m^2);
the spawn kernels reduce it per element. A cloth's membrane takes `young thickness` (N/m) and `poisson`, its mass
`density thickness` per area and its hinges `shell_bending`; a rod's segments `young pi radius^2` (N) over their
rest lengths, its mass `density pi radius^2` per length and its bends `rod_bending`; a solid `young`, `poisson` and
`density`. `damping` is every element's Rayleigh stiffness time (s). A spawn's total mass, when given, scales every
particle's mass by one factor in place of the density's.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Annotated, Sequence

import numpy as np
import vernon_dsl as vd

from .deformable_contact import (
    ATTACH_COLLIDER,
    ATTACH_FIELDS,
    ATTACH_POINT,
    ATTACH_STIFFNESS,
    ATTACH_VERTEX,
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_LINEAR,
    BOUND,
    BOUND_CONTACTS,
    BOUND_FIELDS,
    BOUND_SELF,
    CONTACT_FIELDS,
    CONTACT_LANES,
    NO_COLLIDERS,
    POSE_POSITION,
    POSE_ROTATION,
    REACTION_LANES,
    SPAN_FIELDS,
    UNBOUNDED,
    VERTEX_CONTACTS,
    Carriers,
    ColliderMesh,
    ColliderRows,
    VertexContacts,
    clear_reactions,
    collider_tables,
    free_system,
    pose_row,
    span_colliders,
)
from .deformable_coupling import (
    COUPLING_SETTINGS,
    CPL_ELAPSED,
    EXTENT_FIELDS,
    LAYOUT_BLOCKS,
    LAYOUT_FIELDS,
    LAYOUT_FIRST_FACE,
    LAYOUT_WORLDS,
    START_FIELDS,
    CouplingRows,
    FaceCorners,
    LibraryRows,
    OpenSurfaces,
    SurfaceOpening,
    SurfaceTrees,
    SystemOwners,
    SystemTaken,
    SystemTrees,
    empty_rigid,
    empty_trees,
)
from .elements import (
    HINGE_ANGLE,
    HINGE_DAMPING,
    HINGE_STIFFNESS,
    ROD_DAMPING,
    ROD_STIFFNESS,
    ROD_TURN,
    SPRING_DAMPING,
    SPRING_REST,
    SPRING_STIFFNESS,
    TET_DAMPING,
    TET_INVERSE,
    TET_LAMBDA,
    TET_MU,
    TET_VOLUME,
    TRI_AREA,
    TRI_DAMPING,
    TRI_INVERSE,
    TRI_LAMBDA,
    TRI_MU,
    dihedral,
)
from .ground import FLAT_GROUND, Plane
from .particles import (
    EMPTY,
    PARTICLE_LANES,
    PARTICLE_SETTINGS,
    WORLD_CONTACT,
    WORLD_FIELDS,
    WORLD_GRAVITY,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
    ParticleModel,
    ParticleState,
    integrate_particles,
    predict_particles,
)
from .self_contact import (
    EDGE_FIELDS,
    EDGE_THIRDS,
    FACE_EDGES,
    FACE_FIELDS,
    TREE_END,
    TREE_FIELDS,
    TREE_ROOT,
    TREE_SELF,
    SurfaceRows,
    contact_energies,
)
from .spatial import REAL, device_real
from .template import GRAVITY
from .vbd import (
    ELEMENT_CORNERS,
    ENERGY_KERNELS,
    ENTRY_FIELDS,
    HINGES,
    KIND_OFFSETS,
    RECORD_FIELDS,
    RODS,
    ROW_KINDS,
    SOLVE_KINDS,
    SPRINGS,
    STEP_FIELDS,
    TERM_FIELDS,
    TETS,
    TRIANGLES,
    VBD_LANES,
    BodyRows,
    ColorRows,
    ContactDetection,
    DeformableTier,
    ElementRows,
    SystemRows,
    VbdIterations,
    VbdOptions,
    VbdSubstep,
    VertexElements,
    _groups,
    damp_targets,
)

SPAWN_LANES = 64
# A world's deformables, each a bit of a collider slot's ignores (an i32 short of its sign bit).
MAX_BLOCKS = 31
# The solve kinds and the row kinds (SOLVE_KINDS, ROW_KINDS) as counts kernels can read.
ROW_COUNT = KIND_OFFSETS - 1
SOLVE_COUNT = ROW_COUNT - 2
assert (SOLVE_COUNT, ROW_COUNT) == (len(SOLVE_KINDS), len(ROW_KINDS))
SORT_LANES = 64
SORT_LEVELS = 6
assert SORT_LANES == 1 << SORT_LEVELS

# A material row (module docstring).
MAT_DENSITY = 0
MAT_YOUNG = 1
MAT_POISSON = 2
MAT_DAMPING = 3
MAT_THICKNESS = 4
MAT_SHELL_BENDING = 5
MAT_RADIUS = 6
MAT_ROD_BENDING = 7
MATERIAL_FIELDS = 8

# The staged counts of a spawn: the particles, each solve kind's rows (in `SOLVE_KINDS` order, the order of the
# deformable's solve rows), the surface faces and edges, the self-contact neighbor entries and tree nodes (0 without
# self-contact), the soft attachments; then the pool rows given to it: its first particle, solve element row, surface
# face and edge (counted among the faces and among the edges), entry, neighbor entry and tree node, its block row;
# and each of the `ROW_KINDS`' first staged entry.
STAGE_PARTICLES = 0
STAGE_ROWS = 1
STAGE_FACES = 6
STAGE_EDGES = 7
STAGE_NEIGHBORS = 8
STAGE_NODES = 9
STAGE_SOFT = 10
STAGE_PARTICLE_BASE = 11
STAGE_ROW_BASE = 12
STAGE_FACE_BASE = 13
STAGE_EDGE_BASE = 14
STAGE_ENTRY_BASE = 15
STAGE_NEIGHBOR_BASE = 16
STAGE_NODE_BASE = 17
STAGE_BLOCK = 18
STAGE_ENTRY_STARTS = 19
STAGE_FIELDS = STAGE_ENTRY_STARTS + ROW_COUNT
# The staged reals: the material row, the spawn pose's rotation (row-major) and translation, the air drag and the
# total mass (0 for the density's).
STAGE_MATERIAL = 0
STAGE_ROTATION = MATERIAL_FIELDS
STAGE_TRANSLATION = STAGE_ROTATION + 9
STAGE_DRAG = STAGE_TRANSLATION + 3
STAGE_MASS = STAGE_DRAG + 1
STAGE_REALS = STAGE_MASS + 1
# A particle's hold: none, a hard pin to the world, or else the collider slot that carries it.
HOLD_NONE = -2
HOLD_WORLD = -1
# A staged soft attachment: its vertex, its collider slot and its attachment row.
SOFT_VERTEX = 0
SOFT_COLLIDER = 1
SOFT_ROW = 2
SOFT_FIELDS = 3
# A staged tree node: its escape and its face, local to the deformable (-1 for an inner node), and its height.
NODE_ESCAPE = 0
NODE_FACE = 1
NODE_HEIGHT = 2
NODE_FIELDS = 3
# The ranges a despawn empties, each a first row and a count: its particles, its solve rows, its surface faces' and
# edges' element rows (which follow one another), its tree nodes and its soft attachment rows.
CLEAR_PARTICLES = 0
CLEAR_ROWS = 2
CLEAR_FACES = 4
CLEAR_EDGES = 6
CLEAR_NODES = 8
CLEAR_ATTACHMENTS = 10
CLEAR_FIELDS = 12


@vd.params
class Staging:
    """One spawn's arrays as the derivation holds them, local to the deformable, up to one world's capacities."""

    counts: vd.TensorView[vd.i32, (STAGE_FIELDS,), vd.read]
    reals: vd.TensorView[REAL, (STAGE_REALS,), vd.read]
    positions: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    holds: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # The solve rows' corners, unused ones 0; a hinge row's two faces among the deformable's triangles.
    corners: vd.TensorView[vd.i32, (vd.dyn, ELEMENT_CORNERS), vd.read]
    hinge_faces: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    # The surface faces' corners, then the edges' (third corner 0).
    surface: vd.TensorView[vd.i32, (vd.dyn, 3), vd.read]
    # Per kind of `ROW_KINDS` a CSR over the particles into `entries` from that kind's first staged entry.
    offsets: vd.TensorView[vd.i32, (ROW_COUNT, vd.dyn), vd.read]
    entries: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    face_table: vd.TensorView[vd.i32, (vd.dyn, FACE_FIELDS), vd.read]
    thirds: vd.TensorView[vd.i32, (vd.dyn, EDGE_FIELDS), vd.read]
    neighbor_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    neighbors: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    nodes: vd.TensorView[vd.i32, (vd.dyn, NODE_FIELDS), vd.read]
    soft: vd.TensorView[vd.i32, (vd.dyn, SOFT_FIELDS), vd.read]
    stiffness: vd.TensorView[REAL, (vd.dyn,), vd.read]


@vd.func
def staged_pose(staging, p):
    """The spawn pose applied to the rest position `p`."""
    r = staging.reals
    return vd.Vector(
        [
            r[STAGE_ROTATION + 0] * p[0]
            + r[STAGE_ROTATION + 1] * p[1]
            + r[STAGE_ROTATION + 2] * p[2]
            + r[STAGE_TRANSLATION + 0],
            r[STAGE_ROTATION + 3] * p[0]
            + r[STAGE_ROTATION + 4] * p[1]
            + r[STAGE_ROTATION + 5] * p[2]
            + r[STAGE_TRANSLATION + 1],
            r[STAGE_ROTATION + 6] * p[0]
            + r[STAGE_ROTATION + 7] * p[1]
            + r[STAGE_ROTATION + 8] * p[2]
            + r[STAGE_TRANSLATION + 2],
        ]
    )


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_particles(
    staging: Staging,
    state: ParticleState,
    model: ParticleModel,
    colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    carriers: Carriers,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each particle at rest at its spawn pose, free, with no mass until `spawn_inverse_masses`."""
    i = vd.i32(gid[0])
    if i < staging.counts[STAGE_PARTICLES]:
        q = staging.counts[STAGE_PARTICLE_BASE] + i
        x = staged_pose(staging, staging.positions[i])
        zero = x * 0.0
        vd.scatter(state.x, q, x)
        vd.scatter(state.v, q, zero)
        vd.scatter(state.previous, q, x)
        vd.scatter(state.inertial, q, x)
        vd.scatter(state.acceleration, q, zero)
        vd.scatter(state.pushed, q, zero)
        vd.scatter(state.lagged, q, x)
        vd.scatter(model.inverse_mass, q, zero[0])
        vd.scatter(model.pinned, q, 0)
        vd.scatter(model.drag, q, staging.reals[STAGE_DRAG])
        vd.scatter(model.block, q, staging.counts[STAGE_BLOCK])
        vd.scatter(colors, q, staging.colors[i])
        vd.scatter(carriers.collider, q, -1)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_rows(
    staging: Staging,
    elements: ElementRows,
    first_row: vd.u32,
    faces: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The corners of each solve row, then of each surface face and edge row (the element rows from `first_row`,
    the `faces` faces first). A lane takes a solve row and a surface row."""
    k = vd.i32(gid[0])
    c = staging.counts
    base = c[STAGE_PARTICLE_BASE]
    rows = (
        c[STAGE_ROWS]
        + c[STAGE_ROWS + 1]
        + c[STAGE_ROWS + 2]
        + c[STAGE_ROWS + 3]
        + c[STAGE_ROWS + 4]
    )
    if k < rows:
        row = c[STAGE_ROW_BASE] + k
        # A spring's, triangle's or rod's unused corners are 0.
        used = 4
        if k < c[STAGE_ROWS]:
            used = 2
        elif k < c[STAGE_ROWS] + c[STAGE_ROWS + 1]:
            used = 3
        elif k >= rows - c[STAGE_ROWS + 4]:
            used = 3
        for j in vd.static(range(ELEMENT_CORNERS)):
            corner = staging.corners[k, j] + base
            if j >= used:
                corner = 0
            vd.scatter(elements.vertices, (row, j), corner)
    if k < c[STAGE_FACES] + c[STAGE_EDGES]:
        face = k < c[STAGE_FACES]
        row = vd.i32(first_row) + c[STAGE_FACE_BASE] + k
        used = 3
        if not face:
            row = (
                vd.i32(first_row + faces)
                + c[STAGE_EDGE_BASE]
                + k
                - c[STAGE_FACES]
            )
            used = 2
        for j in vd.static(range(3)):
            corner = staging.surface[k, j] + base
            if j >= used:
                corner = 0
            vd.scatter(elements.vertices, (row, j), corner)
        vd.scatter(elements.vertices, (row, 3), 0)


@vd.func
def length_of(v):
    return vd.sqrt(vd.dot(v, v))


@vd.func
def rod_section(staging):
    """The area of the staged material's rod section."""
    r = staging.reals[STAGE_MATERIAL + MAT_RADIUS]
    return 3.141592653589793 * r * r


@vd.func
def triangle_area(staging, t):
    """The rest area of the deformable's triangle `t`."""
    corners = staging.corners[staging.counts[STAGE_ROWS] + t]
    x0 = staging.positions[corners[0]]
    normal = vd.cross(
        staging.positions[corners[1]] - x0, staging.positions[corners[2]] - x0
    )
    return 0.5 * length_of(normal)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_records(
    staging: Staging,
    elements: ElementRows,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each solve row's rest record from the rest positions and the material (module docstring): a spring's rest
    length and `young pi radius^2 / l`; a triangle's inverse rest matrix in its own frame (x along edge 0-1), area
    and plane-stress Lame parameters `mu = E t / (2 (1 + nu))`, `lambda = E t nu / (1 - nu^2)` at thickness `t`; a
    hinge's rest angle and `3 shell_bending e^2 / (A0 + A1)` over its faces' areas; a tet's inverse rest columns,
    volume, `mu` and Smith et al.'s `lambda + mu`, which matches linear elasticity at rest for the energy without its
    log term; a rod bend's rest turn (exactly 0 when straight, for the energy that stays smooth there) and
    `rod_bending / (l0 + l1)`."""
    k = vd.i32(gid[0])
    c = staging.counts
    m = staging.reals
    springs = c[STAGE_ROWS]
    triangles = springs + c[STAGE_ROWS + 1]
    hinges = triangles + c[STAGE_ROWS + 2]
    tets = hinges + c[STAGE_ROWS + 3]
    rods = tets + c[STAGE_ROWS + 4]
    records = elements.records
    if k < rods:
        row = c[STAGE_ROW_BASE] + k
        zero = m[STAGE_DRAG] * 0.0
        for f in vd.static(range(RECORD_FIELDS)):
            vd.scatter(records, (row, f), zero)
        corners = staging.corners[k]
        x0 = staging.positions[corners[0]]
        x1 = staging.positions[corners[1]]
        damping = m[STAGE_MATERIAL + MAT_DAMPING]
        young = m[STAGE_MATERIAL + MAT_YOUNG]
        stretch = young * m[STAGE_MATERIAL + MAT_THICKNESS]
        poisson = m[STAGE_MATERIAL + MAT_POISSON]
        if k < springs:
            rest = length_of(x1 - x0)
            vd.scatter(records, (row, SPRING_REST), rest)
            vd.scatter(
                records,
                (row, SPRING_STIFFNESS),
                young * rod_section(staging) / rest,
            )
            vd.scatter(records, (row, SPRING_DAMPING), damping)
        elif k < triangles:
            x2 = staging.positions[corners[2]]
            e1 = x1 - x0
            e2 = x2 - x0
            length = length_of(e1)
            normal = vd.cross(e1, e2)
            double_area = length_of(normal)
            ex = e1 / length
            ey = vd.cross(normal / double_area, ex)
            b = vd.dot(e2, ex)
            d = vd.dot(e2, ey)
            vd.scatter(records, (row, TRI_INVERSE + 0), 1.0 / length)
            vd.scatter(records, (row, TRI_INVERSE + 1), -b / (length * d))
            vd.scatter(records, (row, TRI_INVERSE + 3), 1.0 / d)
            vd.scatter(records, (row, TRI_AREA), 0.5 * double_area)
            vd.scatter(
                records, (row, TRI_MU), stretch / (2.0 * (1.0 + poisson))
            )
            vd.scatter(
                records,
                (row, TRI_LAMBDA),
                stretch * poisson / (1.0 - poisson * poisson),
            )
            vd.scatter(records, (row, TRI_DAMPING), damping)
        elif k < hinges:
            angle, _g0, _g1, _g2, _g3 = dihedral(
                x0,
                x1,
                staging.positions[corners[2]],
                staging.positions[corners[3]],
            )
            edge = length_of(x1 - x0)
            areas = triangle_area(
                staging, staging.hinge_faces[k, 0]
            ) + triangle_area(staging, staging.hinge_faces[k, 1])
            vd.scatter(records, (row, HINGE_ANGLE), angle)
            vd.scatter(
                records,
                (row, HINGE_STIFFNESS),
                m[STAGE_MATERIAL + MAT_SHELL_BENDING]
                * 3.0
                * (edge * edge)
                / areas,
            )
            vd.scatter(records, (row, HINGE_DAMPING), damping)
        elif k < tets:
            a = staging.positions[corners[1]] - x0
            b = staging.positions[corners[2]] - x0
            e = staging.positions[corners[3]] - x0
            # The rest columns (a b e); their inverse's rows are the cofactor rows over the determinant.
            r0 = vd.cross(b, e)
            r1 = vd.cross(e, a)
            r2 = vd.cross(a, b)
            determinant = vd.dot(a, r0)
            for j in vd.static(range(3)):
                vd.scatter(records, (row, TET_INVERSE + j), r0[j] / determinant)
                vd.scatter(
                    records, (row, TET_INVERSE + 3 + j), r1[j] / determinant
                )
                vd.scatter(
                    records, (row, TET_INVERSE + 6 + j), r2[j] / determinant
                )
            mu = young / (2.0 * (1.0 + poisson))
            lam = young * poisson / ((1.0 + poisson) * (1.0 - 2.0 * poisson))
            vd.scatter(records, (row, TET_VOLUME), vd.abs(determinant) / 6.0)
            vd.scatter(records, (row, TET_MU), mu)
            vd.scatter(records, (row, TET_LAMBDA), lam + mu)
            vd.scatter(records, (row, TET_DAMPING), damping)
        else:
            x2 = staging.positions[corners[2]]
            l0 = length_of(x1 - x0)
            l1 = length_of(x2 - x1)
            turn = length_of((x2 - x1) / l1 - (x1 - x0) / l0)
            if turn <= 1.0e-9:
                turn = zero
            vd.scatter(records, (row, ROD_TURN), turn)
            vd.scatter(
                records,
                (row, ROD_STIFFNESS),
                m[STAGE_MATERIAL + MAT_ROD_BENDING] / (l0 + l1),
            )
            vd.scatter(records, (row, ROD_DAMPING), damping)


@vd.func
def entry_row(staging, kind, element, first_row, faces):
    """The pool element row of the deformable's `element` of `ROW_KINDS[kind]`."""
    c = staging.counts
    row = vd.i32(first_row) + c[STAGE_FACE_BASE] + element
    if kind == SOLVE_COUNT + 1:
        row = vd.i32(first_row + faces) + c[STAGE_EDGE_BASE] + element
    elif kind < SOLVE_COUNT:
        row = c[STAGE_ROW_BASE] + element
        for j in vd.static(range(SOLVE_COUNT)):
            if j < kind:
                row = row + c[STAGE_ROWS + j]
    return row


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_adjacency(
    staging: Staging,
    elements: ElementRows,
    adjacency: VertexElements,
    first_row: vd.u32,
    faces: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each particle's entries (`VertexElements`), kind by kind, each kind's in the derivation's element order. A
    particle's first entry follows every entry of the deformable's lower particles, so the deformable's entries
    are one contiguous range; each entry repeats its row's corners, which `spawn_rows` wrote."""
    i = vd.i32(gid[0])
    c = staging.counts
    if i < c[STAGE_PARTICLES]:
        q = c[STAGE_PARTICLE_BASE] + i
        cursor = c[STAGE_ENTRY_BASE]
        for kind in vd.static(range(ROW_COUNT)):
            cursor = cursor + staging.offsets[kind, i]
        for kind in vd.static(range(ROW_COUNT)):
            vd.scatter(adjacency.offsets, (q, kind), cursor)
            start = c[STAGE_ENTRY_STARTS + kind]
            for e in range(
                staging.offsets[kind, i], staging.offsets[kind, i + 1]
            ):
                element = staging.entries[start + e, 0]
                row = entry_row(staging, kind, element, first_row, faces)
                vd.scatter(adjacency.entries, (cursor, 0), row)
                vd.scatter(
                    adjacency.entries,
                    (cursor, 1),
                    staging.entries[start + e, 1],
                )
                for j in vd.static(range(ELEMENT_CORNERS)):
                    vd.scatter(
                        adjacency.entries,
                        (cursor, 2 + j),
                        elements.vertices[row, j],
                    )
                cursor += 1
        vd.scatter(adjacency.offsets, (q, KIND_OFFSETS - 1), cursor)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_masses(
    staging: Staging,
    model: ParticleModel,
    elements: ElementRows,
    adjacency: VertexElements,
    masses: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each particle's mass from the density, a third of its triangles' `density thickness` areas, a quarter of its
    tets' `density` volumes and half of its springs' `density pi radius^2` lengths, summed in element order, into
    `masses` by its local index."""
    i = vd.i32(gid[0])
    c = staging.counts
    if i < c[STAGE_PARTICLES]:
        q = c[STAGE_PARTICLE_BASE] + i
        m = staging.reals
        density = m[STAGE_MATERIAL + MAT_DENSITY]
        areal = density * m[STAGE_MATERIAL + MAT_THICKNESS]
        linear = density * rod_section(staging)
        records = elements.records
        offsets = adjacency.offsets
        entries = adjacency.entries
        mass = density * 0.0
        for e in range(offsets[q, 1], offsets[q, 2]):
            mass = mass + areal * records[entries[e, 0], TRI_AREA] / 3.0
        for e in range(offsets[q, 3], offsets[q, 4]):
            mass = mass + density * records[entries[e, 0], TET_VOLUME] / 4.0
        for e in range(offsets[q, 0], offsets[q, 1]):
            mass = mass + linear * records[entries[e, 0], SPRING_REST] / 2.0
        vd.scatter(masses, i, mass)


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_inverse_masses(
    staging: Staging,
    model: ParticleModel,
    masses: vd.TensorView[REAL, (vd.dyn,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each particle's inverse mass, 0 for no mass. A staged total mass scales every mass by its share of the
    density's total, which every lane sums alike in particle order. A hard pin to the world pins the particle."""
    i = vd.i32(gid[0])
    c = staging.counts
    n = c[STAGE_PARTICLES]
    if i < n:
        q = c[STAGE_PARTICLE_BASE] + i
        target = staging.reals[STAGE_MASS]
        mass = masses[i]
        if target > 0.0:
            total = mass * 0.0
            for k in range(n):
                total = total + masses[k]
            if total > 0.0:
                mass = mass * (target / total)
        inverse = mass * 0.0
        if mass > 0.0:
            inverse = 1.0 / mass
        vd.scatter(model.inverse_mass, q, inverse)
        if staging.holds[i] == HOLD_WORLD:
            vd.scatter(model.pinned, q, 1)


@vd.func
def in_frame(colliders, slot, x):
    """`x` in collider slot `slot`'s frame where it is posed now."""
    motion = colliders.motion
    p = x - vd.Vector(
        [
            motion[slot, POSE_POSITION],
            motion[slot, POSE_POSITION + 1],
            motion[slot, POSE_POSITION + 2],
        ]
    )
    return vd.Vector(
        [
            motion[slot, POSE_ROTATION + 0] * p[0]
            + motion[slot, POSE_ROTATION + 3] * p[1]
            + motion[slot, POSE_ROTATION + 6] * p[2],
            motion[slot, POSE_ROTATION + 1] * p[0]
            + motion[slot, POSE_ROTATION + 4] * p[1]
            + motion[slot, POSE_ROTATION + 7] * p[2],
            motion[slot, POSE_ROTATION + 2] * p[0]
            + motion[slot, POSE_ROTATION + 5] * p[1]
            + motion[slot, POSE_ROTATION + 8] * p[2],
        ]
    )


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_holds(
    staging: Staging,
    state: ParticleState,
    model: ParticleModel,
    carriers: Carriers,
    colliders: ColliderRows,
    attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each carried particle's carrier and its point in the carrier's frame where the carrier is posed now, with
    no mass; and each soft attachment's row, its target the vertex's spawn position in its collider's frame. A
    lane takes a particle and a soft attachment."""
    k = vd.i32(gid[0])
    c = staging.counts
    base = c[STAGE_PARTICLE_BASE]
    x = state.x
    if k < c[STAGE_PARTICLES]:
        slot = staging.holds[k]
        if slot >= 0:
            q = base + k
            vd.scatter(model.inverse_mass, q, x[q, 0] * 0.0)
            vd.scatter(carriers.collider, q, slot)
            vd.scatter(carriers.point, q, in_frame(colliders, slot, x[q]))
    if k < c[STAGE_SOFT]:
        q = base + staging.soft[k, SOFT_VERTEX]
        slot = staging.soft[k, SOFT_COLLIDER]
        row = staging.soft[k, SOFT_ROW]
        point = in_frame(colliders, slot, x[q])
        vd.scatter(attachments, (row, ATTACH_VERTEX), REAL(q))
        vd.scatter(attachments, (row, ATTACH_COLLIDER), REAL(slot))
        for j in vd.static(range(3)):
            vd.scatter(attachments, (row, ATTACH_POINT + j), point[j])
        vd.scatter(attachments, (row, ATTACH_STIFFNESS), staging.stiffness[k])


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def spawn_surface(
    staging: Staging,
    surface: SurfaceRows,
    heights: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The surface tables offset into the pool (`SurfaceRows`): each particle's neighbor range, empty without
    self-contact, and the deformable's tree, empty without one; each face's row with its edges counted among the
    pool's edges, each edge's thirds, each neighbor entry, each tree node's links and height. A lane takes one of
    each. A deformable self-collides when it lists neighbor entries."""
    k = vd.i32(gid[0])
    c = staging.counts
    base = c[STAGE_PARTICLE_BASE]
    nodes = c[STAGE_NODES]
    colliding = c[STAGE_NEIGHBORS] > 0
    faces = surface.faces
    edges = surface.edges
    neighbor_ranges = surface.neighbor_ranges
    neighbors = surface.neighbors
    links = surface.links
    if k < c[STAGE_PARTICLES]:
        q = base + k
        first = 0
        last = 0
        if colliding:
            first = c[STAGE_NEIGHBOR_BASE] + staging.neighbor_offsets[k]
            last = c[STAGE_NEIGHBOR_BASE] + staging.neighbor_offsets[k + 1]
        vd.scatter(neighbor_ranges, (q, 0), first)
        vd.scatter(neighbor_ranges, (q, 1), last)
    if k == 0:
        root = 0
        end = 0
        if nodes > 0:
            root = c[STAGE_NODE_BASE]
            end = root + nodes
        vd.scatter(surface.trees, (c[STAGE_BLOCK], TREE_ROOT), root)
        vd.scatter(surface.trees, (c[STAGE_BLOCK], TREE_END), end)
        vd.scatter(
            surface.trees,
            (c[STAGE_BLOCK], TREE_SELF),
            vd.select(colliding, 1, 0),
        )
    if nodes > 0:
        if k < c[STAGE_FACES]:
            f = c[STAGE_FACE_BASE] + k
            for j in vd.static(range(FACE_FIELDS)):
                value = staging.face_table[k, j]
                if j >= FACE_EDGES and j < FACE_EDGES + 3:
                    value = value + c[STAGE_EDGE_BASE]
                vd.scatter(faces, (f, j), value)
        if k < c[STAGE_EDGES]:
            e = c[STAGE_EDGE_BASE] + k
            for j in vd.static(range(EDGE_FIELDS)):
                third = staging.thirds[k, EDGE_THIRDS + j]
                if third >= 0:
                    third = third + base
                vd.scatter(edges, (e, EDGE_THIRDS + j), third)
        if k < c[STAGE_NEIGHBORS]:
            vd.scatter(
                neighbors,
                c[STAGE_NEIGHBOR_BASE] + k,
                staging.neighbors[k] + base,
            )
        if k < nodes:
            node = c[STAGE_NODE_BASE] + k
            face = staging.nodes[k, NODE_FACE]
            if face >= 0:
                face = face + c[STAGE_FACE_BASE]
            vd.scatter(
                links,
                (node, 0),
                staging.nodes[k, NODE_ESCAPE] + c[STAGE_NODE_BASE],
            )
            vd.scatter(links, (node, 1), face)
            vd.scatter(heights, node, staging.nodes[k, NODE_HEIGHT])


@vd.kernel(workgroup_size=(SPAWN_LANES, 1, 1))
def clear_block(
    ranges: vd.TensorView[vd.i32, (CLEAR_FIELDS,), vd.read],
    state: ParticleState,
    model: ParticleModel,
    colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    carriers: Carriers,
    adjacency: VertexElements,
    surface: SurfaceRows,
    elements: ElementRows,
    heights: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Empties a despawned deformable's rows (`CLEAR_FIELDS`): its particles hold nothing, have no color, carrier,
    entries, neighbors or tree and rest at the origin; its element rows' first corner is -1; its tree nodes have no
    height; its soft attachments no collider. A lane takes one row of each."""
    k = vd.i32(gid[0])
    if k == 0 and ranges[CLEAR_PARTICLES + 1] > 0:
        # Lane 0 reads the block before it clears the first particle's.
        block = model.block[ranges[CLEAR_PARTICLES]]
        if block >= 0:
            for j in vd.static(range(TREE_FIELDS)):
                vd.scatter(surface.trees, (block, j), 0)
    if k < ranges[CLEAR_PARTICLES + 1]:
        q = ranges[CLEAR_PARTICLES] + k
        zero = state.x[q] * 0.0
        vd.scatter(state.x, q, zero)
        vd.scatter(state.v, q, zero)
        vd.scatter(state.previous, q, zero)
        vd.scatter(state.inertial, q, zero)
        vd.scatter(state.acceleration, q, zero)
        vd.scatter(state.pushed, q, zero)
        vd.scatter(state.lagged, q, zero)
        vd.scatter(model.inverse_mass, q, zero[0])
        vd.scatter(model.pinned, q, EMPTY)
        vd.scatter(model.drag, q, zero[0])
        vd.scatter(model.block, q, -1)
        vd.scatter(colors, q, -1)
        vd.scatter(carriers.collider, q, -1)
        for j in vd.static(range(KIND_OFFSETS)):
            vd.scatter(adjacency.offsets, (q, j), 0)
        for j in vd.static(range(2)):
            vd.scatter(surface.neighbor_ranges, (q, j), 0)
    for r in vd.static(range(3)):
        if k < ranges[CLEAR_ROWS + 2 * r + 1]:
            vd.scatter(
                elements.vertices, (ranges[CLEAR_ROWS + 2 * r] + k, 0), -1
            )
    if k < ranges[CLEAR_NODES + 1]:
        vd.scatter(heights, ranges[CLEAR_NODES] + k, -1)
    if k < ranges[CLEAR_ATTACHMENTS + 1]:
        vd.scatter(
            attachments,
            (ranges[CLEAR_ATTACHMENTS] + k, ATTACH_COLLIDER),
            -1.0,
        )


@vd.kernel(workgroup_size=(SORT_LANES, 1, 1))
def count_buckets(
    keys: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    counts: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each bucket's count of the `count` keys equal to it. A workgroup per bucket."""
    b = vd.i32(group[0])
    lane = local[0]
    partial = vd.workgroup_storage(vd.i32, shape=(SORT_LANES,))
    total = 0
    k = vd.i32(lane)
    while k < vd.i32(count):
        if keys[k] == b:
            total += 1
        k += SORT_LANES
    partial[lane] = total
    vd.workgroup_barrier()
    for level in vd.static(range(SORT_LEVELS)):
        width = vd.u32((SORT_LANES // 2) >> level)
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        vd.scatter(counts, b, partial[0])


@vd.kernel(workgroup_size=(SORT_LANES, 1, 1))
def order_buckets(
    keys: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    order: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    buckets: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A stable counting sort's ordered write (`count_buckets` first): bucket `b`'s keys' indices ascending at
    `order[offsets[b]:offsets[b + 1]]`. A workgroup per bucket walks the keys a workgroup's width at a time and
    places its matches by a scan of their flags, so no write depends on scheduling. A key matching no bucket (-1) is
    not listed."""
    b = vd.i32(group[0])
    lane = vd.i32(local[0])
    scan = vd.workgroup_storage(vd.i32, shape=(SORT_LANES,))
    start = 0
    for c in range(b):
        start += counts[c]
    if lane == 0:
        vd.scatter(offsets, b, start)
        if b == vd.i32(buckets) - 1:
            vd.scatter(offsets, b + 1, start + counts[b])
    cursor = start
    for chunk in range((vd.i32(count) + SORT_LANES - 1) // SORT_LANES):
        i = chunk * SORT_LANES + lane
        flag = 0
        if i < vd.i32(count):
            if keys[i] == b:
                flag = 1
        scan[lane] = flag
        vd.workgroup_barrier()
        for level in vd.static(range(SORT_LEVELS)):
            value = scan[lane]
            if lane >= (1 << level):
                value = value + scan[lane - (1 << level)]
            vd.workgroup_barrier()
            scan[lane] = value
            vd.workgroup_barrier()
        if flag == 1:
            vd.scatter(order, cursor + scan[lane] - 1, i)
        cursor = cursor + scan[SORT_LANES - 1]
        vd.workgroup_barrier()


class SortBuckets(vd.Module):
    """The stable counting sort of `count` keys into `buckets` buckets (`count_buckets`, `order_buckets`)."""

    def __init__(self, count: int, buckets: int) -> None:
        super().__init__()
        self.count = int(count)
        self.buckets = int(buckets)

    def forward(
        self,
        keys: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        order: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    ) -> None:
        if self.buckets == 0:
            return
        count_buckets(
            keys, counts, np.uint32(self.count), grid=(self.buckets, 1, 1)
        )
        order_buckets(
            keys,
            counts,
            order,
            offsets,
            np.uint32(self.count),
            np.uint32(self.buckets),
            grid=(self.buckets, 1, 1),
        )


class PoolSort(vd.Module):
    """The particles sorted by color and, with surface trees, their nodes by height."""

    def __init__(self, tier: DeformableTier) -> None:
        super().__init__()
        self.tier = tier
        self.color_sort = SortBuckets(tier.all_particles, tier.colors)
        self.height_sort = SortBuckets(tier.worlds * tier.nodes, tier.heights)

    def forward(
        self,
        particle_colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        color_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        colors: ColorRows,
        heights: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        height_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        surface: SurfaceRows,
    ) -> None:
        self.color_sort(
            particle_colors, color_counts, colors.vertices, colors.offsets
        )
        if self.tier.heights > 0:
            self.height_sort(
                heights, height_counts, surface.refit, surface.levels
            )


class SpawnDeformable(vd.Module):
    """Writes the staged deformable's rows (module docstring), then sorts the pool (`PoolSort`). The colliders its
    holds name are posed where they start, so its carried vertices and soft attachments keep their places in them."""

    def __init__(self, real, tier: DeformableTier) -> None:
        super().__init__()
        t = tier
        self.real = real
        self.tier = tier
        self.sort = PoolSort(tier)
        self.row_grid = _groups(max(t.rows, t.faces + t.edges), SPAWN_LANES)
        self.hold_grid = _groups(max(t.particles, t.attachments), SPAWN_LANES)
        self.surface_grid = _groups(
            max(t.particles, t.faces, t.edges, t.neighbors, t.nodes),
            SPAWN_LANES,
        )

    def forward(
        self,
        staging: Staging,
        masses: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
        state: ParticleState,
        model: ParticleModel,
        carriers: Carriers,
        elements: ElementRows,
        adjacency: VertexElements,
        colors: ColorRows,
        colliders: ColliderRows,
        surface: SurfaceRows,
        attachments: vd.TensorView[
            REAL, (vd.dyn, ATTACH_FIELDS), vd.read_write
        ],
        particle_colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        color_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        heights: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        height_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    ) -> None:
        t = self.tier
        first_row = np.uint32(t.first_row)
        faces = np.uint32(t.worlds * t.faces)
        particle_grid = _groups(t.particles, SPAWN_LANES)
        spawn_particles(
            staging,
            state,
            model,
            particle_colors,
            carriers,
            grid=particle_grid,
            specializations={REAL: self.real},
        )
        spawn_rows(
            staging,
            elements,
            first_row,
            faces,
            grid=self.row_grid,
            specializations={REAL: self.real},
        )
        spawn_records(
            staging,
            elements,
            grid=_groups(t.rows, SPAWN_LANES),
            specializations={REAL: self.real},
        )
        spawn_adjacency(
            staging,
            elements,
            adjacency,
            first_row,
            faces,
            grid=particle_grid,
            specializations={REAL: self.real},
        )
        spawn_masses(
            staging,
            model,
            elements,
            adjacency,
            masses,
            grid=particle_grid,
            specializations={REAL: self.real},
        )
        spawn_inverse_masses(
            staging,
            model,
            masses,
            grid=particle_grid,
            specializations={REAL: self.real},
        )
        spawn_holds(
            staging,
            state,
            model,
            carriers,
            colliders,
            attachments,
            grid=self.hold_grid,
            specializations={REAL: self.real},
        )
        spawn_surface(
            staging,
            surface,
            heights,
            grid=self.surface_grid,
            specializations={REAL: self.real},
        )
        self.sort(
            particle_colors,
            color_counts,
            colors,
            heights,
            height_counts,
            surface,
        )


class ClearDeformable(vd.Module):
    """Empties the rows of `ranges` (`clear_block`), a despawned deformable's or a released one's attachments, then
    sorts the pool (`PoolSort`)."""

    def __init__(self, real, tier: DeformableTier) -> None:
        super().__init__()
        t = tier
        self.real = real
        self.tier = tier
        self.sort = PoolSort(tier)
        self.grid = _groups(
            max(t.particles, t.rows, t.faces, t.edges, t.nodes, t.attachments),
            SPAWN_LANES,
        )

    def forward(
        self,
        ranges: vd.TensorView[vd.i32, (CLEAR_FIELDS,), vd.read],
        state: ParticleState,
        model: ParticleModel,
        carriers: Carriers,
        elements: ElementRows,
        adjacency: VertexElements,
        colors: ColorRows,
        surface: SurfaceRows,
        attachments: vd.TensorView[
            REAL, (vd.dyn, ATTACH_FIELDS), vd.read_write
        ],
        particle_colors: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        color_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        heights: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        height_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    ) -> None:
        clear_block(
            ranges,
            state,
            model,
            particle_colors,
            carriers,
            adjacency,
            surface,
            elements,
            heights,
            attachments,
            grid=self.grid,
            specializations={REAL: self.real},
        )
        self.sort(
            particle_colors,
            color_counts,
            colors,
            heights,
            height_counts,
            surface,
        )


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def free_pool_systems(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    system: SystemRows,
    width: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each of the pool's systems' tables (`free_system`). The systems pass whole: a Module's storage contracts are
    inferred only from parameters it passes on by name, not from their fields."""
    y = gid[0]
    if y < count:
        free_system(
            bodies,
            system.free,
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


class ClearReactions(vd.Module):
    """Every collider's reaction zeroed, where a step's reactions start to sum, and every system's step cleared and
    a free system's tables written from its frame's row (`free_system`), after the bodies' rows and the
    articulations' tables load for the step."""

    def __init__(self, real, tier: DeformableTier) -> None:
        super().__init__()
        self.real = real
        self.tier = tier

    def forward(
        self,
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read_write],
        system: SystemRows,
    ) -> None:
        tier = self.tier
        slots = tier.slots
        clear_reactions(
            reactions,
            np.uint32(slots),
            grid=_groups(slots, REACTION_LANES),
            specializations={REAL: self.real},
        )
        systems = tier.worlds * tier.colliders.bodies
        if systems:
            free_pool_systems(
                bodies,
                system,
                np.int32(tier.colliders.width),
                np.uint32(systems),
                grid=_groups(systems, CONTACT_LANES),
                specializations={REAL: self.real},
            )


# ---- the host ------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class DeformableMaterial:
    """A material row (module docstring). The reduced forms take a unit section, a thickness of 1 or a rod section
    of area 1, so `young` is the membrane's or the rod's stretch stiffness and `density` its areal or linear
    density."""

    density: float
    young: float
    poisson: float = 0.3
    damping: float = 0.0
    thickness: float = 0.0
    shell_bending: float = 0.0
    radius: float = 0.0
    rod_bending: float = 0.0

    def row(self) -> np.ndarray:
        values = np.zeros(MATERIAL_FIELDS)
        values[MAT_DENSITY] = self.density
        values[MAT_YOUNG] = self.young
        values[MAT_POISSON] = self.poisson
        values[MAT_DAMPING] = self.damping
        values[MAT_THICKNESS] = self.thickness
        values[MAT_SHELL_BENDING] = self.shell_bending
        values[MAT_RADIUS] = self.radius
        values[MAT_ROD_BENDING] = self.rod_bending
        return values

    @staticmethod
    def cloth(
        density: float = 0.2,
        stretch: float = 1.0e3,
        poisson: float = 0.3,
        bending: float = 1.0e-5,
        damping: float = 0.0,
    ) -> "DeformableMaterial":
        """A membrane of `stretch` (N/m), areal `density` (kg/m^2) and hinge `bending` (N m)."""
        return DeformableMaterial(
            density,
            stretch,
            poisson,
            damping,
            thickness=1.0,
            shell_bending=bending,
        )

    @staticmethod
    def solid(
        density: float = 1.0e3,
        young: float = 1.0e5,
        poisson: float = 0.3,
        damping: float = 0.0,
    ) -> "DeformableMaterial":
        return DeformableMaterial(density, young, poisson, damping)

    @staticmethod
    def rod(
        density: float = 0.05,
        stretch: float = 1.0e3,
        bending: float = 1.0e-3,
        damping: float = 0.0,
    ) -> "DeformableMaterial":
        """A cable of axial `stretch` (N), linear `density` (kg/m) and bending stiffness `bending` (N m^2)."""
        return DeformableMaterial(
            density,
            stretch,
            0.0,
            damping,
            radius=float(np.sqrt(1.0 / np.pi)),
            rod_bending=bending,
        )


@dataclass(frozen=True)
class Hold:
    """Deformable vertices held to collider slot `collider` of their world, or to the world for None, by a spring
    of `stiffness` (N/m), 0 for hard: a hard hold to the world pins them, to a collider carries them
    (`Carriers`)."""

    vertices: Sequence[int]
    collider: int | None = None
    stiffness: float = 0.0


@dataclass(frozen=True, eq=False)
class DeformableSpawn:
    """A deformable to spawn (`DeformablePool.spawn`): the deformable of `derivation` (`libvcore.deformables.
    derive_*`) at rest at `rest` (its simulation mesh's positions), placed by the (w, x, y, z) `orientation` and
    `position`, of `material`, with its `holds` and its particles' `drag`; a `mass` (kg) replaces the density's
    total. With `self_contact` its surface collides with itself, when its derivation has self-contact tables (a
    manifold surface). Those tables' tree, which it holds whenever the tier holds trees, is what its world's
    continua meet its surface by. It does not collide with its world's colliders `ignores`, those moving with what
    holds it."""

    derivation: dict
    rest: np.ndarray
    material: DeformableMaterial
    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    orientation: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)
    drag: float = 0.0
    holds: Sequence[Hold] = ()
    self_contact: bool = False
    mass: float | None = None
    ignores: Sequence[int] = ()

    @property
    def attachments(self) -> int:
        """The soft attachment rows its holds take."""
        return sum(
            len(np.asarray(h.vertices).reshape(-1))
            for h in self.holds
            if h.stiffness > 0.0
        )


class Ranges:
    """The free rows of one world's slab of a pool, first fit."""

    def __init__(self, capacity: int) -> None:
        self.capacity = int(capacity)
        self.free: list[tuple[int, int]] = (
            [(0, self.capacity)] if self.capacity else []
        )

    def take(self, count: int) -> int | None:
        if count == 0:
            return 0
        for k, (start, size) in enumerate(self.free):
            if size >= count:
                if size == count:
                    del self.free[k]
                else:
                    self.free[k] = (start + count, size - count)
                return start
        return None

    def give(self, start: int, count: int) -> None:
        if count == 0:
            return
        self.free.append((start, count))
        self.free.sort()
        merged: list[tuple[int, int]] = []
        for s, n in self.free:
            if merged and merged[-1][0] + merged[-1][1] == s:
                merged[-1] = (merged[-1][0], merged[-1][1] + n)
            else:
                merged.append((s, n))
        self.free = merged


# The pools a world's deformables take rows from, with the tier field that sizes each.
POOLS = (
    ("particles", "particles"),
    ("rows", "rows"),
    ("faces", "faces"),
    ("edges", "edges"),
    ("entries", "entries"),
    ("neighbors", "neighbors"),
    ("nodes", "nodes"),
    ("attachments", "attachments"),
)


@dataclass(frozen=True)
class DeformableBlock:
    """A spawned deformable's rows: per pool its first row (global, a surface face or edge counted among the faces
    or the edges) and its count, and each solve kind's first element row and count."""

    world: int
    block: int
    rows: dict[str, tuple[int, int]]
    kinds: dict[str, tuple[int, int]]

    @property
    def particles(self) -> slice:
        first, count = self.rows["particles"]
        return slice(first, first + count)

    @property
    def count(self) -> int:
        return self.rows["particles"][1]


def derivation_counts(derivation: dict) -> dict[str, int]:
    """What a derivation takes of each pool, with self-contact."""
    surface = derivation["surface"]
    tables = surface["self_contact"]
    return {
        "particles": int(derivation["particles"]),
        "rows": sum(
            int(derivation["elements"][kind].shape[0]) for kind in SOLVE_KINDS
        ),
        "faces": int(surface["faces"].shape[0]),
        "edges": int(surface["edges"].shape[0]),
        "entries": sum(
            int(np.asarray(entries).reshape(-1, 2).shape[0])
            for _offsets, entries in (
                *(derivation["adjacency"][kind] for kind in SOLVE_KINDS),
                *surface["adjacency"],
            )
        ),
        "neighbors": 0 if tables is None else int(len(tables["neighbors"])),
        "nodes": 0 if tables is None else int(len(tables["tree_heights"])),
        "heights": (
            0
            if tables is None or len(tables["tree_heights"]) == 0
            else int(np.max(tables["tree_heights"])) + 1
        ),
        "colors": int(len(derivation["color_offsets"]) - 1),
    }


def fitting_tier(
    spawns: Sequence[DeformableSpawn],
    worlds: int = 1,
    colliders=None,
    blocks: int | None = None,
    trees: bool = False,
) -> DeformableTier:
    """The least tier holding `spawns` in each of `worlds` worlds, with self-contact when any asks for it and their
    surface trees then or with `trees`."""
    counts = [derivation_counts(s.derivation) for s in spawns]
    self_contact = any(s.self_contact for s in spawns)

    def total(name: str) -> int:
        return sum(c[name] for c in counts)

    particles = (
        -(-max(total("particles"), 1) // REACTION_LANES) * REACTION_LANES
    )
    return DeformableTier(
        worlds=worlds,
        particles=particles,
        rows=total("rows"),
        faces=total("faces"),
        edges=total("edges"),
        entries=total("entries"),
        neighbors=total("neighbors") if self_contact else 0,
        blocks=len(spawns) if blocks is None else blocks,
        attachments=sum(s.attachments for s in spawns),
        colliders=NO_COLLIDERS if colliders is None else colliders,
        colors=max([c["colors"] for c in counts] + [1]),
        heights=(
            max(c["heights"] for c in counts) if self_contact or trees else 0
        ),
    )


_NUMPY = {vd.f64: np.float64, vd.f32: np.float32}


@dataclass
class _World:
    ranges: dict[str, Ranges]
    blocks: list[DeformableBlock | None]
    meshes: list[ColliderMesh] = field(default_factory=list)
    bodies: list[list[int]] = field(default_factory=list)
    articulations: list[list[int]] = field(default_factory=list)


class DeformablePool:
    """The pooled deformables of every world of `tier`, their colliders and their block descent step. A world's
    gravity and ground are its row (`set_world`); its colliders fill its slots (`set_colliders`), each posed where
    the next step starts (`set_collider_pose`), and each of its responding bodies groups some of them
    (`set_body`). `spawn` places a derivation's deformable in a world, `despawn` takes it out. With
    `options.reactions` each collider's impulse from the deformables over a step sums in `reactions`."""

    def __init__(
        self, tier: DeformableTier, real=None, options: VbdOptions | None = None
    ) -> None:
        real = device_real(real)
        if tier.blocks > MAX_BLOCKS:
            raise ValueError(
                f"a world holds at most {MAX_BLOCKS} deformables, not {tier.blocks}"
            )
        self.tier = tier
        self.real = real
        self.options = VbdOptions() if options is None else options
        dtype = _NUMPY[real]
        self.dtype = dtype
        t = tier
        w = t.worlds
        n = t.all_particles

        def reals(shape, fill=0.0) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.full(shape, fill, dtype=dtype))

        def ints(shape, fill=0) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.full(shape, fill, dtype=np.int32))

        def rows(count: int) -> int:
            return max(count, 1)

        self.state = ParticleState(
            x=reals((rows(n), 3)),
            v=reals((rows(n), 3)),
            previous=reals((rows(n), 3)),
            inertial=reals((rows(n), 3)),
            acceleration=reals((rows(n), 3)),
            pushed=reals((rows(n), 3)),
            lagged=reals((rows(n), 3)),
        )
        self.model = ParticleModel(
            inverse_mass=reals((rows(n),)),
            pinned=ints((rows(n),), EMPTY),
            drag=reals((rows(n),)),
            block=ints((rows(n),), -1),
        )
        self.carriers = Carriers(
            collider=ints((rows(n),), -1), point=reals((rows(n), 3))
        )
        self.particle_colors = ints((rows(n),), -1)
        vertices = np.zeros((rows(t.element_rows), ELEMENT_CORNERS), np.int32)
        vertices[:, 0] = -1
        self.elements = ElementRows(
            vertices=vd.storage.from_numpy(vertices),
            records=reals((rows(t.element_rows), RECORD_FIELDS)),
        )
        self.adjacency = VertexElements(
            offsets=ints((rows(n), KIND_OFFSETS)),
            entries=ints((rows(w * t.entries), ENTRY_FIELDS)),
        )
        self.colors = ColorRows(
            vertices=ints((rows(n),)), offsets=ints((t.colors + 1,))
        )
        self.color_counts = ints((t.colors,))
        nodes = w * t.nodes
        self.surface = SurfaceRows(
            faces=ints((rows(w * t.faces), FACE_FIELDS)),
            edges=ints((rows(w * t.edges), EDGE_FIELDS)),
            neighbor_ranges=ints((rows(n), 2)),
            neighbors=ints((rows(w * t.neighbors),)),
            trees=ints((rows(w * t.blocks), TREE_FIELDS)),
            bounds=reals((rows(nodes), 6)),
            links=ints((rows(nodes), 2)),
            refit=ints((rows(nodes),)),
            levels=ints((t.heights + 1,)),
        )
        self.heights = ints((rows(nodes),), -1)
        self.height_counts = ints((rows(t.heights),))
        bounds = np.zeros((rows(t.contact_rows), BOUND_FIELDS), dtype)
        bounds[:, BOUND] = UNBOUNDED
        bounds[:, BOUND_SELF] = UNBOUNDED
        self.contacts = VertexContacts(
            records=reals(
                (rows(t.contact_rows), VERTEX_CONTACTS, CONTACT_FIELDS)
            ),
            bounds=vd.storage.from_numpy(bounds),
        )
        attachments = np.zeros((rows(w * t.attachments), ATTACH_FIELDS), dtype)
        attachments[:, ATTACH_COLLIDER] = -1.0
        self.attachments = vd.storage.from_numpy(attachments)
        self.world_rows = reals((w, WORLD_FIELDS))
        self.settings = reals((PARTICLE_SETTINGS,))
        slots = rows(t.slots)
        self.colliders = ColliderRows(
            vertices=reals((1, 3)),
            triangles=ints((1, 9)),
            sides=reals((1, 3, 3)),
            neighbor_offsets=ints((1,)),
            neighbors=ints((1,)),
            bounds=reals((1, 6)),
            links=ints((1, 2)),
            roots=ints((slots, 2)),
            spans=reals((slots, SPAN_FIELDS)),
            motion=vd.storage.from_numpy(
                np.tile(
                    pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1)
                ).astype(dtype)
            ),
        )
        self.body_offsets = ints((rows(w * t.colliders.bodies) + 1,))
        self.body_members = ints((slots,))
        self.bodies = reals((rows(w * t.colliders.bodies), BODY_FIELDS))
        self.body = BodyRows(
            steps=reals((rows(w * t.colliders.bodies), STEP_FIELDS)),
            terms=reals((slots, TERM_FIELDS)),
            slots=ints((slots,), -1),
        )
        systems = rows(w * t.colliders.bodies)
        width = t.colliders.width
        triangle = width * (width + 1) // 2
        self.system_solve = SystemRows(
            dofs=ints((systems,)),
            offsets=ints((systems + 1,)),
            members=ints((systems,)),
            free=ints((systems,), -1),
            mass=reals((systems, triangle)),
            inverse=reals((systems, triangle)),
            jacobian=reals((systems, 6, width)),
            change=reals((systems, width)),
            hessian=reals((systems, triangle)),
            solution=reals((systems, width)),
            taken=reals((systems, width)),
            moved=reals((systems, width)),
            warm=reals((systems, width)),
        )
        # Per collider slot the world's blocks that do not collide with it, one bit each.
        self.ignores = ints((slots,))
        self.reactions = reals((slots, 6))
        self.impulses = reals((slots, 6))
        # The device coupling's rows (`deformable_coupling`); the host sizes the rigid rows to its scene's.
        responders = rows(w * t.colliders.bodies)
        entries = rows((w + 1) * t.colliders.library)
        self.library = LibraryRows(
            shapes=ints((entries,)),
            roots=ints((entries, 2)),
            offsets=ints((w + 2,)),
        )
        self.coupling = CouplingRows(
            settings=reals((COUPLING_SETTINGS,)),
            pins=ints((slots,), -1),
            holders=ints((rows(w * t.blocks * t.colliders.colliders),), -1),
            extents=reals((w, EXTENT_FIELDS)),
            slot_shapes=ints((slots,), -1),
            starts=reals((slots, START_FIELDS)),
            body_rows=ints((responders,), -1),
            counts=ints((responders + 1,)),
            members=ints((slots,)),
        )
        self.owners = SystemOwners(
            tree=ints((systems,), -1), body=ints((systems,), -1)
        )
        self.trees = empty_trees(self.real)
        self.rigid = empty_rigid(self.real)
        layout = np.zeros(LAYOUT_FIELDS, np.int32)
        if t.heights > 0:
            layout[LAYOUT_FIRST_FACE] = t.first_row
            layout[LAYOUT_BLOCKS] = t.blocks
            layout[LAYOUT_WORLDS] = w
        self.opening = SurfaceOpening(
            x=reals((rows(n), 3)),
            end=reals((rows(n), 3)),
            bounds=reals((rows(nodes), 6)),
            layout=vd.storage.from_numpy(layout),
        )
        self.delivery_partials = reals((rows(n // REACTION_LANES), 6))
        self.delivery = reals((w,), 1.0)
        self._staging = self._staging_storages()
        self._masses = reals((rows(t.particles),))
        self._clear = ints((CLEAR_FIELDS,))
        self._worlds = [
            _World(
                {name: Ranges(self._capacity(cap)) for name, cap in POOLS},
                [None] * t.blocks,
            )
            for _ in range(w)
        ]
        for world in range(w):
            self.set_world(world)
        self._tables_built = False
        self._write_colliders()
        self.substep_module = VbdSubstep(real, tier, self.options)
        self.spawn_module = SpawnDeformable(real, tier)
        self.clear_module = ClearDeformable(real, tier)
        self.reactions_module = ClearReactions(real, tier)
        self.detection_module = ContactDetection(real, tier)
        self.sweep_module = VbdIterations(
            real, tier, 1, self.options.solve_team(), False
        )
        self.surfaces_module = OpenSurfaces(real, tier)
        # Whether the surfaces opened over the coming step, and whether the particles may hold a continuum's pushes.
        self._surfaces_open = False
        self._pushes = False
        self.h = 0.0

    def _capacity(self, name: str) -> int:
        return getattr(self.tier, name)

    def _staging_storages(self) -> Staging:
        t = self.tier
        dtype = self.dtype

        def reals(shape) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.zeros(shape, dtype=dtype))

        def ints(shape) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(np.zeros(shape, dtype=np.int32))

        def rows(count: int) -> int:
            return max(count, 1)

        return Staging(
            counts=ints((STAGE_FIELDS,)),
            reals=reals((STAGE_REALS,)),
            positions=reals((rows(t.particles), 3)),
            colors=ints((rows(t.particles),)),
            holds=ints((rows(t.particles),)),
            corners=ints((rows(t.rows), ELEMENT_CORNERS)),
            hinge_faces=ints((rows(t.rows), 2)),
            surface=ints((rows(t.faces + t.edges), 3)),
            offsets=ints((len(ROW_KINDS), t.particles + 1)),
            entries=ints((rows(t.entries), 2)),
            face_table=ints((rows(t.faces), FACE_FIELDS)),
            thirds=ints((rows(t.edges), EDGE_FIELDS)),
            neighbor_offsets=ints((t.particles + 1,)),
            neighbors=ints((rows(t.neighbors),)),
            nodes=ints((rows(t.nodes), NODE_FIELDS)),
            soft=ints((rows(t.attachments), SOFT_FIELDS)),
            stiffness=reals((rows(t.attachments),)),
        )

    # ---- worlds and colliders ----------------------------------------------------------------------------------

    def set_world(
        self,
        world: int,
        gravity=(0.0, 0.0, -GRAVITY),
        ground: Plane | None = FLAT_GROUND,
    ) -> None:
        """World `world`'s gravity and ground plane (None for none)."""
        row = np.zeros(WORLD_FIELDS)
        row[WORLD_GRAVITY : WORLD_GRAVITY + 3] = gravity
        if ground is not None:
            normal = np.asarray(ground.normal, dtype=np.float64)
            row[WORLD_PLANE_NORMAL : WORLD_PLANE_NORMAL + 3] = (
                normal / np.linalg.norm(normal)
            )
            row[WORLD_PLANE_OFFSET] = ground.offset
            row[WORLD_CONTACT] = 1.0
        self.world_rows[world : world + 1] = row[None].astype(self.dtype)

    def set_colliders(
        self,
        world: int,
        colliders: Sequence[ColliderMesh],
        bodies: Sequence[Sequence[int]] = (),
        articulations: Sequence[Sequence[int]] = (),
    ) -> None:
        """Replaces world `world`'s colliders, responding bodies (lists of its collider slots) and articulations
        (lists of its bodies, links of one tree each, whose tables `coupling.load_articulations` writes before each
        step); every other body is a free body's, its system from its row. Every collider starts at the identity
        pose and every body's row is empty, so poses and bodies are set after. Its soft attachments must name
        colliders that remain."""
        c = self.tier.colliders
        if len(colliders) > c.colliders or len(bodies) > c.bodies:
            raise ValueError(
                f"{len(colliders)} colliders and {len(bodies)} bodies exceed the world's {c.colliders} and {c.bodies}"
            )
        for body in bodies:
            if any(m < 0 or m >= len(colliders) for m in body):
                raise ValueError(
                    "a responding body names a collider that does not exist"
                )
        jointed = [f for frames in articulations for f in frames]
        if any(f < 0 or f >= len(bodies) for f in jointed) or len(
            set(jointed)
        ) != len(jointed):
            raise ValueError(
                "an articulation names a body that does not exist or another articulation's"
            )
        if articulations and c.dofs == 0:
            raise ValueError("the tier's colliders hold no articulation's dofs")
        state = self._worlds[world]
        state.meshes = list(colliders)
        state.bodies = [list(body) for body in bodies]
        state.articulations = [list(frames) for frames in articulations]
        self._write_colliders()
        slots = c.colliders
        first = world * slots
        self.colliders.motion[first : first + max(slots, 0)] = np.tile(
            pose_row(np.zeros(3), (1.0, 0.0, 0.0, 0.0)), (slots, 1)
        ).astype(self.dtype)
        b = c.bodies
        if b:
            self.bodies[world * b : (world + 1) * b] = np.zeros(
                (b, BODY_FIELDS), self.dtype
            )

    def _write_colliders(self) -> None:
        """The collider tables of every world's slots, packed; a slot past a world's colliders holds an empty mesh,
        a world's responding bodies its rows from `world * bodies`, and its systems, its articulations then a free
        body's per other body, its rows from the same."""
        t = self.tier
        c = t.colliders
        empty = ColliderMesh(np.zeros((0, 3)), np.zeros((0, 3), dtype=np.int64))
        meshes, bodies, systems, free = [], [], [], []
        for w, state in enumerate(self._worlds):
            meshes += state.meshes + [empty] * (c.colliders - len(state.meshes))
            bodies += [
                [w * c.colliders + m for m in body] for body in state.bodies
            ] + [[] for _ in range(c.bodies - len(state.bodies))]
            jointed = {f for frames in state.articulations for f in frames}
            loose = [[f] for f in range(len(state.bodies)) if f not in jointed]
            spare = c.bodies - len(state.articulations) - len(loose)
            systems += [
                [w * c.bodies + f for f in frames]
                for frames in state.articulations + loose
            ] + [[] for _ in range(spare)]
            free += (
                [-1] * len(state.articulations)
                + [1] * len(loose)
                + [-1] * spare
            )
        if systems:
            self.system_solve.offsets[0 : len(systems) + 1] = np.cumsum(
                [0] + [len(frames) for frames in systems]
            ).astype(np.int32)
            members = [f for frames in systems for f in frames]
            if members:
                self.system_solve.members[0 : len(members)] = np.array(
                    members, np.int32
                )
            self.system_solve.free[0 : len(free)] = np.array(free, np.int32)
            self.system_solve.dofs[0 : len(free)] = np.zeros(
                len(free), np.int32
            )
            still = np.zeros((len(free), c.width), self.dtype)
            self.system_solve.change[0 : len(free)] = still
            self.system_solve.warm[0 : len(free)] = still
        tables = collider_tables(meshes, bodies, t.pooled_colliders)
        rows = self.colliders
        if not self._tables_built:
            # The tables' extents are the tier's; the storages are made once at them.
            self.colliders = ColliderRows(
                vertices=vd.storage.from_numpy(
                    tables["vertices"].astype(self.dtype)
                ),
                triangles=vd.storage.from_numpy(
                    tables["triangles"].astype(np.int32)
                ),
                sides=vd.storage.from_numpy(tables["sides"].astype(self.dtype)),
                neighbor_offsets=vd.storage.from_numpy(
                    tables["neighbor_offsets"].astype(np.int32)
                ),
                neighbors=vd.storage.from_numpy(
                    tables["neighbors"].astype(np.int32)
                ),
                bounds=vd.storage.from_numpy(
                    tables["bounds"].astype(self.dtype)
                ),
                links=vd.storage.from_numpy(tables["links"].astype(np.int32)),
                roots=vd.storage.from_numpy(tables["roots"].astype(np.int32)),
                spans=rows.spans,
                motion=rows.motion,
            )
            self.body_offsets = vd.storage.from_numpy(
                tables["body_offsets"].astype(np.int32)
            )
            self.body_members = vd.storage.from_numpy(
                tables["body_members"].astype(np.int32)
            )
            self._tables_built = True
            return
        for name in ("vertices", "sides", "bounds"):
            getattr(self.colliders, name)[0 : tables[name].shape[0]] = tables[
                name
            ].astype(self.dtype)
        for name in (
            "triangles",
            "neighbor_offsets",
            "neighbors",
            "links",
            "roots",
        ):
            getattr(self.colliders, name)[0 : tables[name].shape[0]] = tables[
                name
            ].astype(np.int32)
        self.body_offsets[0 : tables["body_offsets"].shape[0]] = tables[
            "body_offsets"
        ].astype(np.int32)
        self.body_members[0 : tables["body_members"].shape[0]] = tables[
            "body_members"
        ].astype(np.int32)

    def slot(self, world: int, collider: int) -> int:
        return world * self.tier.colliders.colliders + collider

    def set_collider_pose(
        self,
        world: int,
        collider: int,
        position,
        orientation=(1.0, 0.0, 0.0, 0.0),
        linear=(0.0, 0.0, 0.0),
        angular=(0.0, 0.0, 0.0),
    ) -> None:
        """World `world`'s collider `collider`'s frame, (w, x, y, z) orientation, and linear and angular velocity
        (world frame), where the next step starts."""
        s = self.slot(world, collider)
        row = pose_row(position, orientation, linear, angular)
        self.colliders.motion[s : s + 1] = row[None].astype(self.dtype)

    def set_body(
        self,
        world: int,
        index: int,
        mass: float,
        inertia,
        center,
        linear=(0.0, 0.0, 0.0),
    ) -> None:
        """World `world`'s responding body `index`'s mass, rotational inertia (3x3, world axes) and center of mass
        where the next step starts, and that center's velocity along its colliders' motion; its response starts at
        zero. A mass of 0 holds it to the motion."""
        row = np.zeros(BODY_FIELDS)
        if mass > 0.0:
            row[BODY_INVERSE_MASS] = 1.0 / mass
            i = np.linalg.inv(np.asarray(inertia, dtype=np.float64))
            row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6] = i[
                [0, 1, 2, 0, 0, 1], [0, 1, 2, 1, 2, 2]
            ]
        row[BODY_CENTER : BODY_CENTER + 3] = center
        row[BODY_LINEAR : BODY_LINEAR + 3] = linear
        b = world * self.tier.colliders.bodies + index
        self.bodies[b : b + 1] = row[None].astype(self.dtype)

    def body_rows(self, world: int) -> np.ndarray:
        """World `world`'s responding bodies' rows (`BODY_*`)."""
        b = self.tier.colliders.bodies
        count = len(self._worlds[world].bodies)
        return self.bodies.to_numpy()[world * b : world * b + count].astype(
            np.float64
        )

    def poses(self, world: int) -> np.ndarray:
        """World `world`'s colliders' motion rows (`POSE_*`), where the next substep starts."""
        first = self.slot(world, 0)
        count = len(self._worlds[world].meshes)
        return self.colliders.motion.to_numpy()[first : first + count].astype(
            np.float64
        )

    def collider_reactions(self, world: int) -> np.ndarray:
        """World `world`'s colliders' impulses from the deformables over the last step: the torque about the
        collider's origin where each substep ends, then the force, in world axes."""
        first = self.slot(world, 0)
        count = len(self._worlds[world].meshes)
        return self.reactions.to_numpy()[first : first + count].astype(
            np.float64
        )

    # ---- spawning ----------------------------------------------------------------------------------------------

    def spawn(self, world: int, spawn: DeformableSpawn) -> DeformableBlock:
        """Spawns `spawn`'s deformable in world `world`. Its holds' colliders are posed before
        (`set_collider_pose`) so the carried vertices and the soft attachments keep their places in them."""
        t = self.tier
        state = self._worlds[world]
        derivation = spawn.derivation
        counts = derivation_counts(derivation)
        tables = derivation["surface"]["self_contact"]
        tree = tables is not None and counts["nodes"] > 0 and t.heights > 0
        colliding = spawn.self_contact and tree
        if spawn.self_contact and tables is not None and not t.self_contact:
            raise ValueError("the tier has no self-contact")
        if not colliding:
            counts["neighbors"] = 0
        if not tree:
            counts["nodes"] = 0
        if counts["colors"] > t.colors:
            raise ValueError(
                f"{counts['colors']} colors exceed the tier's {t.colors}"
            )
        if tree and counts["heights"] > t.heights:
            raise ValueError(
                f"a surface tree of height {counts['heights']} exceeds the tier's {t.heights}"
            )
        holds_by_vertex = np.full(
            counts["particles"], HOLD_NONE, dtype=np.int32
        )
        soft = []
        for hold in spawn.holds:
            vertices = np.asarray(hold.vertices, dtype=np.int64).reshape(-1)
            if np.any((vertices < 0) | (vertices >= counts["particles"])):
                raise ValueError(
                    "a hold names a vertex the deformable does not have"
                )
            if hold.collider is not None and not (
                0 <= hold.collider < len(state.meshes)
            ):
                raise ValueError(
                    "a hold names a collider its world does not have"
                )
            if hold.stiffness > 0.0:
                if hold.collider is None:
                    raise ValueError("a soft hold is to a collider")
                soft += [
                    (int(v), hold.collider, hold.stiffness) for v in vertices
                ]
            else:
                taken = holds_by_vertex[vertices] != HOLD_NONE
                if np.any(taken):
                    raise ValueError("a vertex has at most one hard hold")
                holds_by_vertex[vertices] = (
                    HOLD_WORLD
                    if hold.collider is None
                    else self.slot(world, hold.collider)
                )
        counts["attachments"] = len(soft)
        if spawn.mass is not None and not spawn.mass > 0.0:
            raise ValueError("a deformable's mass is positive")
        ignores = sorted({int(c) for c in spawn.ignores})
        if any(c < 0 or c >= len(state.meshes) for c in ignores):
            raise ValueError(
                "a deformable ignores a collider its world does not have"
            )
        block = next((k for k, b in enumerate(state.blocks) if b is None), None)
        if block is None:
            raise ValueError(
                f"world {world} holds {t.blocks} deformables already"
            )
        taken: dict[str, int] = {}
        for name, _cap in POOLS:
            start = state.ranges[name].take(counts[name])
            if start is None:
                for done, first in taken.items():
                    state.ranges[done].give(first, counts[done])
                raise ValueError(
                    f"world {world} has no room for {counts[name]} {name}"
                )
            taken[name] = start
        rows = {
            name: (world * self._capacity(cap) + taken[name], counts[name])
            for name, cap in POOLS
        }
        kind_rows = {}
        row = rows["rows"][0]
        for kind in SOLVE_KINDS:
            n = int(derivation["elements"][kind].shape[0])
            kind_rows[kind] = (row, n)
            row += n
        handle = DeformableBlock(
            world, world * t.blocks + block, rows, kind_rows
        )
        state.blocks[block] = handle
        self._stage(handle, spawn, holds_by_vertex, soft, tree, colliding)
        self.spawn_module(*self.spawn_arguments())
        for c in ignores:
            s = self.slot(world, c)
            self.ignores[s : s + 1] = self.ignores.to_numpy()[s : s + 1] | (
                1 << block
            )
        return handle

    def _stage(
        self,
        handle: DeformableBlock,
        spawn: DeformableSpawn,
        holds: np.ndarray,
        soft: list,
        tree: bool,
        colliding: bool,
    ) -> None:
        t = self.tier
        s = self._staging
        rows = handle.rows
        n = rows["particles"][1]
        derivation = spawn.derivation
        rest = np.asarray(spawn.rest, dtype=np.float64).reshape(-1, 3)
        if rest.shape[0] != n:
            raise ValueError(
                "the rest positions are not the derivation's particles"
            )
        elements = derivation["elements"]
        surface = derivation["surface"]
        counts = np.zeros(STAGE_FIELDS, dtype=np.int32)
        counts[STAGE_PARTICLES] = n
        for k, kind in enumerate(SOLVE_KINDS):
            counts[STAGE_ROWS + k] = elements[kind].shape[0]
        faces = np.asarray(surface["faces"], dtype=np.int64).reshape(-1, 3)
        edges = np.asarray(surface["edges"], dtype=np.int64).reshape(-1, 2)
        counts[STAGE_FACES] = faces.shape[0]
        counts[STAGE_EDGES] = edges.shape[0]
        counts[STAGE_NEIGHBORS] = rows["neighbors"][1]
        counts[STAGE_NODES] = rows["nodes"][1]
        counts[STAGE_SOFT] = len(soft)
        counts[STAGE_PARTICLE_BASE] = rows["particles"][0]
        counts[STAGE_ROW_BASE] = rows["rows"][0]
        counts[STAGE_FACE_BASE] = rows["faces"][0]
        counts[STAGE_EDGE_BASE] = rows["edges"][0]
        counts[STAGE_ENTRY_BASE] = rows["entries"][0]
        counts[STAGE_NEIGHBOR_BASE] = rows["neighbors"][0]
        counts[STAGE_NODE_BASE] = rows["nodes"][0]
        counts[STAGE_BLOCK] = handle.block
        corners = np.zeros((max(t.rows, 1), ELEMENT_CORNERS), dtype=np.int32)
        hinge_faces = np.zeros((max(t.rows, 1), 2), dtype=np.int32)
        r = 0
        for kind in SOLVE_KINDS:
            e = np.asarray(elements[kind], dtype=np.int64)
            e = e.reshape(-1, e.shape[1] if e.ndim == 2 and e.size else 1)
            if e.shape[0]:
                corners[r : r + e.shape[0], : e.shape[1]] = e
                if kind == HINGES:
                    hinge_faces[r : r + e.shape[0]] = np.asarray(
                        derivation["hinge_faces"], dtype=np.int64
                    ).reshape(-1, 2)
            r += e.shape[0]
        surface_rows = np.zeros((max(t.faces + t.edges, 1), 3), dtype=np.int32)
        surface_rows[: faces.shape[0]] = faces
        surface_rows[faces.shape[0] : faces.shape[0] + edges.shape[0], :2] = (
            edges
        )
        offsets = np.zeros((len(ROW_KINDS), t.particles + 1), dtype=np.int32)
        entries = np.zeros((max(t.entries, 1), 2), dtype=np.int32)
        start = 0
        adjacency = [
            derivation["adjacency"][kind] for kind in SOLVE_KINDS
        ] + list(surface["adjacency"])
        for k, (kind_offsets, kind_entries) in enumerate(adjacency):
            kind_entries = np.asarray(kind_entries, dtype=np.int64).reshape(
                -1, 2
            )
            counts[STAGE_ENTRY_STARTS + k] = start
            offsets[k, : n + 1] = kind_offsets
            entries[start : start + kind_entries.shape[0]] = kind_entries
            start += kind_entries.shape[0]
        face_table = np.zeros((max(t.faces, 1), FACE_FIELDS), dtype=np.int32)
        thirds = np.zeros((max(t.edges, 1), EDGE_FIELDS), dtype=np.int32)
        neighbor_offsets = np.zeros(t.particles + 1, dtype=np.int32)
        neighbors = np.zeros(max(t.neighbors, 1), dtype=np.int32)
        nodes = np.zeros((max(t.nodes, 1), NODE_FIELDS), dtype=np.int32)
        tables = surface["self_contact"]
        if colliding:
            thirds[: edges.shape[0]] = np.asarray(
                tables["edge_thirds"]
            ).reshape(-1, EDGE_FIELDS)
            neighbor_offsets[: n + 1] = tables["neighbor_offsets"]
            listed = np.asarray(tables["neighbors"])
            neighbors[: listed.size] = listed
        if tree:
            face_table[: faces.shape[0]] = np.asarray(tables["faces"]).reshape(
                -1, FACE_FIELDS
            )
            links = np.asarray(tables["tree_links"]).reshape(-1, 2)
            nodes[: links.shape[0], NODE_ESCAPE] = links[:, 0]
            nodes[: links.shape[0], NODE_FACE] = links[:, 1]
            nodes[: links.shape[0], NODE_HEIGHT] = tables["tree_heights"]
        holds_row = np.full(max(t.particles, 1), HOLD_NONE, dtype=np.int32)
        holds_row[:n] = holds
        soft_rows = np.zeros(
            (max(t.attachments, 1), SOFT_FIELDS), dtype=np.int32
        )
        stiffness = np.zeros(max(t.attachments, 1))
        for k, (vertex, collider, k_spring) in enumerate(soft):
            soft_rows[k] = (
                vertex,
                self.slot(handle.world, collider),
                rows["attachments"][0] + k,
            )
            stiffness[k] = k_spring
        values = np.zeros(STAGE_REALS)
        values[STAGE_MATERIAL : STAGE_MATERIAL + MATERIAL_FIELDS] = (
            spawn.material.row()
        )
        values[STAGE_ROTATION : STAGE_ROTATION + 9] = pose_row(
            np.zeros(3), spawn.orientation
        )[POSE_ROTATION : POSE_ROTATION + 9]
        values[STAGE_TRANSLATION : STAGE_TRANSLATION + 3] = spawn.position
        values[STAGE_DRAG] = spawn.drag
        values[STAGE_MASS] = 0.0 if spawn.mass is None else spawn.mass
        positions = np.zeros((max(t.particles, 1), 3))
        positions[:n] = rest
        colors = np.zeros(max(t.particles, 1), dtype=np.int32)
        colors[:n] = derivation["colors"]
        dtype = self.dtype
        s.counts[0:STAGE_FIELDS] = counts
        s.reals[0:STAGE_REALS] = values.astype(dtype)
        s.positions[0 : positions.shape[0]] = positions.astype(dtype)
        s.colors[0 : colors.shape[0]] = colors
        s.holds[0 : holds_row.shape[0]] = holds_row
        s.corners[0 : corners.shape[0]] = corners
        s.hinge_faces[0 : hinge_faces.shape[0]] = hinge_faces
        s.surface[0 : surface_rows.shape[0]] = surface_rows
        s.offsets[0 : len(ROW_KINDS)] = offsets
        s.entries[0 : entries.shape[0]] = entries
        s.face_table[0 : face_table.shape[0]] = face_table
        s.thirds[0 : thirds.shape[0]] = thirds
        s.neighbor_offsets[0 : neighbor_offsets.shape[0]] = neighbor_offsets
        s.neighbors[0 : neighbors.shape[0]] = neighbors
        s.nodes[0 : nodes.shape[0]] = nodes
        s.soft[0 : soft_rows.shape[0]] = soft_rows
        s.stiffness[0 : stiffness.shape[0]] = stiffness.astype(dtype)

    def spawn_arguments(self) -> tuple:
        """The spawn's arguments, in `SpawnDeformable.forward`'s order."""
        return (
            self._staging,
            self._masses,
            self.state,
            self.model,
            self.carriers,
            self.elements,
            self.adjacency,
            self.colors,
            self.colliders,
            self.surface,
            self.attachments,
            self.particle_colors,
            self.color_counts,
            self.heights,
            self.height_counts,
        )

    def clear_arguments(self) -> tuple:
        """The clear's arguments, in `ClearDeformable.forward`'s order."""
        return (
            self._clear,
            self.state,
            self.model,
            self.carriers,
            self.elements,
            self.adjacency,
            self.colors,
            self.surface,
            self.attachments,
            self.particle_colors,
            self.color_counts,
            self.heights,
            self.height_counts,
        )

    def despawn(self, handle: DeformableBlock) -> None:
        """Takes the deformable of `handle` out of its world; its rows go back to the world's free lists."""
        state = self._worlds[handle.world]
        index = handle.block - handle.world * self.tier.blocks
        if state.blocks[index] is not handle:
            raise ValueError("the deformable is not spawned")
        ranges = np.zeros(CLEAR_FIELDS, dtype=np.int32)
        r = handle.rows
        ranges[CLEAR_PARTICLES : CLEAR_PARTICLES + 2] = r["particles"]
        ranges[CLEAR_ROWS : CLEAR_ROWS + 2] = r["rows"]
        ranges[CLEAR_FACES] = self.tier.first_row + r["faces"][0]
        ranges[CLEAR_FACES + 1] = r["faces"][1]
        ranges[CLEAR_EDGES] = (
            self.tier.first_row
            + self.tier.worlds * self.tier.faces
            + r["edges"][0]
        )
        ranges[CLEAR_EDGES + 1] = r["edges"][1]
        ranges[CLEAR_NODES : CLEAR_NODES + 2] = r["nodes"]
        ranges[CLEAR_ATTACHMENTS : CLEAR_ATTACHMENTS + 2] = r["attachments"]
        self._clear_rows(ranges)
        for name, cap in POOLS:
            first, count = r[name]
            state.ranges[name].give(
                first - handle.world * self._capacity(cap), count
            )
        state.blocks[index] = None
        slots = self.tier.colliders.colliders
        if slots:
            first = handle.world * slots
            kept = self.ignores.to_numpy()[first : first + slots] & ~(
                1 << index
            )
            self.ignores[first : first + slots] = kept.astype(np.int32)

    def release(self, handle: DeformableBlock) -> None:
        """Lets go of the deformable's soft attachments; their rows stay its own until it despawns."""
        if (
            self._worlds[handle.world].blocks[
                handle.block - handle.world * self.tier.blocks
            ]
            is not handle
        ):
            raise ValueError("the deformable is not spawned")
        ranges = np.zeros(CLEAR_FIELDS, dtype=np.int32)
        ranges[CLEAR_ATTACHMENTS : CLEAR_ATTACHMENTS + 2] = handle.rows[
            "attachments"
        ]
        self._clear_rows(ranges)

    def _clear_rows(self, ranges: np.ndarray) -> None:
        self._clear[0:CLEAR_FIELDS] = ranges
        self.clear_module(*self.clear_arguments())

    # ---- stepping ----------------------------------------------------------------------------------------------

    def write_settings(self, h: float) -> None:
        self.settings[0:PARTICLE_SETTINGS] = self.options.settings_row(
            h
        ).astype(self.dtype)
        self.h = h

    def substep_arguments(self) -> tuple:
        """The substep's arguments, in `VbdSubstep.forward`'s order."""
        return (
            self.state,
            self.model,
            self.carriers,
            self.elements,
            self.adjacency,
            self.colors,
            self.colliders,
            self.ignores,
            self.surface,
            self.contacts,
            self.world_rows,
            self.settings,
            self.attachments,
            self.delivery_partials,
            self.delivery,
            self.impulses,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.body,
            self.system_solve,
        )

    def reactions_arguments(self) -> tuple:
        """The step's start's arguments, in `ClearReactions.forward`'s order."""
        return (self.reactions, self.bodies, self.system_solve)

    def open_arguments(self) -> tuple:
        """A coupling interval's opening's arguments, in `deformable_coupling.OpenColliders.forward`'s order."""
        return (
            self.state,
            self.model,
            self.rigid,
            self.library,
            self.coupling,
            self.colliders,
            self.world_rows,
            self.ignores,
            self.settings,
            self.body_offsets,
            self.body_members,
        )

    def surfaces_arguments(self) -> tuple:
        """The surfaces' opening's arguments, in `deformable_coupling.OpenSurfaces.forward`'s order."""
        return (
            self.state,
            self.model,
            self.world_rows,
            self.settings,
            self.coupling,
            FaceCorners(vertices=self.elements.vertices),
            SurfaceTrees(
                links=self.surface.links,
                refit=self.surface.refit,
                levels=self.surface.levels,
            ),
            self.opening,
        )

    def close_arguments(self) -> tuple:
        """A coupling interval's closing's arguments, in `deformable_coupling.CloseColliders.forward`'s order."""
        return (
            self.rigid,
            self.coupling,
            self.colliders,
            self.trees,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.system_solve,
            self.owners,
        )

    def respond_arguments(self) -> tuple:
        """The response's arguments, in `deformable_coupling.RespondColliders.forward`'s order."""
        return (
            self.state,
            self.model,
            self.rigid,
            self.coupling,
            self.colliders,
            self.trees,
            self.body_offsets,
            self.body_members,
            self.bodies,
            SystemTaken(
                taken=self.system_solve.taken, moved=self.system_solve.moved
            ),
            SystemTrees(tree=self.owners.tree),
        )

    def open_surfaces(self, dt: float) -> None:
        """Records where the surfaces stand and where gravity carries them over the next `step(dt)`, for a continuum
        that meets them over it before the step, and clears the pushes it writes
        (`deformable_coupling.OpenSurfaces`)."""
        h = dt / self.options.substeps
        if h != self.h:
            self.write_settings(h)
        self.coupling.settings[CPL_ELAPSED : CPL_ELAPSED + 1] = np.array(
            [dt], dtype=self.dtype
        )
        self.surfaces_module(*self.surfaces_arguments())
        self._surfaces_open = True

    def step(self, dt: float) -> None:
        """One step of `options.substeps` substeps of every world."""
        h = dt / self.options.substeps
        if h != self.h:
            self.write_settings(h)
        # The pushes the last continuum step wrote hold for its step alone; the surfaces' opening clears them.
        if self._pushes and not self._surfaces_open:
            self.open_surfaces(dt)
            self._surfaces_open = False
        self._pushes = self._surfaces_open
        self._surfaces_open = False
        if self.substep_module.reacting:
            self.reactions_module(*self.reactions_arguments())
        arguments = self.substep_arguments()
        for _ in range(self.options.substeps):
            self.substep_module(*arguments)

    # ---- one substep in parts, for tests and diagnostics --------------------------------------------------------

    def predict(self, h: float) -> None:
        if h != self.h:
            self.write_settings(h)
        t = self.tier
        n = t.all_particles
        predict_particles(
            self.state,
            self.model,
            self.world_rows,
            self.settings,
            np.uint32(n),
            np.uint32(t.particles),
            grid=_groups(n, PARTICLE_LANES),
            specializations={REAL: self.real},
        )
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
        if self.tier.slots:
            span_colliders(
                self.colliders,
                self.settings,
                np.uint32(self.tier.slots),
                grid=_groups(self.tier.slots, 64),
                specializations={REAL: self.real},
            )
        self.detection_module(
            self.state,
            self.model,
            self.elements,
            self.adjacency,
            self.colliders,
            self.ignores,
            self.surface,
            self.contacts,
            self.world_rows,
            self.settings,
            self.attachments,
        )

    def sweep(self) -> None:
        self.sweep_module(
            self.state,
            self.model,
            self.carriers,
            self.elements,
            self.adjacency,
            self.contacts,
            self.colors,
            self.colliders,
            self.settings,
            self.body_offsets,
            self.body_members,
            self.body,
            self.system_solve,
        )

    def integrate(self) -> None:
        n = self.tier.all_particles
        integrate_particles(
            self.state,
            self.model,
            self.settings,
            np.uint32(n),
            grid=_groups(n, PARTICLE_LANES),
            specializations={REAL: self.real},
        )

    # ---- readbacks ---------------------------------------------------------------------------------------------

    def positions(self, handle: DeformableBlock) -> np.ndarray:
        return self.state.x.to_numpy()[handle.particles].astype(np.float64)

    def set_positions(self, handle: DeformableBlock, value) -> None:
        p = handle.particles
        self.state.x[p.start : p.stop] = np.asarray(
            value, dtype=self.dtype
        ).reshape(-1, 3)

    def velocities(self, handle: DeformableBlock) -> np.ndarray:
        return self.state.v.to_numpy()[handle.particles].astype(np.float64)

    def set_velocities(self, handle: DeformableBlock, value) -> None:
        p = handle.particles
        self.state.v[p.start : p.stop] = np.ascontiguousarray(
            np.broadcast_to(
                np.asarray(value, dtype=self.dtype), (p.stop - p.start, 3)
            )
        )

    def inverse_masses(self, handle: DeformableBlock) -> np.ndarray:
        return self.model.inverse_mass.to_numpy()[handle.particles].astype(
            np.float64
        )

    def pinned(self, handle: DeformableBlock) -> np.ndarray:
        return self.model.pinned.to_numpy()[handle.particles].astype(np.int64)

    def records(self, handle: DeformableBlock, kind: str) -> np.ndarray:
        first, count = handle.kinds[kind]
        return self.elements.records.to_numpy()[first : first + count].astype(
            np.float64
        )

    def corners(self, handle: DeformableBlock, kind: str) -> np.ndarray:
        """The deformable's elements of `kind` over its own particles."""
        first, count = handle.kinds[kind]
        width = {SPRINGS: 2, TRIANGLES: 3, HINGES: 4, TETS: 4, RODS: 3}[kind]
        rows = self.elements.vertices.to_numpy()[first : first + count, :width]
        return rows.astype(np.int64) - handle.rows["particles"][0]

    def _pool_positions(
        self, handle: DeformableBlock, x
    ) -> vd.storage.TensorStorage:
        if x is None:
            return self.state.x
        everything = self.state.x.to_numpy().astype(np.float64)
        everything[handle.particles] = np.asarray(x, dtype=np.float64).reshape(
            -1, 3
        )
        return vd.storage.from_numpy(everything.astype(self.dtype))

    def element_terms(
        self, handle: DeformableBlock, kind: str, x=None
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Per element of `kind` of the deformable, its energy and each corner's gradient and PSD block at `x` (its
        positions, default the current ones), from the solve's own functions."""
        first, count = handle.kinds[kind]
        corners = {SPRINGS: 2, TRIANGLES: 3, HINGES: 4, TETS: 4, RODS: 3}[kind]
        rows = max(count, 1)
        energies = vd.storage.zeros(dtype=self.real, shape=(rows,))
        gradients = vd.storage.zeros(dtype=self.real, shape=(rows, corners, 3))
        blocks = vd.storage.zeros(dtype=self.real, shape=(rows, corners, 3, 3))
        if count:
            ENERGY_KERNELS[kind](
                self._pool_positions(handle, x),
                self.elements,
                energies,
                gradients,
                blocks,
                np.uint32(first),
                np.uint32(count),
                grid=_groups(count, VBD_LANES),
                specializations={REAL: self.real},
            )
        return (
            energies.to_numpy()[:count].astype(np.float64),
            gradients.to_numpy()[:count].astype(np.float64),
            blocks.to_numpy()[:count].astype(np.float64),
        )

    def contact_rows(self, handle: DeformableBlock) -> np.ndarray:
        """The deformable's contact rows: its particles', then its surface faces', then its surface edges'."""
        t = self.tier
        particles = np.arange(*_span(handle.rows["particles"]))
        faces = t.all_particles + np.arange(*_span(handle.rows["faces"]))
        edges = (
            t.all_particles
            + t.worlds * t.faces
            + np.arange(*_span(handle.rows["edges"]))
        )
        return np.concatenate([particles, faces, edges])

    def contact_list(
        self, handle: DeformableBlock
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Per contact row of the deformable (`contact_rows`), its listed records, its count and its distance, a
        vertex's replaced by its displacement bound."""
        rows = self.contact_rows(handle)
        records = self.contacts.records.to_numpy().astype(np.float64)[rows]
        bounds = self.contacts.bounds.to_numpy().astype(np.float64)[rows]
        return (
            records,
            bounds[:, BOUND_CONTACTS].astype(np.int64),
            bounds[:, BOUND],
        )

    def contact_terms(
        self, handle: DeformableBlock, x=None
    ) -> tuple[np.ndarray, np.ndarray]:
        """Per contact row of the deformable, its contacts' energy at `x` (its positions, default the current
        ones), friction aside, and a vertex row's gradient by its vertex, from the solve's own functions."""
        t = self.tier
        rows = t.contact_rows
        energies = vd.storage.zeros(dtype=self.real, shape=(rows,))
        gradients = vd.storage.zeros(dtype=self.real, shape=(rows, 3))
        contact_energies(
            self._pool_positions(handle, x),
            self.elements.vertices,
            self.contacts,
            self.settings,
            energies,
            gradients,
            np.uint32(t.first_row),
            np.uint32(t.worlds * t.faces),
            np.uint32(t.worlds * t.edges),
            np.uint32(t.all_particles),
            grid=_groups(rows, 64),
            specializations={REAL: self.real},
        )
        picked = self.contact_rows(handle)
        return (
            energies.to_numpy().astype(np.float64)[picked],
            gradients.to_numpy().astype(np.float64)[picked],
        )

    def potential(self, handle: DeformableBlock, x=None) -> float:
        """The deformable's part of the substep's incremental potential at `x`: inertia about the inertial target
        of the last predict, the elements' energies and the contacts' offset energies. Friction and the damping
        weight on the elements' energies are not in it; damping's move of the inertial targets is."""
        x = (
            self.positions(handle)
            if x is None
            else np.asarray(x, dtype=np.float64)
        )
        inertial = self.state.inertial.to_numpy().astype(np.float64)[
            handle.particles
        ]
        inverse = self.inverse_masses(handle)
        free = (self.pinned(handle) == 0) & (inverse > 0.0)
        mass = np.divide(1.0, inverse, out=np.zeros(x.shape[0]), where=free)
        total = 0.5 * np.sum(mass[:, None] * (x - inertial) ** 2) / self.h**2
        for kind in SOLVE_KINDS:
            total += float(self.element_terms(handle, kind, x)[0].sum())
        energies = self.contact_terms(handle, x)[0]
        n = handle.count
        return total + float(energies[:n][free].sum() + energies[n:].sum())

    def validate(self) -> None:
        """Checks the pools against the blocks the host gave out: every held particle row belongs to one block and
        every other row is empty, each block's entries lie in its range and name its rows, and the color and height
        lists list exactly the held rows."""
        t = self.tier
        pinned = self.model.pinned.to_numpy()
        offsets = self.adjacency.offsets.to_numpy()
        entries = self.adjacency.entries.to_numpy()
        colors = self.particle_colors.to_numpy()
        held = np.zeros(t.all_particles, dtype=bool)
        for state in self._worlds:
            for handle in state.blocks:
                if handle is None:
                    continue
                p = handle.particles
                if np.any(held[p]):
                    raise AssertionError("two deformables share a particle row")
                held[p] = True
                first, count = handle.rows["entries"]
                block_offsets = offsets[p]
                if count and (
                    block_offsets[0, 0] != first
                    or block_offsets[-1, -1] != first + count
                    or np.any(np.diff(block_offsets.ravel()) < 0)
                ):
                    raise AssertionError(
                        "a deformable's entries leave its range"
                    )
                rows = entries[first : first + count, 0]
                lo, n = handle.rows["rows"]
                solve = (rows >= lo) & (rows < lo + n)
                face_lo = t.first_row + handle.rows["faces"][0]
                faces = (rows >= face_lo) & (
                    rows < face_lo + handle.rows["faces"][1]
                )
                edge_lo = (
                    t.first_row + t.worlds * t.faces + handle.rows["edges"][0]
                )
                edges = (rows >= edge_lo) & (
                    rows < edge_lo + handle.rows["edges"][1]
                )
                if not np.all(solve | faces | edges):
                    raise AssertionError(
                        "an entry names another deformable's row"
                    )
        if np.any(pinned[: t.all_particles][~held] != EMPTY) or np.any(
            pinned[: t.all_particles][held] == EMPTY
        ):
            raise AssertionError(
                "a particle row's occupancy disagrees with the blocks"
            )
        listed = self.colors.vertices.to_numpy()
        color_offsets = self.colors.offsets.to_numpy()
        live = np.flatnonzero(held)
        if not np.array_equal(
            np.sort(listed[: color_offsets[-1]]), live
        ) or np.any(colors[live] < 0):
            raise AssertionError(
                "the color lists do not list exactly the held particles"
            )
        for c in range(t.colors):
            members = listed[color_offsets[c] : color_offsets[c + 1]]
            if np.any(colors[members] != c) or np.any(np.diff(members) <= 0):
                raise AssertionError(
                    f"color {c}'s list is not its particles ascending"
                )


def _span(rows: tuple[int, int]) -> tuple[int, int]:
    return rows[0], rows[0] + rows[1]
