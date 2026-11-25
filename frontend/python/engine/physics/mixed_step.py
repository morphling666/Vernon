"""Mixed MPM's step on the device (design.md, Continuum, Mixed MPM): one implicit step per coupling interval of
granular material points against the colliders' meshes and the ground, its responding systems solved with it, as
the NumPy reference (`mixed_mpm.py`) steps them against analytic shapes.

The grid is the continuum's sparse block grid (`continuum.BuildGrid`) keyed by the cell holding each point: an
occupied block's lanes are its cells, an active block's lanes its nodes, and a cell's corners are nodes of its block
and its upper neighbors. The live cells (those holding points) are sorted by parity, the sweeps' colors. A point
within reach of a surface takes a cone per contact slot (`continuum_contact.point_slots`, the nearest triangle's
pseudonormal distance), sorted by its cell's parity, then by cell: a cone group is a parity, a run a cell's cones.

A system's unknown is its change of velocity over the step relative to its colliders' given motion, as in the
explicit continuum's contact solve (`continuum_contact.SystemSolve`): its frames' spin and push of their centers map
it to the cones' velocities, and the step hands it back as `system.taken` and the bodies' rows.

One step moves every world of a pool: world `w`'s points are its slab of `per_world` rows, its colliders its slab
of `slots`, its gravity and ground its row of `worlds` (`WORLD_*`). The grid keys carry the world
(`continuum.point_keys`), so cells, nodes and cones never mix worlds. Within a color the cells and cones are in world
order, and each world takes its own Anderson weights from sums over its own entries in their order and stops on its
own residual, so a world steps as it would alone.
"""

from __future__ import annotations

import inspect
import math
from dataclasses import dataclass
from typing import Annotated, Sequence

import numpy as np
import vernon_dsl as vd
from vernon_dsl import lib

from .continuum import (
    BLOCK_BITS,
    BLOCK_NODES,
    CONTINUUM_SETTINGS,
    GRID_LANES,
    MAT_A,
    MAT_KIND,
    NEIGHBORS,
    NODE_SHIFT,
    SAND,
    SET_GRAVITY,
    SET_MARGIN,
    SET_ORIGIN,
    SET_SPACING,
    SET_STEP,
    STAT_BLOCKS,
    STAT_CONTACTS,
    STAT_ITERATIONS,
    STAT_LOST,
    STATS,
    BuildGrid,
    ContinuumModel,
    GridBlocks,
    cell_node,
    grid_frame,
    key_block,
    lane_node,
    node_of,
)
from .continuum_contact import (
    CONTACT_SLOTS,
    EDGE_GAP,
    FAR,
    SLOT_COLLIDER,
    SLOT_DEPTH,
    SLOT_FIELDS,
    SLOT_FRICTION,
    SLOT_NORMAL,
    SLOT_TRIANGLE,
    SLOT_VELOCITY,
    SLOT_WEIGHTS,
    BodySolve,
    ColliderNormals,
    PointContacts,
    SystemSolve,
    keep_slot,
    lower_bound,
    map_frames,
    nearest_triangle,
    point_slots,
    respond_bodies,
    signed_gap,
    system_take,
    write_slot,
)
from .continuum_cook import CookedContinuum
from .deformable_contact import (
    BODY_CENTER,
    CONTACT_LANES,
    POSE_ANGULAR,
    POSE_LINEAR,
    SPAN_END,
    ColliderCapacity,
    ColliderMesh,
    ColliderRows,
    advance_colliders,
    closest_on_triangle,
    end_frame,
    span_colliders,
    to_local,
    to_world,
    triangle_weights,
)
from .deformable_coupling import (
    LAYOUT_BLOCKS,
    LAYOUT_FIELDS,
    LAYOUT_FIRST_FACE,
    LAYOUT_WORLDS,
)
from .ground import FLAT_GROUND, Plane
from .mixed_device import (
    ANDERSON_CAP,
    COLORS,
    CONE_APPROACH,
    CONE_BILATERAL,
    CONE_FIELDS,
    CONE_FRAME,
    CONE_MU,
    CONE_NORMAL_INVERSE,
    CONE_RHO,
    CONE_SURFACE,
    DOT_GROUPS,
    NODE_START,
    NORMAL_ENTRIES,
    SET_LEAST,
    SET_REGULARIZATION,
    SET_RING,
    SET_SCALE,
    SET_TOLERANCE,
    SETTINGS,
    STARTS,
    SYSTEM_DOFS,
    TINY,
    Cells,
    Cones,
    Mix,
    MixedSolveStart,
    MixedSweeps,
    Nodes,
    SurfaceVertices,
    SweepGrids,
    Systems,
    cone_frame,
)
from .mixed_mpm import ANDERSON_REGULARIZATION, CONTACT_REACH, LIGHTEST
from .mpm import _NUMPY, CoupledMaterial
from .particles import (
    PARTICLE_SETTINGS,
    WORLD_CONTACT,
    WORLD_FIELDS,
    WORLD_GRAVITY,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
)
from .particles import (
    SET_FRICTION as PARTICLE_FRICTION,
)
from .self_contact import (
    FACE_FIELDS,
    FACE_TWO_SIDED,
    TREE_END,
    TREE_FIELDS,
    TREE_ROOT,
)
from .spatial import REAL, device_real
from .template import GRAVITY

LANES = GRID_LANES
REDUCE_LEVELS = 6
assert 1 << REDUCE_LEVELS == LANES
SQRT2 = math.sqrt(2.0)
SQRT3 = math.sqrt(3.0)
SQRT6 = math.sqrt(6.0)
# The Mixed step's settings are the continuum's. Their gravity only scales the sweeps' residual; their ground is
# unused.
MIXED_SETTINGS = CONTINUUM_SETTINGS
# A world's row: the particles' (`particles.WORLD_*`: gravity, its ground plane, nonzero `WORLD_CONTACT` when it
# collides), so the coupling's selection writes its ground as it writes the deformables', then its ground's
# friction and its least node mass, a share (`mixed_mpm.LIGHTEST`) of its heaviest point's. Then its walls: nonzero
# `WORLD_WALLS` when four vertical frictionless planes bound its points to a rectangle, its axes' (cos, sin) about z,
# its center (x, y) and its half extents along its axes; a robot-local bed's (continuum_pool.py) walls stand for the
# sand beyond it.
WORLD_GROUND_FRICTION = WORLD_FIELDS
WORLD_LIGHTEST = WORLD_FIELDS + 1
WORLD_WALLS = WORLD_FIELDS + 2
WORLD_WALL_AXIS = WORLD_FIELDS + 3
WORLD_WALL_CENTER = WORLD_FIELDS + 5
WORLD_WALL_HALF = WORLD_FIELDS + 7
MIXED_WORLD_FIELDS = WORLD_FIELDS + 9
# A warm-start slot of a point: the collider its cone held (-1 the ground, `NO_CONE` none, `WALL_COLLIDER - k` wall
# `k`, `SURFACE_COLLIDER - b` the surface of deformable slot `b`) and the cone's world force over the last step.
WARM_COLLIDER = 0
WARM_FORCE = 1
WARM_FIELDS = 4
NO_CONE = -2.0
WALL_COLLIDER = -3
SURFACE_COLLIDER = WALL_COLLIDER - 4
# The step sorts the cones' surface corners by their deformables' particle rows, which must lie below `1 << bits`.
SURFACE_ROW_BITS = 24


@vd.params
class DeformableSurfaces:
    """The deformables' surfaces the points meet (architecture.md 7.4): the deformable pool's storages under their
    own names. Where the deformables' coupling interval opened (`deformable_coupling.SurfaceOpening`): `start` their
    particles' positions, `end` where gravity carries them over it, `bounds` their trees' boxes over both, and the
    pool's `layout`; their pushes (`particles.ParticleState.pushed`), which take the points' response before the
    deformables step over the interval; their inverse masses and pinned flags (`particles.ParticleModel`); the
    element rows' corners
    (`vertices`), the surface faces' among them, and the faces' rows (`faces`, `self_contact.FACE_*`); per
    deformable slot its tree (`trees`, `self_contact.TREE_*`) and the trees' `links`; and their settings
    (`particles.SET_*`), whose friction their surfaces' slots take. The deformables' interval is the points' step."""

    start: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    end: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    layout: vd.TensorView[vd.i32, (LAYOUT_FIELDS,), vd.read]
    pushed: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read]
    pinned: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    vertices: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read]
    faces: vd.TensorView[vd.i32, (vd.dyn, FACE_FIELDS), vd.read]
    trees: vd.TensorView[vd.i32, (vd.dyn, TREE_FIELDS), vd.read]
    links: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read]


@vd.params
class SurfaceContacts:
    """The fields of `DeformableSurfaces` a step's opening reads."""

    start: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    end: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    layout: vd.TensorView[vd.i32, (LAYOUT_FIELDS,), vd.read]
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read]
    pinned: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    vertices: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read]
    faces: vd.TensorView[vd.i32, (vd.dyn, FACE_FIELDS), vd.read]
    trees: vd.TensorView[vd.i32, (vd.dyn, TREE_FIELDS), vd.read]
    links: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read]


@vd.params
class SurfaceMotion:
    """The fields of `DeformableSurfaces` a step's results write."""

    pushed: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read]


@vd.params
class MixedState:
    """The points' positions, velocities, affine velocities `C` (APIC), stresses `lambda = -sigma` in
    `mixed_mpm.stress_basis` coordinates and per contact slot the last step's cone (`WARM_*`), the warm starts."""

    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    affine: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.read_write]
    stress: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    warm: vd.TensorView[
        REAL, (vd.dyn, CONTACT_SLOTS, WARM_FIELDS), vd.read_write
    ]


# ---- cells ------------------------------------------------------------------------------------------------------------


@vd.func
def lane_color(lane):
    """A block lane's parity, its cell's color: blocks start at even coordinates."""
    return (lane & 1) | (((lane >> 2) & 1) << 1) | (((lane >> 4) & 1) << 2)


@vd.func
def point_cell(x, blocks, settings, p):
    """The point `p`'s cell, `BLOCK_NODES` times its occupied block plus its lane, and its offset in that cell in
    spacings; -1 for a point without a block."""
    origin, spacing = grid_frame(settings)
    sx, sy, sz, f = cell_node(x[p], origin, spacing)
    k = blocks.point_block[p]
    cell = -1
    if k >= 0:
        cell = BLOCK_NODES * k + ((sx & 3) | ((sy & 3) << 2) | ((sz & 3) << 4))
    return cell, sx, sy, sz, f


@vd.func
def corner_weight(f, a):
    """The trilinear weight of corner `a` (bits x, y, z) of a cell at the offset `f` in it."""
    wx = vd.select((a & 1) != 0, f[0], 1.0 - f[0])
    wy = vd.select((a & 2) != 0, f[1], 1.0 - f[1])
    wz = vd.select((a & 4) != 0, f[2], 1.0 - f[2])
    return wx * wy * wz


@vd.func
def corner_gradient(f, a, spacing):
    """The gradient of corner `a`'s trilinear weight at the offset `f`."""
    gx = vd.select((a & 1) != 0, f[0], 1.0 - f[0])
    gy = vd.select((a & 2) != 0, f[1], 1.0 - f[1])
    gz = vd.select((a & 4) != 0, f[2], 1.0 - f[2])
    sx = vd.select((a & 1) != 0, 1.0, -1.0) / spacing
    sy = vd.select((a & 2) != 0, 1.0, -1.0) / spacing
    sz = vd.select((a & 4) != 0, 1.0, -1.0) / spacing
    return vd.Vector([sx * gy * gz, sy * gx * gz, sz * gx * gy])


@vd.func
def strain_rows(s):
    """A corner's columns of the strain operator in `stress_basis` coordinates from its summed `V grad w`, row r's
    three axes at `3 r`."""
    zero = s[0] * 0.0
    return vd.Vector(
        [
            s[0] / SQRT3,
            s[1] / SQRT3,
            s[2] / SQRT3,
            s[0] / SQRT2,
            -s[1] / SQRT2,
            zero,
            s[0] / SQRT6,
            s[1] / SQRT6,
            -2.0 * s[2] / SQRT6,
            s[1] / SQRT2,
            s[0] / SQRT2,
            zero,
            s[2] / SQRT2,
            zero,
            s[0] / SQRT2,
            zero,
            s[2] / SQRT2,
            s[1] / SQRT2,
        ]
    )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_flags(
    blocks: GridBlocks,
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags the cells holding points among the occupied blocks' lanes."""
    i = gid[0]
    if i < capacity:
        k = i >> 6
        lane = i & 63
        flag = vd.u32(0)
        if k < blocks.counts[0]:
            if blocks.cells[k, lane] < blocks.cells[k, lane + 1]:
                flag = vd.u32(1)
        flags[i] = flag


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_colors(
    live: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count[0]:
        colors[i] = vd.u32(lane_color(vd.i32(live[i] & 63)))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def color_starts(
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    starts: vd.TensorView[vd.i32, (COLORS + 1,), vd.write],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each color's first cell in the sorted cells, and their count last."""
    c = local[0]
    if c <= vd.u32(COLORS):
        vd.scatter(starts, c, vd.i32(lower_bound(colors, count[0], c)))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_slots(
    sorted_cells: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    cell_index: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each live cell's place among the sorted cells, by its block lane."""
    i = gid[0]
    if i < count[0]:
        vd.scatter(cell_index, sorted_cells[i], vd.i32(i))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def node_corners(
    blocks: GridBlocks,
    cell_index: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    corners: vd.TensorView[vd.i32, (8, vd.dyn), vd.write],
    cell_run: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Per node, the sorted live cell it is corner `a` of, the one at the node less `a`'s bits (-1 for none); and
    every cell's run cleared, for `cell_runs`."""
    g = gid[0]
    if g < capacity:
        a = g >> 6
        live = a < blocks.counts[1]
        bx, by, bz = key_block(blocks.active[vd.select(live, a, vd.u32(0))])
        lx, ly, lz = lane_node(vd.i32(g & 63))
        nx = 4 * bx + lx
        ny = 4 * by + ly
        nz = 4 * bz + lz
        for corner in vd.static(range(8)):
            slot = -1
            if live:
                cx = nx - (corner & 1)
                cy = ny - ((corner >> 1) & 1)
                cz = nz - (corner >> 2)
                t = (
                    (bx - (cx >> 2))
                    + 2 * (by - (cy >> 2))
                    + 4 * (bz - (cz >> 2))
                )
                k = blocks.sources[a, t]
                if k >= 0:
                    cell = (cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)
                    if blocks.cells[k, cell] < blocks.cells[k, cell + 1]:
                        slot = cell_index[BLOCK_NODES * k + cell]
            vd.scatter(corners, (corner, vd.i32(g)), slot)
        vd.scatter(cell_run, vd.i32(g), -1)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_runs(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    run_count: vd.TensorView[vd.u32, (1,), vd.read],
    cell_index: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    cell_run: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each sorted cell's run of cones: a cell's cones are one run, since the color sort is stable over the points'
    cell order."""
    r = gid[0]
    if r < run_count[0]:
        p = blocks.order[sorted_cones[runs[r]] // CONTACT_SLOTS]
        cell, _, _, _, _ = point_cell(state.x, blocks, settings, p)
        vd.scatter(cell_run, cell_index[cell], vd.i32(r))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def clear_nodes(
    mass: vd.TensorView[REAL, (vd.dyn,), vd.write],
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.write],
    free: vd.TensorView[REAL, (vd.dyn, 3), vd.write],
    u: vd.TensorView[REAL, (vd.dyn, 3), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Every node's slot cleared: the sweeps' residual and total mass run over all of them, and the active blocks
    change from step to step."""
    g = gid[0]
    if g < capacity:
        mass[g] = REAL(0.0)
        inverse_mass[g] = REAL(0.0)
        for k in vd.static(range(3)):
            free[g, k] = REAL(0.0)
            u[g, k] = REAL(0.0)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def gather_mixed(
    state: MixedState,
    model: ContinuumModel,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read],
    mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    free: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write],
    u: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's lumped mass and APIC momentum from the points of the 8 cells it is a corner of, and its free
    velocity with its world's gravity over the step. A corner of a live cell keeps at least the least mass, so a
    node only points on its cell's far faces reach stays finite and moves freely with the cell's stress; any other
    node has none. A workgroup per active block, a lane per node."""
    a = group[0]
    g = BLOCK_NODES * vd.i32(a) + vd.i32(local[0])
    if a < blocks.counts[1]:
        h = settings[SET_STEP]
        origin, spacing = grid_frame(settings)
        key = blocks.active[a]
        world = vd.i32(key >> BLOCK_BITS)
        bx, by, bz = key_block(key)
        lx, ly, lz = lane_node(vd.i32(local[0]))
        nx = 4 * bx + lx
        ny = 4 * by + ly
        nz = 4 * bz + lz
        total = h * 0.0
        momentum = vd.Vector([total, total, total])
        live = False
        for corner in vd.static(range(8)):
            cx = nx - (corner & 1)
            cy = ny - ((corner >> 1) & 1)
            cz = nz - (corner >> 2)
            t = (bx - (cx >> 2)) + 2 * (by - (cy >> 2)) + 4 * (bz - (cz >> 2))
            k = blocks.sources[a, t]
            if k >= 0:
                cell = (cx & 3) | ((cy & 3) << 2) | ((cz & 3) << 4)
                start = vd.i32(blocks.cells[k, cell])
                end = vd.i32(blocks.cells[k, cell + 1])
                if start < end:
                    live = True
                base = vd.Vector(
                    [
                        REAL(cx - NODE_SHIFT),
                        REAL(cy - NODE_SHIFT),
                        REAL(cz - NODE_SHIFT),
                    ]
                )
                for j in range(start, end):
                    p = blocks.order[j]
                    f = (state.x[p] - origin) / spacing - base
                    w = corner_weight(f, corner) * model.mass[p]
                    offset = (
                        vd.Vector(
                            [
                                REAL(corner & 1),
                                REAL((corner >> 1) & 1),
                                REAL(corner >> 2),
                            ]
                        )
                        - f
                    ) * spacing
                    total = total + w
                    momentum = momentum + w * (
                        state.v[p] + state.affine[p] @ offset
                    )
        gravity = vd.Vector(
            [
                worlds[world, WORLD_GRAVITY],
                worlds[world, WORLD_GRAVITY + 1],
                worlds[world, WORLD_GRAVITY + 2],
            ]
        )
        m = total * 0.0
        inverse = m
        velocity = momentum * 0.0
        if live:
            m = vd.max(total, worlds[world, WORLD_LIGHTEST])
            inverse = 1.0 / m
            velocity = momentum * inverse + h * gravity
        mass[g] = m
        inverse_mass[g] = inverse
        free[g] = velocity
        u[g] = velocity


@vd.kernel(workgroup_size=(LANES, 1, 1))
def solve_settings(
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    mix_settings: vd.TensorView[REAL, (SETTINGS,), vd.read_write],
    ring: vd.i32,
    regularization: REAL,
    tolerance: REAL,
    least: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The sweeps' settings: the residual's scale `|g| h` (1 without gravity), Anderson's regularization and its
    ring's slots, and the tolerance a world stops below after its `least` sweeps."""
    if local[0] == 0:
        gravity = vd.Vector(
            [
                settings[SET_GRAVITY],
                settings[SET_GRAVITY + 1],
                settings[SET_GRAVITY + 2],
            ]
        )
        scale = vd.sqrt(vd.dot(gravity, gravity)) * settings[SET_STEP]
        if scale <= 0.0:
            scale = scale * 0.0 + 1.0
        vd.scatter(mix_settings, SET_SCALE, scale)
        vd.scatter(mix_settings, SET_REGULARIZATION, regularization)
        vd.scatter(mix_settings, SET_RING, REAL(ring))
        vd.scatter(mix_settings, SET_TOLERANCE, tolerance)
        vd.scatter(mix_settings, SET_LEAST, REAL(least))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_operators(
    state: MixedState,
    model: ContinuumModel,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read],
    sorted_cells: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    b8: vd.TensorView[REAL, (18, vd.dyn), vd.read_write],
    nodes: vd.TensorView[vd.i32, (8, vd.dyn), vd.read_write],
    data: vd.TensorView[REAL, (8, vd.dyn), vd.read_write],
    impulse: vd.TensorView[REAL, (6, vd.dyn), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each live cell's strain operator `B` (`sum V grad w` of its points in the stress basis), its corners' nodes,
    its cone slope (its points' volume-weighted mean), the step of its local block `B M^-1 B^T` (`step_sizes`) and
    its warm impulse, `h` times its points' volume-weighted mean stress. No cell compresses (`packing` 0): its
    offsets are zero."""
    i = gid[0]
    if i < count[0]:
        h = settings[SET_STEP]
        origin, spacing = grid_frame(settings)
        cell = vd.i32(sorted_cells[i])
        k = cell >> 6
        lane = cell & 63
        bx, by, bz = key_block(blocks.occupied[k])
        lx, ly, lz = lane_node(lane)
        sx = 4 * bx + lx
        sy = 4 * by + ly
        sz = 4 * bz + lz
        base = vd.Vector(
            [
                REAL(sx - NODE_SHIFT),
                REAL(sy - NODE_SHIFT),
                REAL(sz - NODE_SHIFT),
            ]
        )
        summed = vd.tensor.zeros(REAL, (24,))
        filled = h * 0.0
        slope = filled
        warm = vd.Vector([filled, filled, filled, filled, filled, filled])
        for j in range(
            vd.i32(blocks.cells[k, lane]), vd.i32(blocks.cells[k, lane + 1])
        ):
            p = blocks.order[j]
            f = (state.x[p] - origin) / spacing - base
            volume = model.volume[p]
            for a in vd.static(range(8)):
                grad = volume * corner_gradient(f, a, spacing)
                for s in vd.static(range(3)):
                    summed = summed.at[3 * a + s].set(
                        summed[3 * a + s] + grad[s]
                    )
            filled = filled + volume
            slope = (
                slope
                + volume
                * (SQRT6 / 3.0)
                * model.materials[model.material[p], MAT_A]
            )
            warm = warm + volume * state.stress[p]
        rows = vd.tensor.zeros(REAL, (144,))
        masses = vd.tensor.zeros(REAL, (8,))
        # A corner past the grid's capacity (-1, its block dropped) neither moves nor strains the cell.
        for a in vd.static(range(8)):
            n = node_of(
                blocks, k, sx + (a & 1), sy + ((a >> 1) & 1), sz + (a >> 2)
            )
            held = vd.select(n >= 0, h * 0.0 + 1.0, h * 0.0)
            n = vd.max(n, 0)
            vd.scatter(nodes, (a, vd.i32(i)), n)
            masses = masses.at[a].set(held * inverse_mass[n])
            column = strain_rows(
                held
                * vd.Vector(
                    [summed[3 * a], summed[3 * a + 1], summed[3 * a + 2]]
                )
            )
            for r in vd.static(range(18)):
                rows = rows.at[18 * a + r].set(column[r])
                vd.scatter(b8, (r, 8 * vd.i32(i) + a), column[r])
        largest = h * 0.0
        for r in vd.static(range(6)):
            row = h * 0.0
            for q in vd.static(range(6)):
                entry = h * 0.0
                for a in vd.static(range(8)):
                    for s in vd.static(range(3)):
                        entry = (
                            entry
                            + rows[18 * a + 3 * r + s]
                            * rows[18 * a + 3 * q + s]
                            * masses[a]
                        )
                row = row + vd.abs(entry)
            largest = vd.max(largest, row)
        for r in vd.static(range(6)):
            vd.scatter(data, (r, vd.i32(i)), h * 0.0)
            vd.scatter(impulse, (r, vd.i32(i)), h * warm[r] / filled)
        vd.scatter(data, (6, vd.i32(i)), slope / filled)
        vd.scatter(data, (7, vd.i32(i)), 1.0 / largest)


# ---- cones ------------------------------------------------------------------------------------------------------------


@vd.func
def world_ground(worlds, w):
    """World `w`'s ground: nonzero when it collides, its normal, offset and friction."""
    normal = vd.Vector(
        [
            worlds[w, WORLD_PLANE_NORMAL],
            worlds[w, WORLD_PLANE_NORMAL + 1],
            worlds[w, WORLD_PLANE_NORMAL + 2],
        ]
    )
    return (
        worlds[w, WORLD_CONTACT],
        normal,
        worlds[w, WORLD_PLANE_OFFSET],
        worlds[w, WORLD_GROUND_FRICTION],
    )


@vd.func
def world_wall(worlds, w, k):
    """World `w`'s wall `k` (+x, -x, +y, -y of its axes) as its normal into the rectangle and its offset: a point
    `x` lies `normal . x - offset` inside it."""
    c = worlds[w, WORLD_WALL_AXIS]
    s = worlds[w, WORLD_WALL_AXIS + 1]
    zero = c * 0.0
    sign = 1.0 - 2.0 * REAL(k % 2)
    normal = vd.Vector([-sign * c, -sign * s, zero])
    half = worlds[w, WORLD_WALL_HALF]
    if k >= 2:
        normal = vd.Vector([sign * s, -sign * c, zero])
        half = worlds[w, WORLD_WALL_HALF + 1]
    center = vd.Vector(
        [worlds[w, WORLD_WALL_CENTER], worlds[w, WORLD_WALL_CENTER + 1], zero]
    )
    return normal, vd.dot(normal, center) - half


@vd.func
def wall_slots(xp, p, worlds, w, settings, contacts, found):
    """The point `xp`'s (point `p`'s) frictionless slots with world `w`'s walls within the contact margin, after
    the `found` it holds, keeping the deepest; returns how many it holds."""
    held = found
    if worlds[w, WORLD_WALLS] > 0.0:
        margin = settings[SET_MARGIN]
        zero = xp * 0.0
        for k in vd.static(range(4)):
            normal, offset = world_wall(worlds, w, k)
            d = vd.dot(normal, xp) - offset
            if d < margin:
                slot = keep_slot(contacts, p, held, d)
                if slot >= 0:
                    write_slot(
                        contacts,
                        p,
                        slot,
                        WALL_COLLIDER - k,
                        -1,
                        normal,
                        d,
                        zero,
                        zero,
                        margin * 0.0,
                    )
                held = vd.min(held + 1, CONTACT_SLOTS)
    return held


@vd.func
def face_sweep(surfaces, row):
    """How far face row `row`'s corners move over the interval at most."""
    sweep = surfaces.end[0, 0] * 0.0
    for k in vd.static(range(3)):
        i = surfaces.vertices[row, k]
        moved = surfaces.end[i] - surfaces.start[i]
        sweep = vd.max(sweep, vd.sqrt(vd.dot(moved, moved)))
    return sweep


@vd.func
def surface_slots(xp, p, w, volume, warm, settings, surfaces, contacts, found):
    """The point `xp`'s (point `p`'s, of `volume`) slots with world `w`'s deformables' surfaces where the interval
    opened, after the `found` it holds, keeping the deepest; returns how many it holds. A surface meets the point
    as a ball of half its pitch: the balls of a bed's points touch, so a sheet finer than the points lies on them
    rather than sagging between their centers. Each deformable's slot is its nearest face where the interval opened
    among those whose corners' motion over it can bring them within the contact margin of the ball, found by its
    tree's boxes over the interval's start and end; its depth is the gap where it opened, so a face that sweeps
    over the point holds it though it started past the margin. A one-sided face (a solid's) holds its outside by
    its winding. A two-sided face (a cloth's) holds the side the point's last cone with the deformable pushed it to
    (its warm force, `warm`), and a point that held none the side it lies on, so a point a step left across a
    sheet is pushed back rather than through. The surface moves with the blend of its corners' inertial motion
    over the interval, by the nearest point's barycentric weights."""
    held = found
    radius = 0.5 * vd.pow(volume, 1.0 / 3.0)
    margin = settings[SET_MARGIN] + radius
    h = settings[SET_STEP]
    blocks = surfaces.layout[LAYOUT_BLOCKS]
    face_row = surfaces.layout[LAYOUT_FIRST_FACE]
    first = w * blocks
    last = first
    if w < surfaces.layout[LAYOUT_WORLDS]:
        last = first + blocks
    for b in range(first, last):
        node = surfaces.trees[b, TREE_ROOT]
        end = surfaces.trees[b, TREE_END]
        best = margin * 0.0 + FAR
        nearest = -1
        closest = xp * 0.0
        feature = 0
        while node < end:
            low = vd.Vector(
                [
                    surfaces.bounds[node, 0],
                    surfaces.bounds[node, 1],
                    surfaces.bounds[node, 2],
                ]
            )
            high = vd.Vector(
                [
                    surfaces.bounds[node, 3],
                    surfaces.bounds[node, 4],
                    surfaces.bounds[node, 5],
                ]
            )
            # A box holds its faces where the interval opens and ends, so it holds them all along it.
            outside = vd.max(vd.max(low - xp, xp - high), xp * 0.0)
            reach = vd.min(best, margin)
            if vd.dot(outside, outside) < reach * reach:
                g = surfaces.links[node, 1]
                if g >= 0:
                    a = surfaces.start[surfaces.vertices[face_row + g, 0]]
                    e = surfaces.start[surfaces.vertices[face_row + g, 1]]
                    c = surfaces.start[surfaces.vertices[face_row + g, 2]]
                    q, kind = closest_on_triangle(xp, a, e, c)
                    gap = xp - q
                    d = vd.sqrt(vd.dot(gap, gap))
                    if d < best and d < margin + face_sweep(
                        surfaces, face_row + g
                    ):
                        best = d
                        nearest = g
                        closest = q
                        feature = kind
                node += 1
            else:
                node = surfaces.links[node, 0]
        if nearest >= 0:
            row = face_row + nearest
            ia = surfaces.vertices[row, 0]
            ib = surfaces.vertices[row, 1]
            ic = surfaces.vertices[row, 2]
            a = surfaces.start[ia]
            e = surfaces.start[ib]
            c = surfaces.start[ic]
            across = vd.cross(e - a, c - a)
            facing = across / vd.max(vd.sqrt(vd.dot(across, across)), TINY)
            gap = xp - closest
            lies = vd.dot(gap, facing) >= 0.0
            side = lies
            if surfaces.faces[nearest, FACE_TWO_SIDED] != 0:
                code = REAL(SURFACE_COLLIDER - b)
                for s in vd.static(range(CONTACT_SLOTS)):
                    source = warm[p, s, WARM_COLLIDER]
                    if source > code - 0.5 and source < code + 0.5:
                        pushed = vd.Vector(
                            [
                                warm[p, s, WARM_FORCE],
                                warm[p, s, WARM_FORCE + 1],
                                warm[p, s, WARM_FORCE + 2],
                            ]
                        )
                        along = vd.dot(pushed, facing)
                        if along != 0.0:
                            side = along > 0.0
            else:
                side = True
            normal = vd.select(side, facing, -facing)
            # As for a collider (`continuum_contact.signed_gap`), off a face the gap's direction is the normal once
            # rounding cannot turn it.
            if feature >= 1 and best > EDGE_GAP * margin:
                normal = vd.select(lies == side, gap, -gap) / best
            depth = vd.select(lies == side, best, -best) - radius
            weights = triangle_weights(closest, a, e, c)
            velocity = (
                weights[0] * (surfaces.end[ia] - a)
                + weights[1] * (surfaces.end[ib] - e)
                + weights[2] * (surfaces.end[ic] - c)
            ) / h
            slot = keep_slot(contacts, p, held, depth)
            if slot >= 0:
                write_slot(
                    contacts,
                    p,
                    slot,
                    SURFACE_COLLIDER - b,
                    nearest,
                    normal,
                    depth,
                    velocity,
                    weights,
                    surfaces.settings[PARTICLE_FRICTION],
                )
            held = vd.min(held + 1, CONTACT_SLOTS)
    return held


@vd.kernel(workgroup_size=(LANES, 1, 1))
def mixed_detect(
    state: MixedState,
    blocks: GridBlocks,
    colliders: ColliderRows,
    normals: ColliderNormals,
    friction: vd.TensorView[REAL, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read],
    contacts: PointContacts,
    surfaces: SurfaceContacts,
    volume: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    per_world: vd.u32,
    slots: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's contact slots with its world's ground, colliders, walls and deformables' surfaces where the step
    starts, within `mixed_mpm.CONTACT_REACH` spacings outside a surface or inside it; a point without a block makes
    none."""
    p = gid[0]
    if p < count:
        found = 0
        if blocks.point_block[p] >= 0:
            w = vd.i32(p // per_world)
            grip = settings[SET_STEP] * 0.0 + 1.0
            ground, normal, offset, ground_friction = world_ground(worlds, w)
            found = point_slots(
                state.x[p],
                p,
                grip,
                colliders,
                normals,
                friction,
                settings,
                contacts,
                ground,
                normal,
                offset,
                ground_friction,
                w * slots,
                (w + 1) * slots,
            )
            found = wall_slots(
                state.x[p], p, worlds, w, settings, contacts, found
            )
            found = surface_slots(
                state.x[p],
                p,
                w,
                volume[p],
                state.warm,
                settings,
                surfaces,
                contacts,
                found,
            )
        contacts.counts[p] = vd.u32(found)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_flags(
    blocks: GridBlocks,
    contacts: PointContacts,
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags slot `s` of the `j`th sorted point at `CONTACT_SLOTS j + s` when it holds a cone."""
    q = gid[0]
    if q < capacity:
        p = blocks.order[q // CONTACT_SLOTS]
        flag = vd.u32(0)
        if q % CONTACT_SLOTS < contacts.counts[p]:
            flag = vd.u32(1)
        flags[q] = flag


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_colors(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    live: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count[0]:
        p = blocks.order[live[i] // CONTACT_SLOTS]
        cell, _, _, _, _ = point_cell(state.x, blocks, settings, p)
        colors[i] = vd.u32(lane_color(cell & 63))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def run_flags(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags the first cone of each cell's run in the cones sorted by color."""
    i = gid[0]
    if i < capacity:
        flag = vd.u32(0)
        if i < count[0]:
            flag = vd.u32(1)
            if i > 0:
                cell, _, _, _, _ = point_cell(
                    state.x,
                    blocks,
                    settings,
                    blocks.order[sorted_cones[i] // CONTACT_SLOTS],
                )
                before, _, _, _, _ = point_cell(
                    state.x,
                    blocks,
                    settings,
                    blocks.order[sorted_cones[i - 1] // CONTACT_SLOTS],
                )
                if cell == before and colors[i] == colors[i - 1]:
                    flag = vd.u32(0)
        flags[i] = flag


@vd.kernel(workgroup_size=(LANES, 1, 1))
def run_table(
    run_starts: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    run_count: vd.TensorView[vd.u32, (1,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each run's first cone, and the cones' count past the last."""
    r = gid[0]
    if r < run_count[0]:
        vd.scatter(runs, r, vd.i32(run_starts[r]))
    if r == run_count[0]:
        vd.scatter(runs, r, vd.i32(count[0]))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def group_table(
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    run_starts: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    run_count: vd.TensorView[vd.u32, (1,), vd.read],
    group_runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    group_cones: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each color's first cone and first run, and the counts last."""
    g = local[0]
    if g <= vd.u32(COLORS):
        vd.scatter(group_cones, g, vd.i32(lower_bound(colors, count[0], g)))
        low = vd.u32(0)
        high = run_count[0]
        while low < high:
            middle = (low + high) // 2
            if colors[run_starts[middle]] < g:
                low = middle + 1
            else:
                high = middle
        vd.scatter(group_runs, g, vd.i32(low))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def entry_worlds(
    blocks: GridBlocks,
    sorted_cells: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    cell_count: vd.TensorView[vd.u32, (1,), vd.read],
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    cone_count: vd.TensorView[vd.u32, (1,), vd.read],
    mix: Mix,
    per_world: vd.u32,
    nodes: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each sorted cell's world, its block's, each sorted cone's, its point's, and each of the `nodes` nodes',
    its active block's (-1 past them)."""
    i = gid[0]
    if i < cell_count[0]:
        key = blocks.occupied[sorted_cells[i] >> 6]
        vd.scatter(mix.cell_world, i, vd.i32(key >> BLOCK_BITS))
    if i < cone_count[0]:
        p = blocks.order[sorted_cones[i] // CONTACT_SLOTS]
        vd.scatter(mix.cone_world, i, vd.i32(p // per_world))
    if i < nodes:
        world = vd.i32(-1)
        if i < blocks.counts[1] * BLOCK_NODES:
            world = vd.i32(blocks.active[i // BLOCK_NODES] >> BLOCK_BITS)
        vd.scatter(mix.node_world, i, world)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def world_starts(
    blocks: GridBlocks,
    cells: Cells,
    cones: Cones,
    mix: Mix,
    worlds: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A lane per world `w` (to `worlds`, which closes the last) and color: its first cell and first cone among
    the color's, which the points' world-major sort and the stable color sorts keep in world order; color 0's
    also its first node, of the active blocks in key order and so in world order."""
    t = vd.i32(gid[0])
    w = t // COLORS
    k = t % COLORS
    if w <= worlds and k == 0:
        low = vd.i32(0)
        high = vd.i32(blocks.counts[1])
        while low < high:
            middle = (low + high) // 2
            if vd.i32(blocks.active[middle] >> BLOCK_BITS) < w:
                low = middle + 1
            else:
                high = middle
        vd.scatter(mix.starts, (w, NODE_START), low * BLOCK_NODES)
    if w <= worlds:
        low = cells.starts[k]
        high = cells.starts[k + 1]
        while low < high:
            middle = (low + high) // 2
            if mix.cell_world[middle] < w:
                low = middle + 1
            else:
                high = middle
        vd.scatter(mix.starts, (w, k), low)
        low = cones.group_cones[k]
        high = cones.group_cones[k + 1]
        while low < high:
            middle = (low + high) // 2
            if mix.cone_world[middle] < w:
                low = middle + 1
            else:
                high = middle
        vd.scatter(mix.starts, (w, COLORS + k), low)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def frame_systems(
    system: SystemSolve,
    frame_system: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    rows: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Clears each frame's system, then (`count` > 0) writes each system with dofs into its frames; a frame of none
    holds to its motion."""
    y = gid[0]
    if count == 0:
        if y < rows:
            frame_system[y] = -1
    elif y < count:
        if system.dofs[y] > 0:
            for m in range(system.offsets[y], system.offsets[y + 1]):
                vd.scatter(frame_system, system.members[m], vd.i32(y))


@vd.func
def tangent_rows(n):
    """`mixed_mpm.tangent_frames`: the rows (normal, tangent, tangent) of an orthonormal frame."""
    zero = n[0] * 0.0
    helper = vd.Vector([zero, zero + 1.0, zero])
    if vd.abs(n[0]) < 0.9:
        helper = vd.Vector([zero + 1.0, zero, zero])
    first = vd.normalize(vd.cross(n, helper))
    return n, first, vd.cross(n, first)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_rows(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    contacts: PointContacts,
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, 19), vd.read],
    owner: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read],
    frame_system: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    cones: Cones,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each cone's row in sorted order: the velocity it holds, the point's trilinear interpolation of its cell's
    nodes, relative to the surface's given velocity there; its frame, approach speed `max(gap, 0) / h` and friction;
    the system responding through its collider's frame (`BodySolve.owner`, -1 none), with the Jacobian `J` of the
    point's velocity from the system's change and `A^-1 J^T` from `L^-1` (`SystemSolve`'s fields); and its warm
    impulse, the force its point's slot held at the same collider over the last step times `h`, with its world
    impulse in `delta`. It takes those fields rather than the structs: CUDA caps a kernel's parameters at 4352
    bytes."""
    i = gid[0]
    if i < count[0]:
        c = vd.i32(i)
        h = settings[SET_STEP]
        q = sorted_cones[i]
        slot = vd.i32(q % CONTACT_SLOTS)
        p = blocks.order[q // CONTACT_SLOTS]
        record = contacts.records[p, slot]
        k = blocks.point_block[p]
        _, sx, sy, sz, f = point_cell(state.x, blocks, settings, p)
        for a in vd.static(range(8)):
            n = node_of(
                blocks, k, sx + (a & 1), sy + ((a >> 1) & 1), sz + (a >> 2)
            )
            vd.scatter(cones.nodes, (a, c), vd.max(n, 0))
            vd.scatter(
                cones.pair,
                (a, c),
                vd.select(n >= 0, corner_weight(f, a), h * 0.0),
            )
        normal, first, second = tangent_rows(
            vd.Vector(
                [
                    record[SLOT_NORMAL],
                    record[SLOT_NORMAL + 1],
                    record[SLOT_NORMAL + 2],
                ]
            )
        )
        for e in vd.static(range(3)):
            vd.scatter(cones.data, (CONE_FRAME + e, c), normal[e])
            vd.scatter(cones.data, (CONE_FRAME + 3 + e, c), first[e])
            vd.scatter(cones.data, (CONE_FRAME + 6 + e, c), second[e])
            vd.scatter(
                cones.data, (CONE_SURFACE + e, c), record[SLOT_VELOCITY + e]
            )
        collider = vd.i32(vd.floor(record[SLOT_COLLIDER] + 0.5))
        approach = vd.max(record[SLOT_DEPTH], h * 0.0)
        if collider <= SURFACE_COLLIDER:
            approach = record[SLOT_DEPTH]
        vd.scatter(cones.data, (CONE_APPROACH, c), approach / h)
        vd.scatter(cones.data, (CONE_MU, c), record[SLOT_FRICTION])
        vd.scatter(cones.data, (CONE_BILATERAL, c), h * 0.0)
        frame = -1
        if collider >= 0:
            frame = owner[collider]
        y = -1
        if frame >= 0:
            y = frame_system[frame]
        vd.scatter(cones.system, c, y)
        n = 0
        if y >= 0:
            n = dofs[y]
        arm = state.x[p] * 0.0
        if y >= 0:
            arm = state.x[p] - vd.Vector(
                [
                    bodies[frame, BODY_CENTER],
                    bodies[frame, BODY_CENTER + 1],
                    bodies[frame, BODY_CENTER + 2],
                ]
            )
        for e in vd.static(range(SYSTEM_DOFS)):
            column = arm * 0.0
            if e < n:
                spin = vd.Vector(
                    [
                        jacobian[frame, 0, e],
                        jacobian[frame, 1, e],
                        jacobian[frame, 2, e],
                    ]
                )
                push = vd.Vector(
                    [
                        jacobian[frame, 3, e],
                        jacobian[frame, 4, e],
                        jacobian[frame, 5, e],
                    ]
                )
                column = push + vd.cross(spin, arm)
            for s in vd.static(range(3)):
                vd.scatter(cones.jacobian, (3 * e + s, c), column[s])
        # `A^-1 J^T = L^-T (L^-1 J^T)`, the forward product into `gain`, then the backward one in place: entry e
        # takes rows r >= e, so ascending e reads only rows not yet overwritten.
        for r in range(n):
            for s in vd.static(range(3)):
                total = h * 0.0
                for e in range(r + 1):
                    total = (
                        total
                        + inverse[y, r * (r + 1) // 2 + e]
                        * cones.jacobian[3 * e + s, c]
                    )
                vd.scatter(cones.gain, (3 * r + s, c), total)
        for e in range(n):
            for s in vd.static(range(3)):
                total = h * 0.0
                for r in range(e, n):
                    total = (
                        total
                        + inverse[y, r * (r + 1) // 2 + e]
                        * cones.gain[3 * r + s, c]
                    )
                vd.scatter(cones.gain, (3 * e + s, c), total)
        for e in vd.static(range(SYSTEM_DOFS)):
            if e >= n:
                for s in vd.static(range(3)):
                    vd.scatter(cones.gain, (3 * e + s, c), h * 0.0)
        world = arm * 0.0
        for held in vd.static(range(CONTACT_SLOTS)):
            source = state.warm[p, held, WARM_COLLIDER]
            if (
                source > record[SLOT_COLLIDER] - 0.5
                and source < record[SLOT_COLLIDER] + 0.5
            ):
                world = h * vd.Vector(
                    [
                        state.warm[p, held, WARM_FORCE],
                        state.warm[p, held, WARM_FORCE + 1],
                        state.warm[p, held, WARM_FORCE + 2],
                    ]
                )
        local = vd.Vector(
            [
                vd.max(vd.dot(normal, world), h * 0.0),
                vd.dot(first, world),
                vd.dot(second, world),
            ]
        )
        world = local[0] * normal + local[1] * first + local[2] * second
        for s in vd.static(range(3)):
            vd.scatter(cones.impulse, (s, c), local[s])
            vd.scatter(cones.delta, (s, c), world[s])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_shares(
    cones: Cones,
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    shares: vd.TensorView[REAL, (vd.dyn, COLORS), vd.read_write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per system: how many of its cones each group holds."""
    y = vd.i32(group[0])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(vd.u32, shape=(LANES, COLORS))
    for g in vd.static(range(COLORS)):
        partial[lane, g] = vd.u32(0)
    i = vd.u32(lane)
    while i < count[0]:
        if cones.system[i] == y:
            partial[lane, colors[i]] = partial[lane, colors[i]] + vd.u32(1)
        i += LANES
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = (LANES // 2) >> level
        if lane < width:
            for g in vd.static(range(COLORS)):
                partial[lane, g] = partial[lane, g] + partial[lane + width, g]
        vd.workgroup_barrier()
    if lane == 0:
        for g in vd.static(range(COLORS)):
            vd.scatter(shares, (y, g), REAL(partial[0, g]))


@vd.func
def row_times(left, m):
    """The row vector `left` times the 3x3 matrix `m` stored by rows."""
    return vd.Vector(
        [
            left[0] * m[0] + left[1] * m[3] + left[2] * m[6],
            left[0] * m[1] + left[1] * m[4] + left[2] * m[7],
            left[0] * m[2] + left[1] * m[5] + left[2] * m[8],
        ]
    )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def surface_entries(
    blocks: GridBlocks,
    contacts: PointContacts,
    surfaces: SurfaceContacts,
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    cones: Cones,
    particles: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each live cone's corner `k` at entry `3 c + k`: its weight, and for a cone on a deformable's surface the
    particle row of its face's corner, flagged; the cones' touched vertices are unset until `touched_rows`."""
    q = gid[0]
    if q < capacity:
        c = vd.i32(q // 3)
        k = vd.i32(q % 3)
        flag = vd.u32(0)
        particle = vd.u32(0)
        if vd.u32(c) < count[0]:
            s = sorted_cones[c]
            p = blocks.order[s // CONTACT_SLOTS]
            record = contacts.records[p, vd.i32(s % CONTACT_SLOTS)]
            weight = record[SLOT_DEPTH] * 0.0
            collider = vd.i32(vd.floor(record[SLOT_COLLIDER] + 0.5))
            if collider <= SURFACE_COLLIDER:
                g = vd.i32(vd.floor(record[SLOT_TRIANGLE] + 0.5))
                row = surfaces.layout[LAYOUT_FIRST_FACE] + g
                particle = vd.u32(surfaces.vertices[row, k])
                weight = record[SLOT_WEIGHTS + k]
                flag = vd.u32(1)
            vd.scatter(cones.weight, (k, c), weight)
            vd.scatter(cones.vertex, (k, c), -1)
        particles[q] = particle
        flags[q] = flag


@vd.kernel(workgroup_size=(LANES, 1, 1))
def entry_keys(
    live: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    particles: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count[0]:
        keys[i] = particles[live[i]]


@vd.kernel(workgroup_size=(LANES, 1, 1))
def vertex_heads(
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    heads: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags each sorted entry that starts a particle row's run."""
    i = gid[0]
    if i < capacity:
        head = vd.u32(0)
        if i < count[0]:
            if i == 0:
                head = vd.u32(1)
            elif keys[i] != keys[i - 1]:
                head = vd.u32(1)
        heads[i] = head


@vd.kernel(workgroup_size=(LANES, 1, 1))
def touched_rows(
    surfaces: SurfaceContacts,
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    entry_count: vd.TensorView[vd.u32, (1,), vd.read],
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    vertices: SurfaceVertices,
    cones: Cones,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each touched vertex, a run of the entries sorted by particle row: its row, its entries' range, its entries'
    weights summed per cone group, its inverse mass and its change at zero; and its index in its cones' `vertex`.
    The vertex takes an impulse `P` as a force `P / h` over the deformables' substeps of `h_s` across the step
    (`surface_take`), which moves it by `(P / m) (h + h_s) / 2`: its change `u` is that over `h`, of inverse mass
    `kappa / m` for `kappa = (h + h_s) / (2 h)`, so the gap the solve closes is the one the deformables' step
    leaves."""
    t = gid[0]
    if t < vertices.count[0]:
        first = vd.i32(starts[t])
        last = vd.i32(entry_count[0])
        if t + 1 < vertices.count[0]:
            last = vd.i32(starts[t + 1])
        row = vd.i32(keys[first])
        vd.scatter(vertices.row, vd.i32(t), row)
        vd.scatter(vertices.ranges, (vd.i32(t), 0), first)
        vd.scatter(vertices.ranges, (vd.i32(t), 1), last)
        h = settings[SET_STEP]
        m = surfaces.inverse_mass[row] * (
            0.5 * (h + surfaces.settings[SET_STEP]) / h
        )
        if surfaces.pinned[row] != 0 or m <= 0.0:
            m = m * 0.0
        vd.scatter(vertices.inverse_mass, vd.i32(t), m)
        for k in vd.static(range(3)):
            vd.scatter(vertices.u, (vd.i32(t), k), m * 0.0)
        for g in vd.static(range(COLORS)):
            vd.scatter(vertices.shares, (vd.i32(t), g), m * 0.0)
        for e in range(first, last):
            entry = vd.i32(vertices.entries[e])
            c = entry // 3
            group = vd.i32(colors[c])
            vd.scatter(
                vertices.shares,
                (vd.i32(t), group),
                vertices.shares[vd.i32(t), group] + cones.weight[entry % 3, c],
            )
            vd.scatter(cones.vertex, (entry % 3, c), vd.i32(t))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_steps(
    cones: Cones,
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read],
    colors: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    shares: vd.TensorView[REAL, (vd.dyn, COLORS), vd.read],
    vertices: SurfaceVertices,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each cone's step and normal inverse from its Delassus block `W = sum w^2 / m + share J A^-1 J^T + sum w m S`
    (the last over its touched vertices, `S` the vertex's weights summed over the group). A group's cones all see
    the systems' and vertices' velocity from before the group, so a system's or a vertex's part is bounded as if all
    its cones in the group pushed at once: by the row sums of their coupling through it, which for a vertex weigh
    each cone by its own weight, since a cone near the vertex moves one far from it more than itself."""
    i = gid[0]
    if i < count[0]:
        c = vd.i32(i)
        group = vd.i32(colors[i])
        part = inverse_mass[0] * 0.0
        for a in vd.static(range(8)):
            w = cones.pair[a, c]
            part = part + w * w * inverse_mass[cones.nodes[a, c]]
        for k in vd.static(range(3)):
            t = cones.vertex[k, c]
            if t >= 0:
                w = cones.weight[k, c]
                part = (
                    part
                    + vertices.shares[t, group] * w * vertices.inverse_mass[t]
                )
        zero = part * 0.0
        world = vd.tensor.zeros(REAL, (9,))
        for r in vd.static(range(3)):
            world = world.at[4 * r].set(part)
        y = cones.system[c]
        if y >= 0:
            share = shares[y, colors[i]]
            for r in vd.static(range(3)):
                for s in vd.static(range(3)):
                    total = zero
                    for e in vd.static(range(SYSTEM_DOFS)):
                        total = (
                            total
                            + cones.jacobian[3 * e + r, c]
                            * cones.gain[3 * e + s, c]
                        )
                    world = world.at[3 * r + s].set(
                        world[3 * r + s] + share * total
                    )
        normal, first, second = cone_frame(cones.data, c)
        along = row_times(normal, world)
        largest = (
            vd.abs(vd.dot(along, normal))
            + vd.abs(vd.dot(along, first))
            + vd.abs(vd.dot(along, second))
        )
        across = row_times(first, world)
        largest = vd.max(
            largest,
            vd.abs(vd.dot(across, normal))
            + vd.abs(vd.dot(across, first))
            + vd.abs(vd.dot(across, second)),
        )
        across = row_times(second, world)
        largest = vd.max(
            largest,
            vd.abs(vd.dot(across, normal))
            + vd.abs(vd.dot(across, first))
            + vd.abs(vd.dot(across, second)),
        )
        diagonal = vd.dot(along, normal)
        vd.scatter(cones.data, (CONE_RHO, c), 1.0 / largest)
        vd.scatter(cones.data, (CONE_NORMAL_INVERSE, c), 1.0 / diagonal)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def clear_motion(
    motion: Systems,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's change starts at zero, which is also its change without impulses."""
    y = gid[0]
    if y < count:
        for d in vd.static(range(SYSTEM_DOFS)):
            vd.scatter(motion.qd, (y, d), REAL(0.0))
            vd.scatter(motion.free, (y, d), REAL(0.0))


# ---- results ----------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def clear_warm(
    state: MixedState,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    p = gid[0]
    if p < count:
        for s in vd.static(range(CONTACT_SLOTS)):
            state.warm[p, s, WARM_COLLIDER] = REAL(NO_CONE)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def keep_warm(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    contacts: PointContacts,
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    cones: Cones,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each cone's collider and world force, its point's slot's warm start for the next step."""
    i = gid[0]
    if i < count[0]:
        c = vd.i32(i)
        q = sorted_cones[i]
        slot = vd.i32(q % CONTACT_SLOTS)
        p = blocks.order[q // CONTACT_SLOTS]
        normal, first, second = cone_frame(cones.data, c)
        world = (
            cones.impulse[0, c] * normal
            + cones.impulse[1, c] * first
            + cones.impulse[2, c] * second
        )
        vd.scatter(
            state.warm,
            (p, slot, WARM_COLLIDER),
            contacts.records[p, slot, SLOT_COLLIDER],
        )
        for s in vd.static(range(3)):
            vd.scatter(
                state.warm,
                (p, slot, WARM_FORCE + s),
                world[s] / settings[SET_STEP],
            )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def mixed_reactions(
    state: MixedState,
    blocks: GridBlocks,
    contacts: PointContacts,
    colliders: ColliderRows,
    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    cones: Cones,
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each collider's impulse from its cones, the opposite of what they gave the material, added to `reactions`:
    the torque about its origin where the step ends, then the force. A workgroup per collider; the lanes' sums over
    the cones in sorted order reduce in a fixed tree."""
    collider = group[0]
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(LANES, 6))
    source = REAL(collider)
    origin = vd.Vector(
        [
            colliders.spans[collider, SPAN_END + 9],
            colliders.spans[collider, SPAN_END + 10],
            colliders.spans[collider, SPAN_END + 11],
        ]
    )
    torque = origin * 0.0
    force = origin * 0.0
    i = vd.u32(lane)
    while i < count[0]:
        q = sorted_cones[i]
        p = blocks.order[q // CONTACT_SLOTS]
        held = contacts.records[p, vd.i32(q % CONTACT_SLOTS), SLOT_COLLIDER]
        if held > source - 0.5 and held < source + 0.5:
            c = vd.i32(i)
            normal, first, second = cone_frame(cones.data, c)
            push = -(
                cones.impulse[0, c] * normal
                + cones.impulse[1, c] * first
                + cones.impulse[2, c] * second
            )
            force = force + push
            torque = torque + vd.cross(state.x[p] - origin, push)
        i += LANES
    for k in vd.static(range(3)):
        partial[lane, k] = torque[k]
        partial[lane, 3 + k] = force[k]
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = (LANES // 2) >> level
        if lane < width:
            for k in vd.static(range(6)):
                partial[lane, k] = partial[lane, k] + partial[lane + width, k]
        vd.workgroup_barrier()
    if lane == 0:
        for k in vd.static(range(6)):
            vd.scatter(
                reactions, (collider, k), reactions[collider, k] + partial[0, k]
            )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def surface_take(
    vertices: SurfaceVertices,
    surfaces: SurfaceMotion,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each free touched vertex's change, as the push its particle holds over the deformables' step across the
    interval (`touched_rows`): the impulse `u / kappa` per unit mass over `h`, `2 u / (h + h_s)`, which the
    deformables' substeps balance against their elements' forces. A vertex's rows are distinct, so the lanes write
    apart."""
    t = gid[0]
    if t < vertices.count[0]:
        if vertices.inverse_mass[t] > 0.0:
            row = vertices.row[t]
            scale = 2.0 / (settings[SET_STEP] + surfaces.settings[SET_STEP])
            for k in vd.static(range(3)):
                vd.scatter(surfaces.pushed, (row, k), scale * vertices.u[t, k])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def system_changes(
    motion: Systems,
    body: BodySolve,
    system: SystemSolve,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's solved change, and its frames' spin and push of their centers by it."""
    y = gid[0]
    if y < count:
        n = system.dofs[y]
        for e in range(n):
            vd.scatter(system.change, (y, e), motion.qd[y, e])
        map_frames(system, y, n, system.change, body.change)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def end_centers(
    bodies: vd.TensorView[REAL, (vd.dyn, 19), vd.read_write],
    body: BodySolve,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each body's center moved by its solved push as well, to where its colliders end: the step spans them after the
    solve, where `respond_bodies` moves the center at the velocity the explicit substep spans them with."""
    g = gid[0]
    if g < count:
        h = settings[SET_STEP]
        for k in vd.static(range(3)):
            bodies[g, BODY_CENTER + k] = (
                bodies[g, BODY_CENTER + k] + h * body.change[g, 3 + k]
            )


# The fields of the step's arguments that one of its Programs reads alone, under the same leaf names. A Program
# declares no storage it does not read: the cook types a storage only by the calls that read it, and only by those
# that pass its params whole.
@vd.params
class FrameOwners:
    """`BodySolve.owner`."""

    owner: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class PointMaterials:
    """`ContinuumModel.material`."""

    material: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class CellImpulses:
    """`Cells.impulse`."""

    impulse: vd.TensorView[REAL, (6, vd.dyn), vd.read_write]


@vd.params
class NodeVelocities:
    """`Nodes.u`."""

    u: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]


@vd.kernel(workgroup_size=(LANES, 1, 1))
def mixed_points(
    state: MixedState,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    nodes: NodeVelocities,
    cells: CellImpulses,
    cell_index: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point takes its cell's nodes' velocity and velocity gradient (APIC), moves, and keeps its cell's stress
    for the next step. A point without a block keeps its state."""
    p = gid[0]
    if p < count:
        cell, sx, sy, sz, f = point_cell(state.x, blocks, settings, p)
        if cell >= 0:
            h = settings[SET_STEP]
            _, spacing = grid_frame(settings)
            k = blocks.point_block[p]
            velocity = f * 0.0
            zero = h * 0.0
            gradient = vd.Matrix(
                [[zero, zero, zero], [zero, zero, zero], [zero, zero, zero]]
            )
            for a in vd.static(range(8)):
                n = node_of(
                    blocks, k, sx + (a & 1), sy + ((a >> 1) & 1), sz + (a >> 2)
                )
                ua = nodes.u[vd.max(n, 0)] * vd.select(
                    n >= 0, h * 0.0 + 1.0, h * 0.0
                )
                velocity = velocity + corner_weight(f, a) * ua
                grad = corner_gradient(f, a, spacing)
                gradient = gradient + vd.Matrix(
                    [
                        [ua[0] * grad[0], ua[0] * grad[1], ua[0] * grad[2]],
                        [ua[1] * grad[0], ua[1] * grad[1], ua[1] * grad[2]],
                        [ua[2] * grad[0], ua[2] * grad[1], ua[2] * grad[2]],
                    ]
                )
            index = cell_index[cell]
            for r in vd.static(range(6)):
                state.stress[p, r] = cells.impulse[r, index] / h
            state.v[p] = velocity
            state.affine[p] = gradient
            state.x[p] = state.x[p] + h * velocity


@vd.kernel(workgroup_size=(LANES, 1, 1))
def project_points(
    state: MixedState,
    material: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    colliders: ColliderRows,
    normals: ColliderNormals,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read],
    count: vd.u32,
    per_world: vd.u32,
    slots: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Moves each point that ends inside its world's ground, past one of its walls or inside one of its colliders,
    where it is at the step's end, to its surface, and removes its velocity into it relative to the surface's. An
    empty row stays."""
    p = gid[0]
    if p < count and material[p] >= 0:
        w = vd.i32(p // per_world)
        xp = state.x[p]
        vp = state.v[p]
        _, spacing = grid_frame(settings)
        ground, n, offset, _ = world_ground(worlds, w)
        if ground > 0.0:
            d = vd.dot(n, xp) - offset
            if d < 0.0:
                xp = xp - d * n
                vp = vp - vd.min(vd.dot(vp, n), d * 0.0) * n
        if worlds[w, WORLD_WALLS] > 0.0:
            for k in vd.static(range(4)):
                n, offset = world_wall(worlds, w, k)
                d = vd.dot(n, xp) - offset
                if d < 0.0:
                    xp = xp - d * n
                    vp = vp - vd.min(vd.dot(vp, n), d * 0.0) * n
        for c in range(w * slots, (w + 1) * slots):
            span = colliders.spans[c]
            r0, r1, r2, origin = end_frame(span)
            local = to_local(r0, r1, r2, origin, xp)
            t, closest, feature, best = nearest_triangle(
                colliders, c, local, spacing
            )
            if t >= 0:
                depth, outward = signed_gap(
                    colliders,
                    normals,
                    t,
                    local,
                    closest,
                    feature,
                    best,
                    spacing,
                )
                if depth < 0.0:
                    n = to_world(r0, r1, r2, outward)
                    xp = xp - depth * n
                    linear = vd.Vector(
                        [
                            colliders.motion[c, POSE_LINEAR],
                            colliders.motion[c, POSE_LINEAR + 1],
                            colliders.motion[c, POSE_LINEAR + 2],
                        ]
                    )
                    angular = vd.Vector(
                        [
                            colliders.motion[c, POSE_ANGULAR],
                            colliders.motion[c, POSE_ANGULAR + 1],
                            colliders.motion[c, POSE_ANGULAR + 2],
                        ]
                    )
                    surface = linear + vd.cross(angular, xp - origin)
                    vp = vp - vd.min(vd.dot(vp - surface, n), depth * 0.0) * n
        state.x[p] = xp
        state.v[p] = vp


@vd.params
class SolveRows:
    """What the step's assembly hands its results past the sweeps: the live cones' slots sorted by group, then cell
    (`CONTACT_SLOTS p + s` of the sorted point `p`), their count, and by its block lane each live cell's place
    among the sorted cells (`cell_slots`; the other lanes' are stale)."""

    sorted_cones: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    cone_count: vd.TensorView[vd.u32, (1,), vd.read_write]
    cell_index: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.kernel(workgroup_size=(LANES, 1, 1))
def keep_count(
    count: vd.TensorView[vd.u32, (1,), vd.read],
    kept: vd.TensorView[vd.u32, (1,), vd.read_write],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    if local[0] == 0:
        vd.scatter(kept, 0, count[0])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def mixed_stats(
    stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    mix: Mix,
    worlds: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The most cones and the most sweeps any world's step took."""
    if local[0] == 0:
        vd.scatter(stats, STAT_CONTACTS, vd.max(stats[STAT_CONTACTS], count[0]))
        most = stats[STAT_ITERATIONS]
        for w in range(worlds):
            most = vd.max(most, vd.u32(mix.sweeps[w]))
        vd.scatter(stats, STAT_ITERATIONS, most)


# ---- the step ---------------------------------------------------------------------------------------------------------


@dataclass(frozen=True)
class MixedContinuumOptions:
    """The ground is a plane (None for none) of friction `ground_friction`; a collider's friction is given with it.
    Each step takes at most `iterations` Gauss-Seidel sweeps, each mixed with the `anderson` sweeps before it (0 for
    plain sweeps); a world stops once its residual is below `tolerance` after at least `least_iterations`. The
    sweeps are cooked in chunks of `chunk`, whole rings of `anderson + 1`, which the step runs to the cap. No cell
    compresses (`mixed_mpm.MixedOptions.packing` 0)."""

    gravity: tuple[float, float, float] = (0.0, 0.0, -GRAVITY)
    ground: Plane | None = FLAT_GROUND
    ground_friction: float = 0.5
    iterations: int = 100
    anderson: int = 5
    tolerance: float = 0.0
    least_iterations: int = 1
    chunk: int = 12


def mixed_settings(spacing: float, origin, gravity, h: float) -> np.ndarray:
    """The settings of a step of `h` on a grid of `spacing` from `origin`, its residual scaled by `gravity`."""
    settings = np.zeros(MIXED_SETTINGS)
    settings[SET_STEP] = h
    settings[SET_GRAVITY : SET_GRAVITY + 3] = gravity
    settings[SET_SPACING] = spacing
    settings[SET_ORIGIN : SET_ORIGIN + 3] = origin
    settings[SET_MARGIN] = CONTACT_REACH * spacing
    return settings


def world_row(
    gravity, ground: Plane | None, ground_friction: float, heaviest: float
) -> np.ndarray:
    """A world's row (`WORLD_*`), its heaviest point of mass `heaviest`."""
    row = np.zeros(MIXED_WORLD_FIELDS)
    row[WORLD_GRAVITY : WORLD_GRAVITY + 3] = gravity
    if ground is not None:
        row[WORLD_CONTACT] = 1.0
        row[WORLD_PLANE_NORMAL : WORLD_PLANE_NORMAL + 3] = ground.normal
        row[WORLD_PLANE_OFFSET] = ground.offset
    row[WORLD_GROUND_FRICTION] = ground_friction
    row[WORLD_LIGHTEST] = LIGHTEST * heaviest
    return row


class MixedSubstep(vd.Module):
    """The opening of a Mixed MPM step (`MixedStep`) of `worlds` worlds of `points` points each on at most
    `capacity` blocks in all against `colliders` colliders each, moving with `frames` frames of `systems` responding
    systems of at most `dofs` dofs in all: the grid, the cells and cones, their rows, and the solve's start
    (`MixedSolveStart`); `serial` sorts for the CPU."""

    def __init__(
        self,
        real,
        points: int,
        capacity: int,
        colliders: int,
        frames: int,
        systems: int,
        dofs: int,
        options: MixedContinuumOptions,
        serial: bool,
        worlds: int = 1,
    ) -> None:
        super().__init__()
        if options.anderson >= ANDERSON_CAP:
            raise ValueError(
                f"Anderson depth {options.anderson} exceeds the device's {ANDERSON_CAP - 1}"
            )
        self.real = real
        self.specializations = {REAL: real, SYSTEM_DOFS: dofs}
        self.real_specializations = {REAL: real}
        self.per_world = np.uint32(points)
        self.slots = np.int32(colliders)
        points = worlds * points
        colliders = worlds * colliders
        self.points = np.uint32(points)
        self.colliders = colliders
        self.collider_count = np.uint32(colliders)
        self.frames = np.uint32(max(frames, 1))
        self.systems = np.uint32(systems)
        self.no_systems = np.uint32(0)
        self.ring = np.int32(options.anderson + 1)
        self.regularization = _NUMPY[real](ANDERSON_REGULARIZATION)
        cells = BLOCK_NODES * capacity
        cones = CONTACT_SLOTS * points
        self.cells = np.uint32(cells)
        self.cones = np.uint32(cones)
        self.corners = np.uint32(3 * cones)
        self.cell_size = cells
        self.cone_size = cones
        self.frame_size = max(frames, 1)
        self.system_size = max(systems, 1)
        self.point_grid = (-(-points // LANES), 1, 1)
        self.cell_grid = (-(-cells // LANES), 1, 1)
        self.cone_grid = (-(-cones // LANES), 1, 1)
        self.corner_grid = (-(-3 * cones // LANES), 1, 1)
        self.run_grid = (-(-(cones + 1) // LANES), 1, 1)
        self.collider_grid = (max(-(-colliders // CONTACT_LANES), 1), 1, 1)
        self.frame_grid = (-(-max(frames, systems, 1) // LANES), 1, 1)
        self.system_grid = (max(systems, 1), 1, 1)
        self.world_count = np.int32(worlds)
        self.entry_grid = (-(-max(cells, cones) // LANES), 1, 1)
        self.starts_grid = (-(-((worlds + 1) * COLORS) // LANES), 1, 1)
        self.grid = BuildGrid(
            real,
            points,
            capacity,
            serial,
            trilinear=True,
            per_world=int(self.per_world),
        )
        self.live_cells = lib.Compact(cells)
        self.by_color = lib.CountedRadixSort(cells, 3, serial=serial)
        self.live_cones = lib.Compact(cones)
        self.cones_by_color = lib.CountedRadixSort(cones, 3, serial=serial)
        self.run_heads = lib.Compact(cones)
        self.live_entries = lib.Compact(3 * cones)
        self.entries_by_row = lib.CountedRadixSort(
            3 * cones, SURFACE_ROW_BITS, serial=serial
        )
        self.vertex_runs = lib.Compact(3 * cones)
        self.start = MixedSolveStart(real, dofs, cells, COLORS, systems, worlds)
        self.tolerance = _NUMPY[real](options.tolerance)
        self.least = np.int32(options.least_iterations)

    def forward(
        self,
        state: MixedState,
        model: ContinuumModel,
        blocks: GridBlocks,
        nodes: Nodes,
        cells: Cells,
        cones: Cones,
        motion: Systems,
        mix: Mix,
        colliders: ColliderRows,
        normals: ColliderNormals,
        friction: vd.TensorView[REAL, (vd.dyn,), vd.read],
        contacts: PointContacts,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read],
        stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
        bodies: vd.TensorView[REAL, (vd.dyn, 19), vd.read_write],
        body: FrameOwners,
        system: SystemSolve,
        rows: SolveRows,
        grids: SweepGrids,
        vertices: SurfaceVertices,
        surfaces: SurfaceContacts,
    ) -> None:
        if self.colliders:
            span_colliders(
                colliders,
                settings,
                self.collider_count,
                grid=self.collider_grid,
                specializations=self.real_specializations,
            )
        node_groups, _ = self.grid(
            state.x, model.material, settings, blocks, stats
        )

        # Cells: the live ones sorted by color, the nodes' free velocities, the cells' operators and warm impulses.
        # The working storages start empty: each launch writes what the next reads, the flags over the capacity and
        # the rest over the live count.
        flags = vd.storage.empty(dtype=vd.u32, shape=(int(self.cells),))
        live = vd.storage.empty(dtype=vd.u32, shape=(int(self.cells),))
        colors = vd.storage.empty(dtype=vd.u32, shape=(int(self.cells),))
        sorted_colors = vd.storage.empty(dtype=vd.u32, shape=(int(self.cells),))
        sorted_cells = vd.storage.empty(dtype=vd.u32, shape=(int(self.cells),))
        cell_index = rows.cell_index
        cell_flags(blocks, flags, self.cells, grid=self.cell_grid)
        cell_count = self.live_cells(flags, live)
        cell_colors(live, cell_count, colors, grid=self.cell_grid)
        self.by_color(colors, live, sorted_colors, sorted_cells, cell_count)
        color_starts(sorted_colors, cell_count, cells.starts, grid=(1, 1, 1))
        cell_slots(sorted_cells, cell_count, cell_index, grid=self.cell_grid)
        clear_nodes(
            nodes.mass,
            nodes.inverse_mass,
            nodes.free,
            nodes.u,
            self.cells,
            grid=self.cell_grid,
            specializations=self.real_specializations,
        )
        gather_mixed(
            state,
            model,
            blocks,
            settings,
            worlds,
            nodes.mass,
            nodes.inverse_mass,
            nodes.free,
            nodes.u,
            grid=node_groups,
            specializations=self.real_specializations,
        )
        solve_settings(
            settings,
            mix.settings,
            self.ring,
            self.regularization,
            self.tolerance,
            self.least,
            grid=(1, 1, 1),
            specializations=self.real_specializations,
        )
        cell_operators(
            state,
            model,
            blocks,
            settings,
            nodes.inverse_mass,
            sorted_cells,
            cell_count,
            cells.b8,
            cells.nodes,
            cells.data,
            cells.impulse,
            grid=self.cell_grid,
            specializations=self.real_specializations,
        )

        # Cones: the points' slots sorted by their cells' colors, then by cell, their rows and warm impulses.
        detect = self.points
        mixed_detect(
            state,
            blocks,
            colliders,
            normals,
            friction,
            settings,
            worlds,
            contacts,
            surfaces,
            model.volume,
            detect,
            self.per_world,
            self.slots,
            grid=self.point_grid,
            specializations=self.real_specializations,
        )
        slot_flags = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        held = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        cone_keys = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        sorted_keys = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        sorted_cones = rows.sorted_cones
        heads = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        run_starts = vd.storage.empty(dtype=vd.u32, shape=(int(self.cones),))
        cone_flags(
            blocks,
            contacts,
            slot_flags,
            self.cones,
            grid=self.cone_grid,
            specializations=self.real_specializations,
        )
        cone_count = self.live_cones(slot_flags, held)
        keep_count(cone_count, rows.cone_count, grid=(1, 1, 1))
        cone_colors(
            state,
            blocks,
            settings,
            held,
            cone_count,
            cone_keys,
            grid=self.cone_grid,
            specializations=self.real_specializations,
        )
        self.cones_by_color(
            cone_keys, held, sorted_keys, sorted_cones, cone_count
        )
        run_flags(
            state,
            blocks,
            settings,
            sorted_keys,
            sorted_cones,
            cone_count,
            heads,
            self.cones,
            grid=self.cone_grid,
            specializations=self.real_specializations,
        )
        run_count = self.run_heads(heads, run_starts)
        run_table(
            run_starts, run_count, cone_count, cones.runs, grid=self.run_grid
        )
        group_table(
            sorted_keys,
            cone_count,
            run_starts,
            run_count,
            cones.group_runs,
            cones.group_cones,
            grid=(1, 1, 1),
        )
        entry_worlds(
            blocks,
            sorted_cells,
            cell_count,
            sorted_cones,
            cone_count,
            mix,
            self.per_world,
            self.cells,
            grid=self.entry_grid,
            specializations=self.real_specializations,
        )
        world_starts(
            blocks,
            cells,
            cones,
            mix,
            self.world_count,
            grid=self.starts_grid,
            specializations=self.real_specializations,
        )
        node_corners(
            blocks,
            cell_index,
            nodes.corners,
            cells.run,
            self.cells,
            grid=self.cell_grid,
        )
        cell_runs(
            state,
            blocks,
            settings,
            sorted_cones,
            cones.runs,
            run_count,
            cell_index,
            cells.run,
            grid=self.run_grid,
            specializations=self.real_specializations,
        )
        frame_system = vd.storage.zeros(dtype=vd.i32, shape=(int(self.frames),))
        frame_systems(
            system,
            frame_system,
            self.frames,
            self.no_systems,
            grid=self.frame_grid,
            specializations=self.real_specializations,
        )
        frame_systems(
            system,
            frame_system,
            self.frames,
            self.systems,
            grid=self.frame_grid,
            specializations=self.real_specializations,
        )
        clear_motion(
            motion,
            self.systems,
            grid=self.frame_grid,
            specializations=self.specializations,
        )
        cone_rows(
            state,
            blocks,
            settings,
            contacts,
            nodes.inverse_mass,
            bodies,
            body.owner,
            system.dofs,
            system.inverse,
            system.jacobian,
            frame_system,
            sorted_cones,
            cone_count,
            cones,
            grid=self.cone_grid,
            specializations=self.specializations,
        )

        # Touched vertices: the cones' surface corners sorted by particle row, a run of them per vertex.
        particles = vd.storage.empty(dtype=vd.u32, shape=(int(self.corners),))
        entry_flags = vd.storage.empty(dtype=vd.u32, shape=(int(self.corners),))
        live_entries = vd.storage.empty(
            dtype=vd.u32, shape=(int(self.corners),)
        )
        entry_rows = vd.storage.empty(dtype=vd.u32, shape=(int(self.corners),))
        sorted_rows = vd.storage.empty(dtype=vd.u32, shape=(int(self.corners),))
        vertex_flags = vd.storage.empty(
            dtype=vd.u32, shape=(int(self.corners),)
        )
        vertex_starts = vd.storage.empty(
            dtype=vd.u32, shape=(int(self.corners),)
        )
        surface_entries(
            blocks,
            contacts,
            surfaces,
            sorted_cones,
            cone_count,
            cones,
            particles,
            entry_flags,
            self.corners,
            grid=self.corner_grid,
            specializations=self.real_specializations,
        )
        entry_count = self.live_entries(entry_flags, live_entries)
        entry_keys(
            live_entries,
            entry_count,
            particles,
            entry_rows,
            grid=self.corner_grid,
        )
        self.entries_by_row(
            entry_rows, live_entries, sorted_rows, vertices.entries, entry_count
        )
        vertex_heads(
            sorted_rows,
            entry_count,
            vertex_flags,
            self.corners,
            grid=self.corner_grid,
        )
        vertex_count = self.vertex_runs(vertex_flags, vertex_starts)
        keep_count(vertex_count, vertices.count, grid=(1, 1, 1))
        touched_rows(
            surfaces,
            sorted_rows,
            vertex_starts,
            entry_count,
            sorted_keys,
            settings,
            vertices,
            cones,
            grid=self.corner_grid,
            specializations=self.real_specializations,
        )
        shares = vd.storage.zeros(
            dtype=self.real, shape=(self.system_size, COLORS)
        )
        if self.systems:
            cone_shares(
                cones,
                sorted_keys,
                cone_count,
                shares,
                grid=self.system_grid,
                specializations=self.real_specializations,
            )
        cone_steps(
            cones,
            nodes.inverse_mass,
            sorted_keys,
            cone_count,
            shares,
            vertices,
            grid=self.cone_grid,
            specializations=self.specializations,
        )

        self.start(
            cells, nodes, cones, motion, vertices, mix, grids, blocks.counts
        )


# The step's layout `MixedResults` takes from its `MixedSubstep`.
RESULT_CONSTANTS = (
    "collider_count",
    "collider_grid",
    "colliders",
    "cone_grid",
    "corners",
    "frame_grid",
    "frames",
    "per_world",
    "point_grid",
    "points",
    "real_specializations",
    "slots",
    "systems",
    "world_count",
)


class MixedResults(vd.Module):
    """What follows a Mixed MPM step's solve (`MixedSubstep`, `MixedSweeps`): the warm starts, the reactions, the
    systems' changes and the points' motion, and the stats, of the step `layout` lays out."""

    def __init__(self, layout: MixedSubstep) -> None:
        super().__init__()
        for name in RESULT_CONSTANTS:
            setattr(self, name, getattr(layout, name))
        self.touched_groups = lib.WorkgroupCounts(LANES, int(self.corners))

    def forward(
        self,
        state: MixedState,
        model: PointMaterials,
        blocks: GridBlocks,
        cells: CellImpulses,
        nodes: NodeVelocities,
        cones: Cones,
        motion: Systems,
        mix: Mix,
        colliders: ColliderRows,
        normals: ColliderNormals,
        contacts: PointContacts,
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        worlds: vd.TensorView[REAL, (vd.dyn, MIXED_WORLD_FIELDS), vd.read],
        stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
        reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        body_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        body_members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        bodies: vd.TensorView[REAL, (vd.dyn, 19), vd.read_write],
        body: BodySolve,
        system: SystemSolve,
        rows: SolveRows,
        vertices: SurfaceVertices,
        surfaces: SurfaceMotion,
    ) -> None:
        clear_warm(
            state,
            self.points,
            grid=self.point_grid,
            specializations=self.real_specializations,
        )
        keep_warm(
            state,
            blocks,
            settings,
            contacts,
            rows.sorted_cones,
            rows.cone_count,
            cones,
            grid=self.cone_grid,
            specializations=self.real_specializations,
        )
        if self.systems:
            system_changes(
                motion,
                body,
                system,
                self.systems,
                grid=self.frame_grid,
                specializations=self.real_specializations,
            )
            respond_bodies(
                colliders,
                body_offsets,
                body_members,
                bodies,
                body,
                settings,
                self.frames,
                grid=self.frame_grid,
                specializations=self.real_specializations,
            )
            end_centers(
                bodies,
                body,
                settings,
                self.frames,
                grid=self.frame_grid,
                specializations=self.real_specializations,
            )
            system_take(
                system,
                settings,
                self.systems,
                grid=self.frame_grid,
                specializations=self.real_specializations,
            )
        if self.colliders:
            # The colliders' frames where the step ends with their systems' change, which the reactions' torques and
            # the points' projection take.
            span_colliders(
                colliders,
                settings,
                self.collider_count,
                grid=self.collider_grid,
                specializations=self.real_specializations,
            )
            mixed_reactions(
                state,
                blocks,
                contacts,
                colliders,
                rows.sorted_cones,
                rows.cone_count,
                cones,
                reactions,
                grid=(self.colliders, 1, 1),
                specializations=self.real_specializations,
            )
        surface_take(
            vertices,
            surfaces,
            settings,
            grid=self.touched_groups(vertices.count),
            specializations=self.real_specializations,
        )
        mixed_points(
            state,
            blocks,
            settings,
            nodes,
            cells,
            rows.cell_index,
            self.points,
            grid=self.point_grid,
            specializations=self.real_specializations,
        )
        project_points(
            state,
            model.material,
            colliders,
            normals,
            settings,
            worlds,
            self.points,
            self.per_world,
            self.slots,
            grid=self.point_grid,
            specializations=self.real_specializations,
        )
        if self.colliders:
            advance_colliders(
                colliders,
                self.collider_count,
                grid=self.collider_grid,
                specializations=self.real_specializations,
            )
        mixed_stats(
            stats,
            rows.cone_count,
            mix,
            self.world_count,
            grid=(1, 1, 1),
            specializations=self.real_specializations,
        )


class MixedStep:
    """A Mixed MPM step's Programs (`MixedSubstep`'s arguments): `opening` assembles the solve and starts it,
    `sweeps` runs a chunk of `options.chunk` sweeps, which the step runs `chunks` times to the cap of
    `options.iterations`, and `results` moves the points and hands the systems their change."""

    def __init__(
        self,
        real,
        points: int,
        capacity: int,
        colliders: int,
        frames: int,
        systems: int,
        dofs: int,
        options: MixedContinuumOptions,
        serial: bool,
        worlds: int = 1,
    ) -> None:
        self.opening = MixedSubstep(
            real,
            points,
            capacity,
            colliders,
            frames,
            systems,
            dofs,
            options,
            serial,
            worlds,
        )
        cells = BLOCK_NODES * capacity
        self.sweeps = MixedSweeps(
            real,
            dofs,
            options.anderson,
            options.chunk,
            options.iterations,
            cells,
            CONTACT_SLOTS * worlds * points,
            cells,
            COLORS,
            systems,
            worlds,
        )
        self.results = MixedResults(self.opening)
        self.chunks = -(-options.iterations // options.chunk)

    @staticmethod
    def opening_arguments(arguments: tuple) -> tuple:
        """`MixedSubstep.forward`'s arguments of the step's `arguments`."""
        return _program_arguments(MixedSubstep, arguments)

    @staticmethod
    def sweeps_arguments(arguments: tuple) -> tuple:
        """`MixedSweeps.forward`'s arguments of the step's `arguments`."""
        return _program_arguments(MixedSweeps, arguments)

    @staticmethod
    def results_arguments(arguments: tuple) -> tuple:
        """`MixedResults.forward`'s arguments of the step's `arguments`."""
        return _program_arguments(MixedResults, arguments)

    def __call__(self, *arguments) -> None:
        """The step over its `arguments`, in `STEP_NAMES` order."""
        self.opening(*self.opening_arguments(arguments))
        sweeps = self.sweeps_arguments(arguments)
        grids = sweeps[SWEEPS_GRIDS]
        for chunk in range(self.chunks):
            self.sweeps(*sweeps)
            # A chunk after every world stopped still pays its launches; one count read back, which waits for the
            # queued work, costs less once worlds stop on their residuals.
            if (
                self.opening.tolerance > 0
                and chunk + 1 < self.chunks
                and grids.worlds.to_numpy()[0] == 0
            ):
                break
        self.results(*self.results_arguments(arguments))


# The step's arguments: every Program of `MixedStep` takes its own from them by name, a narrower params type taking
# the fields it declares.
STEP_NAMES = (
    "state",
    "model",
    "blocks",
    "nodes",
    "cells",
    "cones",
    "motion",
    "mix",
    "colliders",
    "normals",
    "friction",
    "contacts",
    "settings",
    "worlds",
    "stats",
    "reactions",
    "body_offsets",
    "body_members",
    "bodies",
    "body",
    "system",
    "rows",
    "grids",
    "vertices",
    "surfaces",
)


SWEEPS_GRIDS = (
    list(inspect.signature(MixedSweeps.forward).parameters).index("grids") - 1
)


def _program_arguments(module: type, arguments: tuple) -> tuple:
    named = dict(zip(STEP_NAMES, arguments, strict=True))
    chosen = []
    for name, parameter in list(
        inspect.signature(module.forward, eval_str=True).parameters.items()
    )[1:]:
        value = named[name]
        kind = parameter.annotation
        if (
            not isinstance(value, vd.storage.TensorStorage)
            and type(value) is not kind
        ):
            value = kind(
                **{
                    field: getattr(value, field)
                    for field in kind.__annotations__
                }
            )
        chosen.append(value)
    return tuple(chosen)


def solve_rows(cells: int, cones: int) -> SolveRows:
    """Empty solve rows of `cells` cells and `cones` cones."""
    return SolveRows(
        sorted_cones=vd.storage.zeros(dtype=vd.u32, shape=(cones,)),
        cone_count=vd.storage.zeros(dtype=vd.u32, shape=(1,)),
        cell_index=vd.storage.zeros(dtype=vd.i32, shape=(cells,)),
    )


def surface_vertices(real, cones: int) -> SurfaceVertices:
    """Empty touched vertices of a step of `cones` cones, each cone touching at most three."""
    corners = 3 * cones

    def zeros(shape, of=None) -> vd.storage.TensorStorage:
        return vd.storage.zeros(dtype=real if of is None else of, shape=shape)

    return SurfaceVertices(
        count=zeros((1,), vd.u32),
        row=zeros((corners,), vd.i32),
        ranges=zeros((corners, 2), vd.i32),
        entries=zeros((corners,), vd.u32),
        shares=zeros((corners, COLORS)),
        inverse_mass=zeros((corners,)),
        u=zeros((corners, 3)),
    )


def no_surfaces(real) -> DeformableSurfaces:
    """Deformable surfaces of no world: a step without deformables meets none."""
    dtype = _NUMPY[real]

    def reals(shape) -> vd.storage.TensorStorage:
        return vd.storage.from_numpy(np.zeros(shape, dtype))

    def ints(shape) -> vd.storage.TensorStorage:
        return vd.storage.from_numpy(np.zeros(shape, np.int32))

    return DeformableSurfaces(
        start=reals((1, 3)),
        end=reals((1, 3)),
        bounds=reals((1, 6)),
        layout=ints((LAYOUT_FIELDS,)),
        pushed=reals((1, 3)),
        inverse_mass=reals((1,)),
        pinned=ints((1,)),
        vertices=ints((1, 4)),
        faces=ints((1, FACE_FIELDS)),
        trees=ints((1, TREE_FIELDS)),
        links=ints((1, 2)),
        settings=reals((PARTICLE_SETTINGS,)),
    )


def sweep_grids_storage() -> SweepGrids:
    """Empty sweep grids (`mixed_device.sweep_grids` fills them)."""
    return SweepGrids(
        **{
            name: vd.storage.zeros(dtype=vd.u32, shape=(3,))
            for name in (
                "corners",
                "runs",
                "pushes",
                "worlds",
                "dots",
                "entries",
                "nodes",
                "blend",
            )
        }
    )


class MixedContinuumWorld(CoupledMaterial):
    """Cooked granular material on the device stepped by Mixed MPM, one implicit step per `step`, and the colliders
    it touches (`CoupledMaterial`). The grid holds at most `blocks` blocks, by default four times what the points
    need where they start."""

    def __init__(
        self,
        cooked: CookedContinuum,
        real=None,
        options: MixedContinuumOptions | None = None,
        colliders: Sequence[ColliderMesh] = (),
        friction: Sequence[float] = (),
        bodies: Sequence[Sequence[int]] = (),
        articulations: Sequence[Sequence[int]] = (),
        dofs: int = 0,
        capacity: ColliderCapacity | None = None,
        blocks: int | None = None,
        systems: int | None = None,
    ) -> None:
        from .mpm import occupied_blocks

        if not np.all(cooked.materials[:, MAT_KIND] == SAND):
            raise ValueError("Mixed MPM steps granular material only")
        real = device_real(real)
        self.cooked = cooked
        self.real = real
        self.options = MixedContinuumOptions() if options is None else options
        dtype = _NUMPY[real]
        n = cooked.points

        def reals(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=dtype)
            )

        def ints(array) -> vd.storage.TensorStorage:
            return vd.storage.from_numpy(
                np.ascontiguousarray(array, dtype=np.int32)
            )

        def zeros(shape, of=None):
            return vd.storage.zeros(
                dtype=real if of is None else of, shape=shape
            )

        warm = np.zeros((n, CONTACT_SLOTS, WARM_FIELDS))
        warm[:, :, WARM_COLLIDER] = NO_CONE
        self.state = MixedState(
            x=reals(cooked.positions),
            v=reals(cooked.velocities),
            affine=reals(np.zeros((n, 3, 3))),
            stress=reals(np.zeros((n, 6))),
            warm=reals(warm),
        )
        self.model = ContinuumModel(
            mass=reals(cooked.mass),
            volume=reals(cooked.volume),
            material=ints(cooked.material),
            materials=reals(cooked.materials),
        )
        self.capacity_blocks = (
            int(blocks) if blocks is not None else 4 * occupied_blocks(cooked)
        )
        cap = self.capacity_blocks
        cell_capacity = cap * BLOCK_NODES
        cone_capacity = CONTACT_SLOTS * n
        self.blocks = GridBlocks(
            order=zeros((n,), vd.u32),
            point_block=zeros((n,), vd.i32),
            occupied=zeros((cap,), vd.u32),
            ranges=zeros((cap, 2), vd.u32),
            cells=zeros((cap, BLOCK_NODES + 1), vd.u32),
            active=zeros((cap,), vd.u32),
            sources=zeros((cap, NEIGHBORS), vd.i32),
            targets=zeros((cap, NEIGHBORS), vd.i32),
            counts=zeros((2,), vd.u32),
        )
        self.nodes = Nodes(
            inverse_mass=zeros((cell_capacity,)),
            mass=zeros((cell_capacity,)),
            u=zeros((cell_capacity, 3)),
            free=zeros((cell_capacity, 3)),
            before=zeros((cell_capacity, 3)),
            corners=zeros((8, cell_capacity), vd.i32),
        )
        self.cells = Cells(
            b8=zeros((18, 8 * cell_capacity)),
            nodes=zeros((8, cell_capacity), vd.i32),
            data=zeros((8, cell_capacity)),
            impulse=zeros((6, cell_capacity)),
            starts=zeros((COLORS + 1,), vd.i32),
            run=zeros((cell_capacity,), vd.i32),
        )
        self.contacts = PointContacts(
            records=zeros((n, CONTACT_SLOTS, SLOT_FIELDS)),
            counts=zeros((n,), vd.u32),
            delassus=zeros((n,)),
        )
        self.stats_storage = zeros((STATS,), vd.u32)
        self.settings = zeros((MIXED_SETTINGS,))
        self.worlds = reals(
            world_row(
                self.options.gravity,
                self.options.ground,
                self.options.ground_friction,
                float(np.max(cooked.mass)),
            ).reshape(1, -1)
        )
        self._couple(
            colliders, friction, bodies, articulations, dofs, capacity, systems
        )
        width = self.width
        self.cones = Cones(
            nodes=zeros((8, cone_capacity), vd.i32),
            pair=zeros((8, cone_capacity)),
            data=zeros((CONE_FIELDS, cone_capacity)),
            system=zeros((cone_capacity,), vd.i32),
            jacobian=zeros((3 * width, cone_capacity)),
            gain=zeros((3 * width, cone_capacity)),
            vertex=zeros((3, cone_capacity), vd.i32),
            weight=zeros((3, cone_capacity)),
            impulse=zeros((3, cone_capacity)),
            delta=zeros((3, cone_capacity)),
            runs=zeros((cone_capacity + 1,), vd.i32),
            group_runs=zeros((COLORS + 1,), vd.i32),
            group_cones=zeros((COLORS + 1,), vd.i32),
        )
        self.vertices = surface_vertices(self.real, cone_capacity)
        self.surfaces = no_surfaces(self.real)
        rows = max(self.system_capacity, 1)
        self.motion = Systems(
            qd=zeros((rows, width)), free=zeros((rows, width))
        )
        ring = self.options.anderson + 1
        length = 6 * cell_capacity + 3 * cone_capacity
        self.mix = Mix(
            x=zeros((ring, length)),
            g=zeros((ring, length)),
            partials=zeros((DOT_GROUPS, NORMAL_ENTRIES)),
            weights=zeros((ANDERSON_CAP,)),
            history=zeros((max(self.options.iterations, 1), 1)),
            settings=zeros((SETTINGS,)),
            cell_world=zeros((cell_capacity,), vd.i32),
            cone_world=zeros((cone_capacity,), vd.i32),
            node_world=zeros((cell_capacity,), vd.i32),
            starts=zeros((2, STARTS), vd.i32),
            running=zeros((1,), vd.i32),
            sweeps=zeros((1,), vd.i32),
            done=zeros((1,), vd.i32),
        )
        self.rows = solve_rows(cell_capacity, cone_capacity)
        self.grids = sweep_grids_storage()
        self.h = 0.0
        self.step_module: MixedStep | None = None

    def substep_arguments(self) -> tuple:
        """The step's arguments, in `STEP_NAMES` order."""
        return (
            self.state,
            self.model,
            self.blocks,
            self.nodes,
            self.cells,
            self.cones,
            self.motion,
            self.mix,
            self.colliders,
            self.normals,
            self.friction,
            self.contacts,
            self.settings,
            self.worlds,
            self.stats_storage,
            self.reactions,
            self.body_offsets,
            self.body_members,
            self.bodies,
            self.body_solve,
            self.system_solve,
            self.rows,
            self.grids,
            self.vertices,
            self.surfaces,
        )

    def module(self) -> MixedStep:
        if self.step_module is None:
            session = vd.current_session()
            serial = session is not None and session.arch == vd.cpu
            self.step_module = MixedStep(
                self.real,
                self.cooked.points,
                self.capacity_blocks,
                self.capacity.colliders,
                self.capacity.bodies,
                self.system_capacity,
                self.width,
                self.options,
                serial,
            )
        return self.step_module

    def step(self, dt: float) -> None:
        """One implicit step of `dt` with the colliders where they are at its start."""
        if dt != self.h:
            cooked = self.cooked
            settings = mixed_settings(
                cooked.spacing,
                cooked.origin,
                self.options.gravity,
                dt,
            )
            self.settings[0:MIXED_SETTINGS] = settings.astype(_NUMPY[self.real])
            self.h = dt
        self._start_step()
        self.module()(*self.substep_arguments())

    @property
    def stress(self) -> np.ndarray:
        return self.state.stress.to_numpy().astype(np.float64)

    @property
    def residuals(self) -> np.ndarray:
        """The last step's sweeps' residuals, each the RMS change of the nodes' velocities over `|g| h`."""
        sweeps = int(self.mix.sweeps.to_numpy()[0])
        return self.mix.history.to_numpy()[:sweeps, 0].astype(np.float64)

    def stats(self) -> dict[str, int]:
        """The most active blocks any step wanted, the points out of the grid's key range, the most cones any step
        held and the most sweeps any step took, since the world was made."""
        s = self.stats_storage.to_numpy()
        return {
            "blocks": int(s[STAT_BLOCKS]),
            "lost": int(s[STAT_LOST]),
            "contacts": int(s[STAT_CONTACTS]),
            "iterations": int(s[STAT_ITERATIONS]),
        }
