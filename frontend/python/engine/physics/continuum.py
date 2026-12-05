"""The continuum solver family (architecture.md 7.3): explicit MLS-MPM (Hu et al., SIGGRAPH 2018) on a sparse block
grid, over material points of five constitutive models.

A material point carries its position, velocity, affine velocity `C` (APIC), deformation gradient `F` and one
plastic scalar; its mass, rest volume and material row are its model. A substep sorts the points by grid block and
cell, activates the blocks their kernels reach, gathers the nodes' mass and momentum from the points around them,
solves the nodes' velocities against the contacts (`continuum_contact.py`) and transfers them back.

The grid's nodes are `spacing` apart from `origin`. A node's shifted coordinate is its index plus `NODE_SHIFT` per
axis, so every coordinate in use is nonnegative and a block's is the shifted coordinate over 4. A point's kernel is
the quadratic B-spline on the 3 x 3 x 3 nodes from its base node `floor(x / spacing - 1/2)`, whose block and cell
within the block are its sort keys. A block's key packs its three coordinates in `AXIS_BITS` each and its world
above them, so the worlds of a pool share one grid build and no block holds two worlds' points; a world's points
are the rows `[w per_world, (w + 1) per_world)`.
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd
from vernon_dsl import lib
from vernon_dsl.lib import svd3

from .spatial import REAL

GRID_LANES = 64
BLOCK_SIDE = 4
BLOCK_NODES = BLOCK_SIDE**3
assert BLOCK_NODES == GRID_LANES
AXIS_BITS = 8
BLOCK_BITS = 3 * AXIS_BITS
WORLD_BITS = 8
KEY_BITS = BLOCK_BITS + WORLD_BITS
CELL_BITS = 6
# A pool's worlds: the top world byte stays free, so the two keys past every block's mark the points that hold none.
MAX_WORLDS = 2**WORLD_BITS - 1
# The block coordinate of the block holding the grid's origin, the middle of the key range.
AXIS_CENTER = 2 ** (AXIS_BITS - 1)
NODE_SHIFT = BLOCK_SIDE * AXIS_CENTER
# A point's shifted base coordinate lies in [LOWEST_BASE, HIGHEST_BASE], so the blocks one below its own (which
# gather from it) and one above (which its kernel reaches) have keys that carry nothing into its world's bits. A
# point out of that range is `LOST` and an empty row `EMPTY_ROW`, which sort after it. Device code folds these
# constants, which takes powers rather than shifts.
LOWEST_BASE = BLOCK_SIDE
HIGHEST_BASE = BLOCK_SIDE * (2**AXIS_BITS - 2) - 3
EMPTY_ROW = 2**KEY_BITS - 1
LOST = EMPTY_ROW - 1
AXIS_MASK = 2**AXIS_BITS - 1
# A block's 8 neighbors one step along each axis: those below it gather from its points, those above take its
# points' kernels. Neighbor `t` is offset `(t & 1, (t >> 1) & 1, t >> 2)`.
NEIGHBORS = 8

# Settings, one REAL each. The step is the substep, at `particles.SET_STEP`'s index, which the colliders' kernels read.
SET_STEP = 0
SET_GRAVITY = 1
SET_PLANE_NORMAL = 4
SET_PLANE_OFFSET = 7
# Nonzero when the ground plane collides.
SET_GROUND = 8
SET_GROUND_FRICTION = 9
SET_SPACING = 10
SET_ORIGIN = 11
# A point within this distance of a collider or the ground is a contact.
SET_MARGIN = 14
SET_RELATIVE_TOLERANCE = 15
SET_ABSOLUTE_TOLERANCE = 16
SET_SEARCH_TOLERANCE = 17
CONTINUUM_SETTINGS = 18

# Material kinds and their rows. Elastic: fixed corotated (Stomakhin et al. 2012). Liquid: weakly compressible, Tait's
# equation of state with exponent A and bulk modulus in LAMBDA, Newtonian viscosity in MU (Pa s). Sand: cohesionless
# Mohr-Coulomb on Hencky strain with volume-preserving flow, A the sine of its friction angle. Snow: fixed corotated hardened by
# exp(A (1 - Jp)) up to D, its singular values clamped to [1 - B, 1 + C] (Stomakhin et al. 2013). Clay: von Mises on
# Hencky strain, A the norm of the deviatoric stress (Pa) where it yields.
ELASTIC = 0
LIQUID = 1
SAND = 2
SNOW = 3
CLAY = 4
MAT_KIND = 0
MAT_MU = 1
MAT_LAMBDA = 2
MAT_A = 3
MAT_B = 4
MAT_C = 5
MAT_D = 6
MATERIAL_FIELDS = 7
# A singular value of a point's elastic deformation is kept at least this, so its Hencky strain stays finite.
LEAST_STRETCH = 1e-4

# Each substep's counts: the blocks it activated, which past the grid's capacity were dropped with their points'
# transfers, the points out of the key range (frozen), and the most Newton iterations and contact points.
STAT_BLOCKS = 0
STAT_LOST = 1
STAT_ITERATIONS = 2
STAT_CONTACTS = 3
STATS = 4


@vd.params
class ContinuumState:
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    # The affine velocity `C` of APIC, the velocity gradient MLS-MPM transfers with.
    affine: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.read_write]
    # The elastic deformation gradient; a liquid's is its volume ratio times the identity.
    deformation: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.read_write]
    # Snow's plastic volume ratio Jp; 1 for the other materials.
    plastic: vd.TensorView[REAL, (vd.dyn,), vd.read_write]


@vd.params
class ContinuumModel:
    mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    volume: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    material: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    materials: vd.TensorView[REAL, (vd.dyn, MATERIAL_FIELDS), vd.read_write]


@vd.params
class GridBlocks:
    """The substep's sparse grid. The occupied blocks hold points, in ascending key order: their keys, their points'
    range in the sorted order and each cell's start within it (`cells[k, c]` to `cells[k, c + 1]`). The active
    blocks are the occupied ones and their upper neighbors, in ascending key order, each holding a node per lane.
    `sources[a, t]` is the occupied block at active block `a`'s lower neighbor `t`, and `targets[k, t]` the active
    block at occupied block `k`'s upper neighbor `t`, -1 for none. `counts` holds the occupied and the active
    blocks' counts, each at most the capacity."""

    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    point_block: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    occupied: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    ranges: vd.TensorView[vd.u32, (vd.dyn, 2), vd.read_write]
    cells: vd.TensorView[vd.u32, (vd.dyn, BLOCK_NODES + 1), vd.read_write]
    active: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    sources: vd.TensorView[vd.i32, (vd.dyn, NEIGHBORS), vd.read_write]
    targets: vd.TensorView[vd.i32, (vd.dyn, NEIGHBORS), vd.read_write]
    counts: vd.TensorView[vd.u32, (2,), vd.read_write]


@vd.params
class GridNodes:
    """Per active block's node (`block * BLOCK_NODES + lane`): its mass, its velocity free of contacts and its
    velocity, which the contact solve iterates from the free one."""

    mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    free: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]


# ---- keys and lookups -------------------------------------------------------------------------------------------------


@vd.func
def grid_frame(settings):
    """The grid's origin and spacing."""
    origin = vd.Vector(
        [
            settings[SET_ORIGIN],
            settings[SET_ORIGIN + 1],
            settings[SET_ORIGIN + 2],
        ]
    )
    return origin, settings[SET_SPACING]


@vd.func
def base_node(x, origin, spacing):
    """The shifted coordinates of the point `x`'s base node and its offset from it in spacings, in [1/2, 3/2)."""
    scaled = (x - origin) / spacing
    bx = vd.i32(vd.floor(scaled[0] - 0.5))
    by = vd.i32(vd.floor(scaled[1] - 0.5))
    bz = vd.i32(vd.floor(scaled[2] - 0.5))
    fraction = scaled - vd.Vector([REAL(bx), REAL(by), REAL(bz)])
    return bx + NODE_SHIFT, by + NODE_SHIFT, bz + NODE_SHIFT, fraction


@vd.func
def cell_node(x, origin, spacing):
    """The shifted coordinates of the lowest corner of the cell holding the point `x`, and its offset from it in
    spacings, in [0, 1): a trilinear kernel's base node."""
    scaled = (x - origin) / spacing
    bx = vd.i32(vd.floor(scaled[0]))
    by = vd.i32(vd.floor(scaled[1]))
    bz = vd.i32(vd.floor(scaled[2]))
    fraction = scaled - vd.Vector([REAL(bx), REAL(by), REAL(bz)])
    return bx + NODE_SHIFT, by + NODE_SHIFT, bz + NODE_SHIFT, fraction


@vd.func
def in_range(sx, sy, sz):
    return (
        sx >= LOWEST_BASE
        and sy >= LOWEST_BASE
        and sz >= LOWEST_BASE
        and sx <= HIGHEST_BASE
        and sy <= HIGHEST_BASE
        and sz <= HIGHEST_BASE
    )


@vd.func
def block_key(bx, by, bz):
    return (
        vd.u32(bx) | (vd.u32(by) << AXIS_BITS) | (vd.u32(bz) << (2 * AXIS_BITS))
    )


@vd.func
def key_block(key):
    """A block key's three block coordinates."""
    return (
        vd.i32(key & AXIS_MASK),
        vd.i32((key >> AXIS_BITS) & AXIS_MASK),
        vd.i32((key >> (2 * AXIS_BITS)) & AXIS_MASK),
    )


@vd.func
def neighbor_key(key, t, sign):
    """The key of the neighbor `t` of the block `key` in its world, above it for `sign` 1 and below for -1."""
    bx, by, bz = key_block(key)
    world = (key >> BLOCK_BITS) << BLOCK_BITS
    return world | block_key(
        bx + sign * (t & 1), by + sign * ((t >> 1) & 1), bz + sign * (t >> 2)
    )


@vd.func
def find_key(keys, count, key):
    """The index of `key` among the first `count` ascending `keys`, or -1."""
    low = vd.u32(0)
    high = count
    while low < high:
        middle = (low + high) // 2
        if keys[middle] < key:
            low = middle + 1
        else:
            high = middle
    found = -1
    if low < count:
        if keys[low] == key:
            found = vd.i32(low)
    return found


@vd.func
def spline_weight(f, o):
    """The quadratic B-spline weight of the node `o` (0, 1 or 2) past a point's base node, at its offset `f` in
    [1/2, 3/2)."""
    w = 0.5 * (1.5 - f) * (1.5 - f)
    if o == 1:
        w = 0.75 - (f - 1.0) * (f - 1.0)
    elif o == 2:
        w = 0.5 * (f - 0.5) * (f - 0.5)
    return w


@vd.func
def lane_node(lane):
    """A block lane's node within the block."""
    return lane & 3, (lane >> 2) & 3, lane >> 4


# ---- grid build -------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def point_keys(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    material: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    cell_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    block_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    ids: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    point_block: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    per_world: vd.u32,
    trilinear: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's base cell within its block and its block's key in its world, `LOST` out of the key range and
    `EMPTY_ROW` for a row without a material; the grid build later gives each point in a block it holds that block.
    A `trilinear` grid's base is the cell holding the point (`cell_node`), the quadratic kernel's otherwise."""
    p = gid[0]
    if p < count:
        origin, spacing = grid_frame(settings)
        key = vd.u32(EMPTY_ROW)
        cell = vd.u32(0)
        if material[p] >= 0:
            sx, sy, sz, _ = base_node(x[p], origin, spacing)
            if trilinear != 0:
                sx, sy, sz, _ = cell_node(x[p], origin, spacing)
            key = vd.u32(LOST)
            if in_range(sx, sy, sz):
                key = ((p // per_world) << BLOCK_BITS) | block_key(
                    sx >> 2, sy >> 2, sz >> 2
                )
                cell = (
                    vd.u32(sx & 3)
                    | (vd.u32(sy & 3) << 2)
                    | (vd.u32(sz & 3) << 4)
                )
        cell_keys[p] = cell
        block_keys[p] = key
        ids[p] = p
        point_block[p] = -1


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def keys_in_order(
    block_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ids: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ordered: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The block keys in the cell sort's order, so a stable sort by them orders by block, then by cell."""
    j = gid[0]
    if j < count:
        ordered[j] = block_keys[ids[j]]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def block_heads(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    cell_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    sorted_cells: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    live: vd.TensorView[vd.u32, (2,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags the first point of each block in the sorted order, and writes the count of points in range and of
    points with a material: the last of each writes it, or the first point when there is none."""
    j = gid[0]
    if j < count:
        key = sorted_keys[j]
        held = key < vd.u32(LOST)
        head = held
        if held and j > 0:
            head = sorted_keys[j - 1] != key
        flag = vd.u32(0)
        if head:
            flag = vd.u32(1)
        flags[j] = flag
        sorted_cells[j] = cell_keys[order[j]]
        if held:
            last = j + 1 == count
            if not last:
                last = sorted_keys[j + 1] >= vd.u32(LOST)
            if last:
                vd.scatter(live, 0, j + 1)
        elif j == 0:
            vd.scatter(live, 0, vd.u32(0))
        if key != vd.u32(EMPTY_ROW):
            last = j + 1 == count
            if not last:
                last = sorted_keys[j + 1] == vd.u32(EMPTY_ROW)
            if last:
                vd.scatter(live, 1, j + 1)
        elif j == 0:
            vd.scatter(live, 1, vd.u32(0))


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def block_table(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    sorted_cells: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    heads: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    head_count: vd.TensorView[vd.u32, (1,), vd.read],
    live: vd.TensorView[vd.u32, (2,), vd.read],
    blocks: GridBlocks,
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each occupied block's key, its points' range and its cells' starts, and each of its points' block. Blocks
    past the capacity are dropped: their points keep block -1 and transfer nothing."""
    k = gid[0]
    total = head_count[0]
    held = vd.min(total, capacity)
    if k == 0:
        vd.scatter(blocks.counts, 0, held)
    if k < held:
        start = heads[k]
        end = live[0]
        if k + 1 < total:
            end = heads[k + 1]
        blocks.occupied[k] = sorted_keys[start]
        blocks.ranges[k, 0] = start
        blocks.ranges[k, 1] = end
        c = vd.u32(0)
        for j in range(vd.i32(start), vd.i32(end)):
            cell = sorted_cells[j]
            while c <= cell:
                vd.scatter(blocks.cells, (k, c), vd.u32(j))
                c = c + 1
            vd.scatter(blocks.point_block, blocks.order[j], vd.i32(k))
        while c <= vd.u32(BLOCK_NODES):
            vd.scatter(blocks.cells, (k, c), end)
            c = c + 1


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def reached_keys(
    blocks: GridBlocks,
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    count: vd.TensorView[vd.u32, (1,), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The keys of the blocks each occupied block's kernels reach, itself and its upper neighbors."""
    k = gid[0]
    held = blocks.counts[0]
    if k == 0:
        vd.scatter(count, 0, NEIGHBORS * held)
    if k < held:
        key = blocks.occupied[k]
        for t in vd.static(range(NEIGHBORS)):
            keys[NEIGHBORS * k + t] = neighbor_key(key, t, 1)
            values[NEIGHBORS * k + t] = NEIGHBORS * k + t


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def reached_heads(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    count: vd.TensorView[vd.u32, (1,), vd.read],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags the first of each run of equal reached keys; positions past the count flag nothing."""
    i = gid[0]
    if i < capacity:
        flag = vd.u32(0)
        if i < count[0]:
            flag = vd.u32(1)
            if i > 0:
                if sorted_keys[i - 1] == sorted_keys[i]:
                    flag = vd.u32(0)
        flags[i] = flag


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def active_table(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    heads: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    head_count: vd.TensorView[vd.u32, (1,), vd.read],
    live: vd.TensorView[vd.u32, (2,), vd.read],
    blocks: GridBlocks,
    stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each active block's key, at most the capacity of them; records the blocks wanted and the points lost."""
    a = gid[0]
    total = head_count[0]
    held = vd.min(total, capacity)
    if a == 0:
        vd.scatter(blocks.counts, 1, held)
        vd.scatter(stats, STAT_BLOCKS, vd.max(stats[STAT_BLOCKS], total))
        vd.scatter(stats, STAT_LOST, live[1] - live[0])
    if a < held:
        blocks.active[a] = sorted_keys[heads[a]]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def block_links(
    blocks: GridBlocks,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each active block's occupied lower neighbors and each occupied block's active upper neighbors."""
    b = gid[0]
    occupied = blocks.counts[0]
    active = blocks.counts[1]
    if b < active:
        key = blocks.active[b]
        for t in vd.static(range(NEIGHBORS)):
            blocks.sources[b, t] = find_key(
                blocks.occupied, occupied, neighbor_key(key, t, -1)
            )
    if b < occupied:
        key = blocks.occupied[b]
        for t in vd.static(range(NEIGHBORS)):
            blocks.targets[b, t] = find_key(
                blocks.active, active, neighbor_key(key, t, 1)
            )


class BuildGrid(vd.Module):
    """The substep's sparse grid (`GridBlocks`) for `points` points, `per_world` to a world (all of them by
    default), and at most `capacity` active blocks, its points keyed by their quadratic kernels' base nodes or,
    `trilinear`, by the cells holding them. A `serial` build sorts in one invocation, for the CPU."""

    def __init__(
        self,
        real,
        points: int,
        capacity: int,
        serial: bool,
        trilinear: bool = False,
        per_world: int | None = None,
    ) -> None:
        super().__init__()
        per_world = points if per_world is None else per_world
        if (
            per_world <= 0
            or points % per_world != 0
            or points // per_world > MAX_WORLDS
        ):
            raise ValueError(
                f"{points} points are not at most {MAX_WORLDS} worlds of {per_world}"
            )
        self.specializations = {REAL: real}
        self.trilinear = np.int32(trilinear)
        self.per_world = np.uint32(per_world)
        self.point_grid = (-(-points // GRID_LANES), 1, 1)
        self.reached_grid = (-(-NEIGHBORS * capacity // GRID_LANES), 1, 1)
        self.points = points
        self.capacity = capacity
        self.reached = NEIGHBORS * capacity
        self.by_cell = lib.RadixSort(points, CELL_BITS, serial=serial)
        self.by_block = lib.RadixSort(points, KEY_BITS, serial=serial)
        self.heads = lib.Compact(points)
        self.by_reached = lib.CountedRadixSort(
            self.reached, KEY_BITS, serial=serial
        )
        self.reached_heads = lib.Compact(self.reached)
        self.block_groups = lib.WorkgroupCounts(GRID_LANES, capacity)
        self.node_groups = lib.WorkgroupCounts(1, capacity)

    def forward(
        self,
        x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
        material: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
        settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
        blocks: GridBlocks,
        stats: vd.TensorView[vd.u32, (STATS,), vd.read_write],
    ):
        """Returns the launch grid of a workgroup per active block and the count of occupied blocks, which the
        launches over them take."""
        n = self.points
        count = np.uint32(n)
        point_grid = self.point_grid
        # The working storages start empty where a launch writes what the next reads: every point's, or the
        # counted ones'. The counts start at zero, since an empty grid launches no workgroup that writes them.
        cell_keys = vd.storage.empty(dtype=vd.u32, shape=(n,))
        block_keys = vd.storage.empty(dtype=vd.u32, shape=(n,))
        ids = vd.storage.empty(dtype=vd.u32, shape=(n,))
        by_cell_keys = vd.storage.empty(dtype=vd.u32, shape=(n,))
        by_cell = vd.storage.empty(dtype=vd.u32, shape=(n,))
        ordered = vd.storage.empty(dtype=vd.u32, shape=(n,))
        sorted_keys = vd.storage.empty(dtype=vd.u32, shape=(n,))
        flags = vd.storage.empty(dtype=vd.u32, shape=(n,))
        sorted_cells = vd.storage.empty(dtype=vd.u32, shape=(n,))
        live = vd.storage.zeros(dtype=vd.u32, shape=(2,))
        heads = vd.storage.empty(dtype=vd.u32, shape=(n,))
        point_keys(
            x,
            material,
            settings,
            cell_keys,
            block_keys,
            ids,
            blocks.point_block,
            count,
            self.per_world,
            self.trilinear,
            grid=point_grid,
            specializations=self.specializations,
        )
        self.by_cell(cell_keys, ids, by_cell_keys, by_cell, count)
        keys_in_order(block_keys, by_cell, ordered, count, grid=point_grid)
        self.by_block(ordered, by_cell, sorted_keys, blocks.order, count)
        block_heads(
            sorted_keys,
            blocks.order,
            cell_keys,
            flags,
            sorted_cells,
            live,
            count,
            grid=point_grid,
        )
        head_count = self.heads(flags, heads)
        groups = self.block_groups(head_count)
        block_table(
            sorted_keys,
            sorted_cells,
            heads,
            head_count,
            live,
            blocks,
            np.uint32(self.capacity),
            grid=groups,
        )
        reached = self.reached
        keys = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        values = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        reached_count = vd.storage.zeros(dtype=vd.u32, shape=(1,))
        sorted_reached = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        sorted_values = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        reached_flags = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        active_heads = vd.storage.empty(dtype=vd.u32, shape=(reached,))
        reached_keys(blocks, keys, values, reached_count, grid=groups)
        self.by_reached(
            keys, values, sorted_reached, sorted_values, reached_count
        )
        reached_heads(
            sorted_reached,
            reached_count,
            reached_flags,
            np.uint32(reached),
            grid=self.reached_grid,
        )
        active_count = self.reached_heads(reached_flags, active_heads)
        active_groups = self.block_groups(active_count)
        active_table(
            sorted_reached,
            active_heads,
            active_count,
            live,
            blocks,
            stats,
            np.uint32(self.capacity),
            grid=active_groups,
        )
        block_links(blocks, grid=active_groups)
        return self.node_groups(active_count), head_count


# ---- constitutive models ----------------------------------------------------------------------------------------------


@vd.func
def diagonal(values):
    zero = values[0] * 0.0
    return vd.Matrix(
        [
            [values[0], zero, zero],
            [zero, values[1], zero],
            [zero, zero, values[2]],
        ]
    )


@vd.func
def transposed(a):
    return vd.Matrix(
        [
            [a[0, 0], a[1, 0], a[2, 0]],
            [a[0, 1], a[1, 1], a[2, 1]],
            [a[0, 2], a[1, 2], a[2, 2]],
        ]
    )


@vd.func
def identity_like(a):
    return diagonal(
        vd.Vector(
            [a[0, 0] * 0.0 + 1.0, a[0, 0] * 0.0 + 1.0, a[0, 0] * 0.0 + 1.0]
        )
    )


@vd.func
def determinant(a):
    return (
        a[0, 0] * (a[1, 1] * a[2, 2] - a[1, 2] * a[2, 1])
        - a[0, 1] * (a[1, 0] * a[2, 2] - a[1, 2] * a[2, 0])
        + a[0, 2] * (a[1, 0] * a[2, 1] - a[1, 1] * a[2, 0])
    )


@vd.func
def hencky_strain(sigma):
    """The log of the singular values, each at least `LEAST_STRETCH` (an inverted point's negative one too)."""
    floor = sigma[0] * 0.0 + LEAST_STRETCH
    return vd.Vector(
        [
            vd.log(vd.max(sigma[0], floor)),
            vd.log(vd.max(sigma[1], floor)),
            vd.log(vd.max(sigma[2], floor)),
        ]
    )


@vd.func
def corotated_stress(f, mu, lam):
    """The Kirchhoff stress `P F^T` of fixed corotated elasticity, `2 mu (F - R) F^T + lam J (J - 1) I`."""
    u, sigma, v = svd3(f)
    r = u @ transposed(v)
    j = sigma[0] * sigma[1] * sigma[2]
    return 2.0 * mu * (f - r) @ transposed(f) + lam * j * (
        j - 1.0
    ) * identity_like(f)


@vd.func
def hencky_stress(f, mu, lam):
    """The Kirchhoff stress of St. Venant-Kirchhoff on Hencky strain, `U (2 mu e + lam tr(e)) U^T` with `e` the
    log of F's singular values."""
    u, sigma, _ = svd3(f)
    e = hencky_strain(sigma)
    trace = e[0] + e[1] + e[2]
    return u @ diagonal(2.0 * mu * e + lam * trace) @ transposed(u)


@vd.func
def kirchhoff_stress(material, f, plastic, c):
    """A point's Kirchhoff stress from its material row, elastic deformation, plastic scalar and affine velocity."""
    kind = vd.i32(material[MAT_KIND])
    mu = material[MAT_MU]
    lam = material[MAT_LAMBDA]
    stress = f * 0.0
    if kind == ELASTIC:
        stress = corotated_stress(f, mu, lam)
    elif kind == SNOW:
        hardening = vd.min(
            vd.exp(material[MAT_A] * (1.0 - plastic)), material[MAT_D]
        )
        stress = corotated_stress(f, mu * hardening, lam * hardening)
    elif kind == LIQUID:
        j = determinant(f)
        exponent = material[MAT_A]
        pressure = lam / exponent * (vd.pow(j, -exponent) - 1.0)
        stress = -j * pressure * identity_like(f) + mu * j * (c + transposed(c))
    else:
        stress = hencky_stress(f, mu, lam)
    return stress


@vd.func
def picked(e, i):
    value = e[0]
    if i == 1:
        value = e[1]
    elif i == 2:
        value = e[2]
    return value


@vd.func
def placed(i, value):
    zero = value * 0.0
    result = vd.Vector([value, zero, zero])
    if i == 1:
        result = vd.Vector([zero, value, zero])
    elif i == 2:
        result = vd.Vector([zero, zero, value])
    return result


@vd.func
def mohr_coulomb_return(e, mu, lam, s):
    """The principal Hencky strains `e` returned to cohesionless Mohr-Coulomb's surface: with `t1 >= t2 >= t3` the
    principal Kirchhoff stresses `2 mu e + lam tr(e)` and `s` the friction angle's sine, the plane
    `(t1 - t3) + (t1 + t3) s <= 0` and its two neighbors `(t1 - t2)`, `(t2 - t3)` at the edges.

    The flow is Tresca's (no dilatancy), so the trace stays and each plane's value falls linearly in the plastic
    multipliers. The return is onto the main plane, or, where that would reorder the stresses, onto the edge where
    it meets a neighbor (`t1 = t2` in triaxial compression, `t2 = t3` in extension); a return that would need a
    negative multiplier goes to the hydrostatic axis, inside the surface under compression."""
    high = vd.i32(0)
    low = vd.i32(0)
    a = e[0]
    c = e[0]
    for k in vd.static(range(1, 3)):
        if e[k] > a:
            high = vd.i32(k)
            a = e[k]
        if e[k] < c:
            low = vd.i32(k)
            c = e[k]
    if low == high:
        low = vd.i32(1)
    middle = 3 - high - low
    b = picked(e, middle)
    two = 2.0 * mu
    pressure = 2.0 * lam * (a + b + c)
    f13 = two * (a - c) + (two * (a + c) + pressure) * s
    sorted_out = vd.Vector([a, b, c])
    if f13 > 0.0:
        step = f13 / (2.0 * two)
        sorted_out = vd.Vector([a - step, b, c + step])
        hydrostatic = (a + b + c) / 3.0
        if a - step < b:
            f23 = two * (b - c) + (two * (b + c) + pressure) * s
            coupling = 1.0 - s
            det = two * (4.0 - coupling * coupling)
            da = (2.0 * f13 - coupling * f23) / det
            db = (2.0 * f23 - coupling * f13) / det
            sorted_out = vd.Vector([a - da, b - db, c + da + db])
            if da < 0.0 or db < 0.0:
                sorted_out = vd.Vector([hydrostatic, hydrostatic, hydrostatic])
        elif c + step > b:
            f12 = two * (a - b) + (two * (a + b) + pressure) * s
            coupling = 1.0 + s
            det = two * (4.0 - coupling * coupling)
            da = (2.0 * f13 - coupling * f12) / det
            dc = (2.0 * f12 - coupling * f13) / det
            sorted_out = vd.Vector([a - da - dc, b + dc, c + da])
            if da < 0.0 or dc < 0.0:
                sorted_out = vd.Vector([hydrostatic, hydrostatic, hydrostatic])
    return (
        placed(high, sorted_out[0])
        + placed(middle, sorted_out[1])
        + placed(low, sorted_out[2])
    )


@vd.func
def project_strain(material, e):
    """The Hencky strain `e` returned to cohesionless Mohr-Coulomb's surface (sand: a stretched point loses its
    stress, `mohr_coulomb_return`) or to von Mises' cylinder (clay)."""
    kind = vd.i32(material[MAT_KIND])
    mu = material[MAT_MU]
    lam = material[MAT_LAMBDA]
    trace = e[0] + e[1] + e[2]
    deviator = e - trace / 3.0
    norm = vd.sqrt(vd.dot(deviator, deviator))
    projected = e
    if kind == SAND:
        if trace >= 0.0:
            projected = e * 0.0
        else:
            projected = mohr_coulomb_return(e, mu, lam, material[MAT_A])
    else:
        excess = norm - material[MAT_A] / (2.0 * mu)
        if excess > 0.0:
            projected = e - excess / norm * deviator
    return projected


@vd.func
def plastic_flow(material, f, plastic):
    """The elastic deformation and plastic scalar after the material yields."""
    kind = vd.i32(material[MAT_KIND])
    result = f
    hardened = plastic
    if kind == LIQUID:
        j = determinant(f)
        side = vd.pow(vd.max(j, j * 0.0 + LEAST_STRETCH), 1.0 / 3.0)
        result = side * identity_like(f)
    elif kind == SNOW:
        u, sigma, v = svd3(f)
        low = sigma * 0.0 + 1.0 - material[MAT_B]
        high = sigma * 0.0 + 1.0 + material[MAT_C]
        clamped = vd.clamp(sigma, low, high)
        hardened = (
            plastic
            * (sigma[0] * sigma[1] * sigma[2])
            / (clamped[0] * clamped[1] * clamped[2])
        )
        result = u @ diagonal(clamped) @ transposed(v)
    elif kind == SAND or kind == CLAY:
        u, sigma, v = svd3(f)
        projected = project_strain(material, hencky_strain(sigma))
        stretch = vd.Vector(
            [vd.exp(projected[0]), vd.exp(projected[1]), vd.exp(projected[2])]
        )
        result = u @ diagonal(stretch) @ transposed(v)
    return result, hardened


# ---- transfers --------------------------------------------------------------------------------------------------------

# A point's transfer row: its momentum `m v`, then its affine momentum `m C - h V (4 / dx^2) tau` row-major.
TRANSFER_FIELDS = 12


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def point_transfers(
    state: ContinuumState,
    model: ContinuumModel,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    transfers: vd.TensorView[REAL, (vd.dyn, TRANSFER_FIELDS), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's momentum and affine momentum (MLS-MPM's fused stress and APIC transfer, Hu et al. 2018
    eq. 29), which its nodes gather."""
    p = gid[0]
    if p < count:
        h = settings[SET_STEP]
        spacing = settings[SET_SPACING]
        m = model.mass[p]
        c = state.affine[p]
        stress = kirchhoff_stress(
            model.materials[model.material[p]],
            state.deformation[p],
            state.plastic[p],
            c,
        )
        affine = (
            m * c - (h * model.volume[p] * 4.0 / (spacing * spacing)) * stress
        )
        momentum = m * state.v[p]
        for k in vd.static(range(3)):
            transfers[p, k] = momentum[k]
        for row in vd.static(range(3)):
            for col in vd.static(range(3)):
                transfers[p, 3 + 3 * row + col] = affine[row, col]


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def gather_nodes(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    mass: vd.TensorView[REAL, (vd.dyn,), vd.read],
    transfers: vd.TensorView[REAL, (vd.dyn, TRANSFER_FIELDS), vd.read],
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    nodes: GridNodes,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's mass and momentum from the points of the 27 cells whose kernels reach it, in sorted order, and
    its free velocity with gravity over the substep. A workgroup per active block, a lane per node."""
    a = group[0]
    if a < blocks.counts[1]:
        lane = vd.i32(local[0])
        h = settings[SET_STEP]
        origin, spacing = grid_frame(settings)
        bx, by, bz = key_block(blocks.active[a])
        lx, ly, lz = lane_node(lane)
        nx = BLOCK_SIDE * bx + lx
        ny = BLOCK_SIDE * by + ly
        nz = BLOCK_SIDE * bz + lz
        total = h * 0.0
        momentum = vd.Vector([total, total, total])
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
                        offset = vd.Vector([REAL(ox), REAL(oy), REAL(oz)])
                        corner = vd.Vector(
                            [
                                REAL(cx - NODE_SHIFT),
                                REAL(cy - NODE_SHIFT),
                                REAL(cz - NODE_SHIFT),
                            ]
                        )
                        for j in range(
                            vd.i32(blocks.cells[k, cell]),
                            vd.i32(blocks.cells[k, cell + 1]),
                        ):
                            p = blocks.order[j]
                            f = (x[p] - origin) / spacing - corner
                            w = (
                                spline_weight(f[0], ox)
                                * spline_weight(f[1], oy)
                                * spline_weight(f[2], oz)
                            )
                            row = transfers[p]
                            affine = vd.Matrix(
                                [
                                    [row[3], row[4], row[5]],
                                    [row[6], row[7], row[8]],
                                    [row[9], row[10], row[11]],
                                ]
                            )
                            moved = affine @ ((offset - f) * spacing)
                            total = total + w * mass[p]
                            momentum = momentum + w * (
                                vd.Vector([row[0], row[1], row[2]]) + moved
                            )
        g = gid[0]
        velocity = momentum * 0.0
        if total > 0.0:
            gravity = vd.Vector(
                [
                    settings[SET_GRAVITY],
                    settings[SET_GRAVITY + 1],
                    settings[SET_GRAVITY + 2],
                ]
            )
            velocity = momentum / total + h * gravity
        nodes.mass[g] = total
        nodes.free[g] = velocity
        nodes.v[g] = velocity


@vd.func
def node_of(blocks, k, sx, sy, sz):
    """The node index of the shifted node coordinates within the kernel of a point in occupied block `k`, or -1
    when its block is past the grid's capacity."""
    bx, by, bz = key_block(blocks.occupied[k])
    t = ((sx >> 2) - bx) + 2 * ((sy >> 2) - by) + 4 * ((sz >> 2) - bz)
    a = blocks.targets[k, t]
    node = -1
    if a >= 0:
        node = a * BLOCK_NODES + ((sx & 3) | ((sy & 3) << 2) | ((sz & 3) << 4))
    return node


@vd.func
def point_velocity(blocks, velocities, k, sx, sy, sz, f, spacing):
    """A point's velocity and the sum of its nodes' velocities times their offsets from it, `sum w v (x_i - x)^T`,
    from the nodes' `velocities`."""
    zero = f[0] * 0.0
    velocity = f * 0.0
    moment = vd.Matrix(
        [[zero, zero, zero], [zero, zero, zero], [zero, zero, zero]]
    )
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
                    vi = velocities[node]
                    offset = (
                        vd.Vector([REAL(ox), REAL(oy), REAL(oz)]) - f
                    ) * spacing
                    velocity = velocity + w * vi
                    moment = moment + w * vd.Matrix(
                        [
                            [
                                vi[0] * offset[0],
                                vi[0] * offset[1],
                                vi[0] * offset[2],
                            ],
                            [
                                vi[1] * offset[0],
                                vi[1] * offset[1],
                                vi[1] * offset[2],
                            ],
                            [
                                vi[2] * offset[0],
                                vi[2] * offset[1],
                                vi[2] * offset[2],
                            ],
                        ]
                    )
    return velocity, moment


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def grid_to_points(
    state: ContinuumState,
    model: ContinuumModel,
    blocks: GridBlocks,
    velocities: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's velocity and affine velocity from its nodes' solved velocities, and its trial deformation
    `(I + h C) F`, which `point_flow` returns to the yield surface. A point without a block (lost, or past the
    grid's capacity) keeps its state."""
    p = gid[0]
    if p < count:
        k = blocks.point_block[p]
        if k >= 0:
            h = settings[SET_STEP]
            origin, spacing = grid_frame(settings)
            sx, sy, sz, f = base_node(state.x[p], origin, spacing)
            velocity, moment = point_velocity(
                blocks, velocities, k, sx, sy, sz, f, spacing
            )
            c = (4.0 / (spacing * spacing)) * moment
            state.v[p] = velocity
            state.affine[p] = c
            state.deformation[p] = (
                identity_like(c) + h * c
            ) @ state.deformation[p]


@vd.func
def keeps_volume(material):
    """Whether the material's plastic flow keeps its volume (sand, clay), so its points' volume is averaged."""
    kind = vd.i32(material[MAT_KIND])
    return kind == SAND or kind == CLAY


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def node_volumes(
    state: ContinuumState,
    model: ContinuumModel,
    blocks: GridBlocks,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    volumes: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Each node's mass-weighted mean volume change `det(I + h C)` over the substep of the points of the 27 cells
    whose kernels reach it whose flow keeps their volume, zero with none. Runs before the points move: the cells
    hold where they start."""
    a = group[0]
    if a < blocks.counts[1]:
        h = settings[SET_STEP]
        origin, spacing = grid_frame(settings)
        bx, by, bz = key_block(blocks.active[a])
        lx, ly, lz = lane_node(vd.i32(local[0]))
        nx = BLOCK_SIDE * bx + lx
        ny = BLOCK_SIDE * by + ly
        nz = BLOCK_SIDE * bz + lz
        total = spacing * 0.0
        weighted = total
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
                        for j in range(
                            vd.i32(blocks.cells[k, cell]),
                            vd.i32(blocks.cells[k, cell + 1]),
                        ):
                            p = blocks.order[j]
                            if keeps_volume(model.materials[model.material[p]]):
                                f = (state.x[p] - origin) / spacing - corner
                                w = (
                                    spline_weight(f[0], ox)
                                    * spline_weight(f[1], oy)
                                    * spline_weight(f[2], oz)
                                )
                                total = total + w * model.mass[p]
                                change = (
                                    identity_like(state.affine[p])
                                    + h * state.affine[p]
                                )
                                weighted = weighted + w * model.mass[
                                    p
                                ] * determinant(change)
        mean = total * 0.0
        if total > 0.0:
            mean = weighted / total
        volumes[gid[0]] = mean


@vd.kernel(workgroup_size=(GRID_LANES, 1, 1))
def point_flow(
    state: ContinuumState,
    model: ContinuumModel,
    blocks: GridBlocks,
    volumes: vd.TensorView[REAL, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each point's trial deformation returned to its material's yield surface and its motion over the substep.

    A point whose flow keeps its volume first takes its nodes' mean volume change (`node_volumes`) for its own,
    keeping its shape: `F <- (dJ_bar / dJ)^(1/3) F` (F-bar). With 8 points per cell sharing 27 nodes, a volume per
    point over-constrains the flow. Only the substep's change is averaged: averaging the total volume every
    substep diffuses the compression away from where it is loaded."""
    p = gid[0]
    if p < count:
        k = blocks.point_block[p]
        if k >= 0:
            h = settings[SET_STEP]
            material = model.materials[model.material[p]]
            deformation = state.deformation[p]
            if keeps_volume(material):
                origin, spacing = grid_frame(settings)
                sx, sy, sz, f = base_node(state.x[p], origin, spacing)
                weight = spacing * 0.0
                weighted = weight
                for oz in vd.static(range(3)):
                    for oy in vd.static(range(3)):
                        for ox in vd.static(range(3)):
                            node = node_of(blocks, k, sx + ox, sy + oy, sz + oz)
                            if node >= 0:
                                mean = volumes[node]
                                if mean > 0.0:
                                    w = (
                                        spline_weight(f[0], ox)
                                        * spline_weight(f[1], oy)
                                        * spline_weight(f[2], oz)
                                    )
                                    weight = weight + w
                                    weighted = weighted + w * mean
                j = determinant(
                    identity_like(state.affine[p]) + h * state.affine[p]
                )
                if weight > 0.0 and j > 0.0:
                    deformation = (
                        vd.pow(weighted / (weight * j), 1.0 / 3.0) * deformation
                    )
            flowed, plastic = plastic_flow(
                material, deformation, state.plastic[p]
            )
            state.x[p] = state.x[p] + h * state.v[p]
            state.deformation[p] = flowed
            state.plastic[p] = plastic
