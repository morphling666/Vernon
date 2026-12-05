"""Candidate shape pairs of a scene's pools, rebuilt every step (architecture.md 5, design.md "Broadphase").

Every step bounds each shape over the step's motion, sorts the dynamic shapes by world, and finds in each world the
pairs whose bounds overlap and whose filters admit them:

- a world of at most `ALL_PAIRS_LIMIT` dynamic shapes tests every pair;
- a larger world, when the `BroadPhase` is built with `hierarchy`, builds an LBVH (Karras 2012) over its shapes;
- every dynamic shape queries the static shapes' tree, cooked on the host (`StaticTree`).

Pairs are counted, scanned and written in sorted-shape order, so their order is fixed with no atomics. `counts`
holds the pairs written and the pairs found; more found than written means the buffer overflowed and the host grows
it for later steps.
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd
from vernon_dsl import lib

from .kernels import MARGIN_SPEED, SET_FRAME_STEP, SET_STEP, SETTINGS
from .spatial import REAL, quaternion_matrix
from .template import ShapeKind

LANES = 64
EXTENT_LANES = 128
ALL_PAIRS_LIMIT = 128
MORTON_BITS = 30
# A plane's box: every shape of its world pairs with it, even far below it. Its square still fits a double.
PLANE_REACH = 1e30
HULL = int(ShapeKind.HULL)
SDF = int(ShapeKind.SDF)
EMIT = vd.specialization("EMIT", vd.i32)
HIERARCHY = vd.specialization("HIERARCHY", vd.i32)
# 1 bounds a dynamic shape over the frame's motion (the broadphase); 0 at its pose alone (the scene's queries).
SWEPT = vd.specialization("SWEPT", vd.i32)
# A link shape's `ShapeRows.filter` parent when its articulation's links never meet each other.
APART = -2
# The lanes of a world's refit (`refit_hierarchy`), which only stride its nodes.
REFIT_LANES = vd.specialization("REFIT_LANES", vd.i32)


@vd.params
class ShapeRows:
    body: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    kind: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # The shape's row in the scene's material table.
    material: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # Its collision groups and the groups it meets (`admits`), then for a link's shape its link's parent link, whose
    # shapes it never meets, -1 for a root link, or `APART` when its articulation's links never meet each other.
    filter: vd.TensorView[vd.i32, (vd.dyn, 3), vd.read]
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    # A `HULL` shape's hull in the scene's hull table, else -1.
    hull: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # An `SDF` shape's field in the scene's field table, else -1.
    sdf: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    world: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    active: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    # 1 when the step reports the shape's touching contacts (`sensing.ContactReport`), else 0.
    report: vd.TensorView[vd.i32, (vd.dyn,), vd.read]


@vd.params
class StaticTree:
    """Per world a depth-first tree over its static shapes and its meshes' triangles: node `i`'s first child is
    `i + 1`, and `links[i]` is the node after its subtree, then its leaf or -1. A leaf is a shape's row, or
    `triangle_leaf(t)` for triangle t of the scene's surface table. `roots[w]` is world w's nodes `[start, end)`, and
    `owners[t]` triangle t's mesh row."""

    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    links: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    roots: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    owners: vd.TensorView[vd.i32, (vd.dyn,), vd.read]


def triangle_leaf(triangle):
    """The leaf, and a pair's second, naming triangle `triangle`; -1 marks an inner node, so codes start at -2."""
    return -2 - triangle


@vd.params
class ShapeIndex:
    """The dynamic shapes of each world (`ShapeIndexing`): `keys[p]` the world of sorted position p, `worlds` past the
    live ones, `order[p]` its shape row, `ranges[w]` world w's positions and `bounds` each shape row's box; for a
    world of more than `ALL_PAIRS_LIMIT` shapes its LBVH (`build_hierarchy`), `children` and `spans` per internal
    node and the internal nodes' boxes, `nodes`."""

    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read]
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read]
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    children: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    spans: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    nodes: vd.TensorView[REAL, (vd.dyn, 6), vd.read]


@vd.params
class PairBuffer:
    # Per pair two shape rows: for two dynamic shapes the one earlier in the sorted order first, else the dynamic one.
    # A static second may be a mesh triangle's `triangle_leaf`.
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write]
    # The pairs written, then the pairs found.
    counts: vd.TensorView[vd.u32, (2,), vd.write]


# ---- shape bounds ----------------------------------------------------------------------------------------------------


@vd.func
def shape_extent(kind, size, rotation):
    """Half the world-axis box of a shape with `size` turned by `rotation`, then its radius about its center."""
    axis = vd.Vector([rotation[0, 2], rotation[1, 2], rotation[2, 2]])
    radius = size[0]
    half = size[1]
    extent = vd.Vector([radius, radius, radius])
    reach = 0.0 * radius
    if kind == 1:
        extent = vd.abs(axis) * half + radius
        reach = half
    elif kind == 2 or kind == HULL or kind == SDF:
        extent = vd.abs(rotation) @ size
        reach = vd.norm(size)
    elif kind == 3:
        across = vd.Vector(
            [
                vd.sqrt(vd.max(1.0 - axis[0] * axis[0], 0.0)),
                vd.sqrt(vd.max(1.0 - axis[1] * axis[1], 0.0)),
                vd.sqrt(vd.max(1.0 - axis[2] * axis[2], 0.0)),
            ]
        )
        extent = vd.abs(axis) * half + across * radius
        reach = vd.sqrt(half * half + radius * radius)
    return extent, reach


@vd.kernel(workgroup_size=(LANES, 1, 1))
def shape_bounds(
    shapes: ShapeRows,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A shape's box over the frame: at its pose, swept by its velocity for the frame and grown by its turn and the
    speculative margin; with `SWEPT` 0 at its pose alone. Its sort key is its world for a live dynamic shape, else
    `worlds`, which sorts after."""
    i = gid[0]
    if i < rows:
        geometry = shapes.geometry[i]
        size = geometry[0:3]
        local_rotation = quaternion_matrix(geometry[6:10])
        body = shapes.body[i]
        key = worlds
        if body < 0:
            extent, reach = shape_extent(shapes.kind[i], size, local_rotation)
            center = geometry[3:6]
            bounds[i] = vd.Vector([center - extent, center + extent])
        else:
            pose = q[body]
            twist = v[body]
            body_rotation = quaternion_matrix(pose[0:4])
            rotation = body_rotation @ local_rotation
            offset = body_rotation @ geometry[3:6]
            center = pose[4:7] + offset
            extent, reach = shape_extent(shapes.kind[i], size, rotation)
            if SWEPT == 1:
                frame = settings[SET_FRAME_STEP]
                turn = vd.norm(twist[0:3]) * frame
                sweep = (twist[3:6] + vd.cross(twist[0:3], offset)) * frame
                grow = extent + (
                    turn * reach
                    + 0.5 * turn * turn * vd.norm(offset)
                    + MARGIN_SPEED * settings[SET_STEP]
                )
                low = center - grow
                high = center + grow
                bounds[i] = vd.Vector(
                    [vd.min(low, low + sweep), vd.max(high, high + sweep)]
                )
            else:
                bounds[i] = vd.Vector([center - extent, center + extent])
            if shapes.active[i] != 0:
                key = vd.u32(shapes.world[i])
        keys[i] = key
        values[i] = i


@vd.kernel(workgroup_size=(LANES, 1, 1))
def world_ranges(
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """World w's dynamic shapes are the sorted positions `[ranges[w, 0], ranges[w, 1])`; an empty world's are (0, 0).
    A lane per world, each searching the sorted keys for its first and last."""
    w = gid[0]
    if w < worlds:
        low = vd.i32(0)
        high = vd.i32(rows)
        while low < high:
            middle = (low + high) // 2
            if keys[middle] < w:
                low = middle + 1
            else:
                high = middle
        start = low
        high = vd.i32(rows)
        while low < high:
            middle = (low + high) // 2
            if keys[middle] <= w:
                low = middle + 1
            else:
                high = middle
        ranges[w] = vd.Vector([start, low])


# ---- the LBVH of a large world ---------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(EXTENT_LANES, 1, 1))
def world_extents(
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    extents: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The box of a large world's shape centers, a workgroup per world."""
    w = group[0]
    lane = local[0]
    partial = vd.workgroup_storage(REAL, shape=(EXTENT_LANES, 6))
    span = ranges[w]
    start = vd.workgroup_uniform(span[0])
    end = vd.workgroup_uniform(span[1])
    if end - start > ALL_PAIRS_LIMIT:
        first = bounds[order[start]]
        low = 0.5 * (first[0:3] + first[3:6])
        high = low
        p = start + vd.i32(lane)
        while p < end:
            box = bounds[order[p]]
            center = 0.5 * (box[0:3] + box[3:6])
            low = vd.min(low, center)
            high = vd.max(high, center)
            p += EXTENT_LANES
        partial[lane] = vd.Vector([low, high])
        vd.workgroup_barrier()
        for level in vd.static(range(7)):
            width = vd.u32((EXTENT_LANES // 2) >> level)
            if lane < width:
                mine = partial[lane]
                other = partial[lane + width]
                partial[lane] = vd.Vector(
                    [
                        vd.min(mine[0:3], other[0:3]),
                        vd.max(mine[3:6], other[3:6]),
                    ]
                )
            vd.workgroup_barrier()
        if lane == 0:
            extents[w] = partial[0]


@vd.func
def spread_bits(x):
    """The low 10 bits of `x` with two zero bits after each."""
    x = (x | (x << vd.u32(16))) & vd.u32(0x030000FF)
    x = (x | (x << vd.u32(8))) & vd.u32(0x0300F00F)
    x = (x | (x << vd.u32(4))) & vd.u32(0x030C30C3)
    return (x | (x << vd.u32(2))) & vd.u32(0x09249249)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def morton_codes(
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    extents: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    codes: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The 30-bit Morton code of a sorted shape's center within its world's extent, for a large world; 0 otherwise."""
    p = gid[0]
    if p < rows:
        code = vd.u32(0)
        w = keys[p]
        if w < worlds:
            span = ranges[w]
            if span[1] - span[0] > ALL_PAIRS_LIMIT:
                box = bounds[order[p]]
                extent = extents[w]
                scale = vd.max(extent[3:6] - extent[0:3], 1e-9)
                unit = vd.clamp(
                    (0.5 * (box[0:3] + box[3:6]) - extent[0:3]) / scale,
                    0.0,
                    1.0,
                )
                cell = vd.min(unit * 1024.0, 1023.0)
                code = (
                    (spread_bits(vd.u32(cell[0])) << vd.u32(2))
                    | (spread_bits(vd.u32(cell[1])) << vd.u32(1))
                    | spread_bits(vd.u32(cell[2]))
                )
        codes[p] = code


@vd.kernel(workgroup_size=(LANES, 1, 1))
def world_keys(
    shapes: ShapeRows,
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The world sort key of the shape at each position of `order`, as `shape_bounds` gives it."""
    p = gid[0]
    if p < rows:
        row = order[p]
        key = worlds
        if shapes.body[row] >= 0 and shapes.active[row] != 0:
            key = vd.u32(shapes.world[row])
        keys[p] = key


@vd.func
def leading_zeros(x):
    if x == vd.u32(0):
        return 32
    count = 0
    if (x & vd.u32(0xFFFF0000)) == vd.u32(0):
        count += 16
        x = x << vd.u32(16)
    if (x & vd.u32(0xFF000000)) == vd.u32(0):
        count += 8
        x = x << vd.u32(8)
    if (x & vd.u32(0xF0000000)) == vd.u32(0):
        count += 4
        x = x << vd.u32(4)
    if (x & vd.u32(0xC0000000)) == vd.u32(0):
        count += 2
        x = x << vd.u32(2)
    if (x & vd.u32(0x80000000)) == vd.u32(0):
        count += 1
    return count


@vd.func
def common_prefix(codes, start, count, i, j):
    """Karras's delta: the leading bits shared by the keys of local leaves i and j, a key being the Morton code then
    the position, so that every key differs; -1 for a j outside the world."""
    if j < 0 or j >= count:
        return -1
    a = codes[start + i]
    b = codes[start + j]
    if a != b:
        return leading_zeros(a ^ b)
    return 32 + leading_zeros(vd.u32(i) ^ vd.u32(j))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def build_hierarchy(
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    codes: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    children: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
    spans: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
    done: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Internal node `i` of a large world's tree (Karras 2012, figure 4), at the world's sorted position `start + i`
    for `i < count - 1`. A child `c >= 0` is internal node c and `c < 0` is local leaf `-c - 1`; `spans` holds the
    local leaves a node covers, first and last."""
    p = gid[0]
    if p < rows:
        done[p] = 0
        w = keys[p]
        if w < worlds:
            span = ranges[w]
            start = span[0]
            count = span[1] - start
            i = vd.i32(p) - start
            if count > ALL_PAIRS_LIMIT and i < count - 1:
                d = 1
                if common_prefix(codes, start, count, i, i + 1) < common_prefix(
                    codes, start, count, i, i - 1
                ):
                    d = -1
                least = common_prefix(codes, start, count, i, i - d)
                reach = 2
                while (
                    common_prefix(codes, start, count, i, i + reach * d) > least
                ):
                    reach = reach * 2
                length = 0
                step = reach // 2
                while step >= 1:
                    if (
                        common_prefix(
                            codes, start, count, i, i + (length + step) * d
                        )
                        > least
                    ):
                        length += step
                    step = step // 2
                j = i + length * d
                shared = common_prefix(codes, start, count, i, j)
                split = 0
                step = length
                while step > 1:
                    step = (step + 1) // 2
                    if (
                        common_prefix(
                            codes, start, count, i, i + (split + step) * d
                        )
                        > shared
                    ):
                        split += step
                gamma = i + split * d + vd.min(d, 0)
                first = vd.min(i, j)
                last = vd.max(i, j)
                left = gamma
                if first == gamma:
                    left = -gamma - 1
                right = gamma + 1
                if last == gamma + 1:
                    right = -gamma - 2
                children[p] = vd.Vector([left, right])
                spans[p] = vd.Vector([first, last])


@vd.func
def child_bounds(child, start, order, bounds, nodes):
    if child < 0:
        return bounds[order[start - child - 1]]
    return nodes[start + child]


@vd.kernel(workgroup_size=(REFIT_LANES, 1, 1))
def refit_hierarchy(
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    children: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    nodes: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    done: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    worlds: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """World `group`'s internal-node boxes, bottom up in rounds of its workgroup: a node whose children finished in
    earlier rounds takes the union of their boxes and records the round, `sweep + 1`. A child finished in the same
    round counts as unfinished, so every box a node reads was written before a barrier. A round finishing no node
    leaves none unfinished, since the lowest unfinished node's children have all finished, so the rounds stop at the
    tree's height."""
    finished = vd.workgroup_storage(vd.i32, shape=(REFIT_LANES,))
    lane = vd.i32(local[0])
    if group[0] < worlds:
        span = ranges[group[0]]
        start = vd.workgroup_uniform(span[0])
        count = vd.workgroup_uniform(span[1] - span[0])
        if count > ALL_PAIRS_LIMIT:
            sweep = 0
            going = True
            while going:
                own = 0
                for i in range(lane, count - 1, REFIT_LANES):
                    p = start + i
                    if done[p] == 0:
                        pair = children[p]
                        ready = True
                        for side in vd.static(range(2)):
                            child = pair[side]
                            if child >= 0:
                                mark = done[start + child]
                                if mark == 0 or mark > sweep:
                                    ready = False
                        if ready:
                            a = child_bounds(
                                pair[0], start, order, bounds, nodes
                            )
                            b = child_bounds(
                                pair[1], start, order, bounds, nodes
                            )
                            box = vd.Vector(
                                [vd.min(a[0:3], b[0:3]), vd.max(a[3:6], b[3:6])]
                            )
                            for e in vd.static(range(6)):
                                vd.scatter(nodes, (p, e), box[e])
                            vd.scatter(done, (p,), sweep + 1)
                            own += 1
                finished[lane] = own
                vd.storage_barrier()
                total = 0
                for other in range(REFIT_LANES):
                    total += finished[other]
                going = vd.workgroup_uniform(total > 0)
                sweep += 1
                vd.workgroup_barrier()


# ---- pairs -----------------------------------------------------------------------------------------------------------


@vd.func
def overlap(a, b):
    return vd.all(a[0:3] <= b[3:6]) and vd.all(b[0:3] <= a[3:6])


@vd.func
def admits(shapes, link, a, b):
    """Whether shapes a and b on different bodies may touch: each one's group meets the other's mask, and when both
    are on links of one articulation, its links meet each other and neither link is the other's parent."""
    fa = shapes.filter[a]
    fb = shapes.filter[b]
    body_a = shapes.body[a]
    body_b = shapes.body[b]
    admitted = (
        body_a != body_b and (fa[0] & fb[1]) != 0 and (fb[0] & fa[1]) != 0
    )
    if admitted and body_a >= 0 and body_b >= 0:
        link_a = link[body_a]
        link_b = link[body_b]
        if link_a[0] >= 0 and link_a[0] == link_b[0]:
            admitted = (
                fa[2] != APART
                and fb[2] != APART
                and fa[2] != link_b[1]
                and fb[2] != link_a[1]
            )
    return admitted


@vd.func
def emit(pairs, slot, a, b):
    if slot < vd.i32(pairs.shape[0]):
        vd.scatter(pairs, (slot, 0), a)
        vd.scatter(pairs, (slot, 1), b)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def find_pairs(
    shapes: ShapeRows,
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    index: ShapeIndex,
    tree: StaticTree,
    slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
    rows: vd.u32,
    worlds: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The pairs of the dynamic shape at sorted position p: with the later shapes of its world, then with its world's
    static shapes. With `EMIT` 0 it stores their number in `slots[p]`; with `EMIT` 1 it writes them from the first
    slot `slots[p]`, the scan of those numbers."""
    p = gid[0]
    found = 0
    if p < rows:
        w = index.keys[p]
        if w < worlds:
            base = 0
            if EMIT == 1:
                base = vd.i32(slots[p])
            row = vd.i32(index.order[p])
            mine = index.bounds[row]
            span = index.ranges[w]
            start = span[0]
            end = span[1]
            count = end - start
            tree_world = False
            if HIERARCHY == 1:
                tree_world = count > ALL_PAIRS_LIMIT
            if tree_world:
                local = vd.i32(p) - start
                node = 0
                leaf = False
                while True:
                    last = node
                    box = index.bounds[vd.i32(index.order[start + node])]
                    if not leaf:
                        last = index.spans[start + node][1]
                        box = index.nodes[start + node]
                    descend = False
                    if last > local and overlap(mine, box):
                        if leaf:
                            other = vd.i32(index.order[start + node])
                            if admits(shapes, link, row, other):
                                if EMIT == 1:
                                    emit(pairs, base + found, row, other)
                                found += 1
                        else:
                            descend = True
                    if descend:
                        child = index.children[start + node][0]
                        leaf = child < 0
                        node = child
                        if leaf:
                            node = -child - 1
                    else:
                        if last == count - 1:
                            break
                        node = last + 1
                        leaf = True
                        if node < count - 1:
                            if index.spans[start + node][0] == node:
                                leaf = False
            else:
                q = vd.i32(p) + 1
                while q < end:
                    other = vd.i32(index.order[q])
                    if overlap(mine, index.bounds[other]) and admits(
                        shapes, link, row, other
                    ):
                        if EMIT == 1:
                            emit(pairs, base + found, row, other)
                        found += 1
                    q += 1
            root = tree.roots[w]
            node = root[0]
            while node < root[1]:
                entry = tree.links[node]
                if overlap(mine, tree.bounds[node]):
                    if entry[1] != -1:
                        owner = entry[1]
                        if owner < -1:
                            owner = tree.owners[-2 - owner]
                        if admits(shapes, link, row, owner):
                            if EMIT == 1:
                                emit(pairs, base + found, row, entry[1])
                            found += 1
                    node += 1
                else:
                    node = entry[0]
    if EMIT == 0:
        if p < vd.u32(slots.shape[0]):
            slots[p] = vd.u32(found)


@vd.kernel(workgroup_size=(1, 1, 1))
def finish_pairs(
    total: vd.TensorView[vd.u32, (1,), vd.read],
    counts: vd.TensorView[vd.u32, (2,), vd.write],
    capacity: vd.u32,
) -> None:
    found = total[0]
    counts[0] = vd.min(found, capacity)
    counts[1] = found


@vd.kernel(workgroup_size=(LANES, 1, 1))
def clear_marks(
    done: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    rows: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    p = gid[0]
    if p < rows:
        done[p] = 0


def _groups(count: int) -> tuple[int, int, int]:
    return (max(-(-count // LANES), 1), 1, 1)


class ShapeIndexing(vd.Module):
    """A `ShapeIndex` of a scene whose shape pool holds `capacity` rows: its shapes' boxes, over the frame's motion
    when `swept`, its dynamic shapes sorted by world and, with `hierarchy`, an LBVH per world of more than
    `ALL_PAIRS_LIMIT` of them. A `serial` index, for the CPU, refits with one lane per world and sorts in one
    invocation (`lib.RadixSort`)."""

    def __init__(
        self,
        real,
        capacity: int,
        worlds: int,
        *,
        hierarchy: bool = False,
        serial: bool = False,
        swept: bool = True,
    ) -> None:
        super().__init__()
        self.real = real
        self.capacity = int(capacity)
        self.worlds = int(worlds)
        self.hierarchy = bool(hierarchy)
        self.world_count = self.worlds
        self.bound_specializations = {REAL: real, SWEPT: int(bool(swept))}
        self.refit_specializations = {
            REAL: real,
            REFIT_LANES: 1 if serial else LANES,
        }
        self.grid = _groups(self.capacity)
        self.world_grid = _groups(self.worlds)
        self.extent_grid = (self.worlds, 1, 1)
        world_bits = max(self.worlds.bit_length(), 1)
        self.by_world = lib.RadixSort(self.capacity, world_bits, serial=serial)
        if self.hierarchy:
            self.by_code = lib.RadixSort(
                self.capacity, MORTON_BITS, serial=serial
            )
            self.regroup = lib.RadixSort(
                self.capacity, world_bits, serial=serial
            )

    def forward(
        self,
        shapes: ShapeRows,
        q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
        v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        index: ShapeIndex,
        rows: vd.u32,
    ) -> None:
        keys = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        values = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        shape_bounds(
            shapes,
            q,
            v,
            settings,
            index.bounds,
            keys,
            values,
            rows,
            self.world_count,
            grid=self.grid,
            specializations=self.bound_specializations,
        )
        self.by_world(keys, values, index.keys, index.order, rows)
        world_ranges(
            index.keys,
            index.ranges,
            rows,
            self.world_count,
            grid=self.world_grid,
        )
        if self.hierarchy:
            extents = vd.storage.zeros(dtype=self.real, shape=(self.worlds, 6))
            codes = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
            coded = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
            by_code = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
            done = vd.storage.zeros(dtype=vd.i32, shape=(self.capacity,))
            world_extents(
                index.ranges,
                index.order,
                index.bounds,
                extents,
                grid=self.extent_grid,
                specializations={REAL: self.real},
            )
            morton_codes(
                index.keys,
                index.order,
                index.ranges,
                index.bounds,
                extents,
                codes,
                rows,
                self.world_count,
                grid=self.grid,
                specializations={REAL: self.real},
            )
            self.by_code(codes, index.order, coded, by_code, rows)
            world_keys(
                shapes,
                by_code,
                keys,
                rows,
                self.world_count,
                grid=self.grid,
                specializations={REAL: self.real},
            )
            self.regroup(keys, by_code, index.keys, index.order, rows)
            morton_codes(
                index.keys,
                index.order,
                index.ranges,
                index.bounds,
                extents,
                codes,
                rows,
                self.world_count,
                grid=self.grid,
                specializations={REAL: self.real},
            )
            build_hierarchy(
                index.keys,
                index.ranges,
                codes,
                index.children,
                index.spans,
                done,
                rows,
                self.world_count,
                grid=self.grid,
            )
            refit_hierarchy(
                index.ranges,
                index.order,
                index.bounds,
                index.children,
                index.nodes,
                done,
                self.world_count,
                grid=self.extent_grid,
                specializations=self.refit_specializations,
            )


class IndexRefit(vd.Module):
    """A built `ShapeIndexing` index's boxes at the shapes' poses alone, its trees refit over them. The sort and the
    trees' topology stay valid while no shape changes world or activity, so the boxes stay exact and the trees only
    loosen."""

    def __init__(
        self,
        real,
        capacity: int,
        worlds: int,
        *,
        hierarchy: bool = False,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.capacity = int(capacity)
        self.hierarchy = bool(hierarchy)
        self.world_count = int(worlds)
        self.bound_specializations = {REAL: real, SWEPT: 0}
        self.refit_specializations = {
            REAL: real,
            REFIT_LANES: 1 if serial else LANES,
        }
        self.grid = _groups(self.capacity)
        self.extent_grid = (self.world_count, 1, 1)

    def forward(
        self,
        shapes: ShapeRows,
        q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
        v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        index: ShapeIndex,
        rows: vd.u32,
    ) -> None:
        keys = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        values = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        shape_bounds(
            shapes,
            q,
            v,
            settings,
            index.bounds,
            keys,
            values,
            rows,
            self.world_count,
            grid=self.grid,
            specializations=self.bound_specializations,
        )
        if self.hierarchy:
            done = vd.storage.zeros(dtype=vd.i32, shape=(self.capacity,))
            clear_marks(done, rows, grid=self.grid)
            refit_hierarchy(
                index.ranges,
                index.order,
                index.bounds,
                index.children,
                index.nodes,
                done,
                self.world_count,
                grid=self.extent_grid,
                specializations=self.refit_specializations,
            )


class PairFinding(vd.Module):
    """The candidate pairs of a swept `ShapeIndexing` index into a buffer of `pair_capacity` pairs. With `hierarchy`,
    a world of more than `ALL_PAIRS_LIMIT` dynamic shapes walks its LBVH; without, it tests every pair, which finds
    the same pairs."""

    def __init__(
        self,
        real,
        capacity: int,
        pair_capacity: int,
        worlds: int,
        *,
        hierarchy: bool = False,
    ) -> None:
        super().__init__()
        self.capacity = int(capacity)
        self.pair_limit = int(pair_capacity)
        self.world_count = int(worlds)
        self.grid = _groups(self.capacity)
        self.count_specializations = {
            REAL: real,
            HIERARCHY: int(bool(hierarchy)),
            EMIT: 0,
        }
        self.emit_specializations = {
            REAL: real,
            HIERARCHY: int(bool(hierarchy)),
            EMIT: 1,
        }
        self.scan = lib.ExclusiveScan(self.capacity)

    def forward(
        self,
        shapes: ShapeRows,
        link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
        index: ShapeIndex,
        tree: StaticTree,
        pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
        pair_counts: vd.TensorView[vd.u32, (2,), vd.write],
        rows: vd.u32,
    ) -> None:
        counts = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        offsets = vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,))
        find_pairs(
            shapes,
            link,
            index,
            tree,
            counts,
            pairs,
            rows,
            self.world_count,
            grid=self.grid,
            specializations=self.count_specializations,
        )
        total = self.scan(counts, offsets)
        find_pairs(
            shapes,
            link,
            index,
            tree,
            offsets,
            pairs,
            rows,
            self.world_count,
            grid=self.grid,
            specializations=self.emit_specializations,
        )
        finish_pairs(total, pair_counts, self.pair_limit, grid=(1, 1, 1))


class BroadPhase(vd.Module):
    """The candidate pairs of a scene whose shape pool holds `capacity` rows, into a buffer of `pair_capacity` pairs:
    a swept `ShapeIndexing`, then `PairFinding`. A `serial` broadphase, for the CPU, refits with one lane per world
    and sorts in one invocation."""

    def __init__(
        self,
        real,
        capacity: int,
        pair_capacity: int,
        worlds: int,
        *,
        hierarchy: bool = False,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.real = real
        self.capacity = int(capacity)
        self.worlds = int(worlds)
        self.hierarchy = bool(hierarchy)
        self.index = ShapeIndexing(
            real, capacity, worlds, hierarchy=hierarchy, serial=serial
        )
        self.find = PairFinding(
            real, capacity, pair_capacity, worlds, hierarchy=hierarchy
        )

    def forward(
        self,
        shapes: ShapeRows,
        q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
        v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        tree: StaticTree,
        bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
        pair_counts: vd.TensorView[vd.u32, (2,), vd.write],
        rows: vd.u32,
    ) -> None:
        index = ShapeIndex(
            keys=vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,)),
            order=vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,)),
            ranges=vd.storage.zeros(dtype=vd.i32, shape=(self.worlds, 2)),
            bounds=bounds,
            children=vd.storage.zeros(dtype=vd.i32, shape=(self.capacity, 2)),
            spans=vd.storage.zeros(dtype=vd.i32, shape=(self.capacity, 2)),
            nodes=vd.storage.zeros(dtype=self.real, shape=(self.capacity, 6)),
        )
        self.index(shapes, q, v, settings, index, rows)
        self.find(shapes, link, index, tree, pairs, pair_counts, rows)


# ---- the static tree, on the host -----------------------------------------------------------------------------------


def _quaternion_matrices(q: np.ndarray) -> np.ndarray:
    w, x, y, z = (q[:, k] for k in range(4))
    s = 2.0 / np.einsum("ij,ij->i", q, q)
    return np.stack(
        [
            np.stack(
                [
                    1 - s * (y * y + z * z),
                    s * (x * y - w * z),
                    s * (x * z + w * y),
                ],
                -1,
            ),
            np.stack(
                [
                    s * (x * y + w * z),
                    1 - s * (x * x + z * z),
                    s * (y * z - w * x),
                ],
                -1,
            ),
            np.stack(
                [
                    s * (x * z - w * y),
                    s * (y * z + w * x),
                    1 - s * (x * x + y * y),
                ],
                -1,
            ),
        ],
        -2,
    )


def static_boxes(kinds: np.ndarray, geometry: np.ndarray) -> np.ndarray:
    """The world boxes (low, high) of static shapes, as `shape_bounds` gives them."""
    rotation = _quaternion_matrices(geometry[:, 6:10])
    size = geometry[:, 0:3]
    axis = rotation[:, :, 2]
    radius = size[:, 0:1]
    half = size[:, 1:2]
    extent = np.repeat(radius, 3, axis=1)
    capsule = kinds == ShapeKind.CAPSULE
    extent[capsule] = (np.abs(axis) * half + radius)[capsule]
    box = (
        (kinds == ShapeKind.BOX)
        | (kinds == ShapeKind.HULL)
        | (kinds == ShapeKind.SDF)
    )
    extent[box] = np.einsum("nij,nj->ni", np.abs(rotation), size)[box]
    cylinder = kinds == ShapeKind.CYLINDER
    across = np.sqrt(np.maximum(1.0 - axis * axis, 0.0))
    extent[cylinder] = (np.abs(axis) * half + across * radius)[cylinder]
    extent[kinds == ShapeKind.PLANE] = PLANE_REACH
    center = geometry[:, 3:6]
    return np.concatenate([center - extent, center + extent], axis=1)


def triangle_boxes(corners: np.ndarray) -> np.ndarray:
    return np.concatenate([corners.min(axis=1), corners.max(axis=1)], axis=1)


def _area(low: np.ndarray, high: np.ndarray) -> np.ndarray:
    d = np.maximum(high - low, 0.0)
    return d[..., 0] * d[..., 1] + d[..., 1] * d[..., 2] + d[..., 2] * d[..., 0]


def build_static_tree(
    boxes: np.ndarray, rows: np.ndarray, worlds: np.ndarray, world_count: int
):
    """Per world a depth-first SAH tree over the `boxes` of its static leaves `rows` (shape rows and triangle
    leaves): (bounds, links, roots) as `StaticTree` holds them. A subtree of m leaves has 2m - 1 nodes, so each node's
    escape link is known before its children are built. Each split sorts the node's leaves along the longest axis of
    their centers, ties by leaf, and cuts where the surface area heuristic is least, so the tree depends only on the
    leaves."""
    order = np.lexsort((rows, worlds))
    boxes, rows, worlds = boxes[order], rows[order], worlds[order]
    sizes = np.bincount(worlds, minlength=world_count)[:world_count]
    nodes = np.maximum(2 * sizes - 1, 0)
    ends = np.cumsum(nodes)
    roots = np.stack([ends - nodes, ends], axis=1).astype(np.int32)
    bounds = np.zeros((max(int(ends[-1]) if world_count else 0, 1), 6))
    links = np.zeros((bounds.shape[0], 2), dtype=np.int32)
    for w in range(world_count):
        members = np.flatnonzero(worlds == w)
        if members.size == 0:
            continue
        stack = [(int(roots[w, 0]), members)]
        while stack:
            index, items = stack.pop()
            low = boxes[items, 0:3].min(axis=0)
            high = boxes[items, 3:6].max(axis=0)
            bounds[index] = np.concatenate([low, high])
            links[index, 0] = index + 2 * items.size - 1
            if items.size == 1:
                links[index, 1] = rows[items[0]]
                continue
            links[index, 1] = -1
            centers = 0.5 * (boxes[items, 0:3] + boxes[items, 3:6])
            axis = int(np.argmax(centers.max(axis=0) - centers.min(axis=0)))
            items = items[np.lexsort((rows[items], centers[:, axis]))]
            low_prefix = np.minimum.accumulate(boxes[items, 0:3], axis=0)
            high_prefix = np.maximum.accumulate(boxes[items, 3:6], axis=0)
            low_suffix = np.minimum.accumulate(boxes[items[::-1], 0:3], axis=0)[
                ::-1
            ]
            high_suffix = np.maximum.accumulate(
                boxes[items[::-1], 3:6], axis=0
            )[::-1]
            counts = np.arange(1, items.size)
            cost = _area(low_prefix[:-1], high_prefix[:-1]) * counts + _area(
                low_suffix[1:], high_suffix[1:]
            ) * (items.size - counts)
            cut = int(np.argmin(cost)) + 1
            left, right = items[:cut], items[cut:]
            stack.append((index + 2 * left.size, right))
            stack.append((index + 1, left))
    return bounds, links, roots


def validate_static_tree(
    bounds, links, roots, rows: np.ndarray, boxes: np.ndarray
) -> None:
    """Every world's nodes form one tree whose leaves are its static leaves `rows` once each, every node's box holds
    its children's, and every escape link is the node after the subtree."""
    seen = []
    for start, end in roots:
        if start == end:
            continue
        stack = [(int(start), int(end))]
        while stack:
            index, stop = stack.pop()
            if links[index, 0] != stop:
                raise AssertionError(
                    f"node {index} escapes to {links[index, 0]}, not {stop}"
                )
            if links[index, 1] != -1:
                if stop != index + 1:
                    raise AssertionError(f"leaf {index} has children")
                seen.append(int(links[index, 1]))
                continue
            left = index + 1
            right = int(links[left, 0])
            if not left < right < stop:
                raise AssertionError(
                    f"node {index} does not split into two subtrees"
                )
            for child in (left, right):
                if np.any(bounds[child, 0:3] < bounds[index, 0:3]) or np.any(
                    bounds[child, 3:6] > bounds[index, 3:6]
                ):
                    raise AssertionError(
                        f"node {index} does not hold child {child}"
                    )
            stack.append((left, right))
            stack.append((right, stop))
    if sorted(seen) != sorted(rows.tolist()):
        raise AssertionError("the leaves are not exactly the static leaves")
    by_row = dict(zip(rows.tolist(), boxes, strict=True))
    for start, end in roots:
        for index in range(int(start), int(end)):
            if links[index, 1] != -1 and not np.array_equal(
                bounds[index], by_row[int(links[index, 1])]
            ):
                raise AssertionError(f"leaf {index} does not hold its box")
