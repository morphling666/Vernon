"""Mixed MPM's sweeps on the device (design.md, Continuum, Mixed MPM): the Gauss-Seidel sweeps and Anderson mixes of
the NumPy reference (`mixed_mpm.py`) as one VernonDSL Module, over the cells and cones `mixed_step.py` assembles.

A sweep is a dispatch per cell color, then per cone group a dispatch of its cells' cones and one of the systems'
pushes. A cell's 8 corners take 8 lanes, which sum its strain rate by subgroup shuffles and each update their own
node. A cone group is a parity of cells, or a bilateral shape's nodes: one lane runs a cell's cones in order, as the
reference's batches of one rank after another. The Anderson mix keeps its sweeps' impulses in two rings of vectors
(the cells' 6 rows of capacity, then the cones' 3), solves each world's least squares from the normal equations of
that world's differences in one lane, and rebuilds the velocities from the projected mix, a lane per node gathering
the impulses of the live cells it is a corner of and of their cones.

The launches cover the storages' capacities and read their counts from the storages, so one traced program serves
every step whose counts fit.
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd

from .continuum import BLOCK_NODES
from .spatial import REAL

SYSTEM_DOFS = vd.specialization("SYSTEM_DOFS", vd.i32)
# The most sweeps an Anderson mix spans; the normal equations are laid out at this size.
ANDERSON_CAP = 8
NORMAL_ENTRIES = ANDERSON_CAP * ANDERSON_CAP + ANDERSON_CAP

LANES = 64
REDUCE_LANES = 64
REDUCE_LEVELS = 6
RESIDUAL_LANES = 256
RESIDUAL_LEVELS = 8
# The workgroups summing the normal equations' partials, which the solve adds in their order.
DOT_GROUPS = 128
COLORS = 8
# A floor f32 holds: literals fold at f32, where 1e-300 is zero.
TINY = 1.0e-30

# A cone's fields: its frame's rows (normal, then two tangents), the surface velocity it holds in world axes, its
# approach speed, friction, step and normal inverse, and whether it is bilateral (1) or a Coulomb cone (0).
CONE_FRAME = 0
CONE_SURFACE = 9
CONE_APPROACH = 12
CONE_MU = 13
CONE_RHO = 14
CONE_NORMAL_INVERSE = 15
CONE_BILATERAL = 16
CONE_FIELDS = 17

# The settings: the residual's scale `|g| h`, Anderson's regularization and its ring's slots, and the residual a
# world stops below after its least sweeps.
SET_SCALE = 0
SET_REGULARIZATION = 1
SET_RING = 2
SET_TOLERANCE = 3
SET_LEAST = 4
SETTINGS = 5

# `Mix.starts`' columns: per color its first cell, per group its first cone, then the world's first node.
NODE_START = 2 * COLORS
STARTS = 2 * COLORS + 1


@vd.params
class Cells:
    """Cells sorted by color, `starts` each color's first: per cell its Q1 strain operator in the stress basis by
    corner (`b8[3 r + s, 8 c + a]`, row r, axis s, corner a), its corners' nodes, its offsets, cone slope and step,
    its impulse `h lambda` and its cones' run (`Cones.runs`, -1 for none)."""

    b8: vd.TensorView[REAL, (18, vd.dyn), vd.read_write]
    nodes: vd.TensorView[vd.i32, (8, vd.dyn), vd.read_write]
    data: vd.TensorView[REAL, (8, vd.dyn), vd.read_write]
    impulse: vd.TensorView[REAL, (6, vd.dyn), vd.read_write]
    starts: vd.TensorView[vd.i32, (COLORS + 1,), vd.read_write]
    run: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class Nodes:
    """The nodes' inverse masses and masses, velocities, velocities without impulses, velocities where the sweep
    started, and the live cells each is a corner of: `corners[a, n]` the cell whose corner a node `n` is, -1 for
    none."""

    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    u: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    free: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    before: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]
    corners: vd.TensorView[vd.i32, (8, vd.dyn), vd.read_write]


@vd.params
class Cones:
    """Cones sorted by group, then cell, then rank. Each holds `sum pair[a] u[nodes[a]]`; `system` responds (-1 for
    none) through `jacobian[3 d + i]` (world axis i of the cone's velocity per dof d) and `gain[3 d + i]` (dof d's
    change per world impulse along i, `A^-1 J^T`); a deformable's surface responds through the touched vertices
    `vertex[k]` (`SurfaceVertices`, -1 for none), its velocity their changes' blend by `weight[k]`. `impulse` is in
    the cone's frame, `delta` the last change (or, in a rebuild, the whole impulse) in world axes. `runs` start each
    cell's cones, `group_runs` each group's runs and `group_cones` each group's cones."""

    nodes: vd.TensorView[vd.i32, (8, vd.dyn), vd.read_write]
    pair: vd.TensorView[REAL, (8, vd.dyn), vd.read_write]
    data: vd.TensorView[REAL, (CONE_FIELDS, vd.dyn), vd.read_write]
    system: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    jacobian: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    gain: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    vertex: vd.TensorView[vd.i32, (3, vd.dyn), vd.read_write]
    weight: vd.TensorView[REAL, (3, vd.dyn), vd.read_write]
    impulse: vd.TensorView[REAL, (3, vd.dyn), vd.read_write]
    delta: vd.TensorView[REAL, (3, vd.dyn), vd.read_write]
    runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    group_runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    group_cones: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class SurfaceVertices:
    """The deformables' surface vertices the cones touch, unknowns of the solve as a system is (architecture.md
    7.4): their count, and per touched vertex its particle row in the deformable pool, its entries' range among
    `entries` (an entry `3 c + k` is corner `k` of cone `c`; sorted by particle row, then cone), their weights summed
    per cone group, its inverse mass (0 for a pinned or carried vertex, which holds to its motion) and its
    change of velocity over the step relative to its given motion."""

    count: vd.TensorView[vd.u32, (1,), vd.read_write]
    row: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write]
    entries: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write]
    shares: vd.TensorView[REAL, (vd.dyn, COLORS), vd.read_write]
    inverse_mass: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    u: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]


@vd.params
class Systems:
    """Each system's velocity and its velocity without impulses."""

    qd: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    free: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]


@vd.params
class Mix:
    """Anderson's rings of the sweeps' starting impulses `x` and resulting impulses `g` by slot; per world its
    normal equations' partial sums by workgroup (row `DOT_GROUPS w + group`: `ANDERSON_CAP` squared entries, then
    the right-hand side) and its weights (`ANDERSON_CAP w + j`); `history[k, w]` world `w`'s residual after sweep
    `k`, the settings and the sweeps done before the running chunk. Each sorted cell's, cone's and node's world (-1
    for a node past the active blocks), and `starts[w, k]` world `w`'s first cell of color `k` (`k < COLORS`), first
    cone of group `k - COLORS` or first node (`NODE_START`), one row past the last world closing them: within a
    color, cells and cones are in world order, and the nodes are. Per world, whether it still sweeps (1) and the
    sweeps it took."""

    x: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    g: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    partials: vd.TensorView[REAL, (vd.dyn, NORMAL_ENTRIES), vd.read_write]
    weights: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    history: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read]
    done: vd.TensorView[vd.i32, (1,), vd.read_write]
    cell_world: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    cone_world: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    node_world: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    starts: vd.TensorView[vd.i32, (vd.dyn, STARTS), vd.read_write]
    running: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    sweeps: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class SweepGrids:
    """The sweeps' workgroup counts, from the live counts while a world sweeps and zero once none does: a cell
    color's corners (the most of any color), a cone group's runs (likewise), the systems' and touched vertices'
    pushes, the worlds, the
    normal equations' sums, the impulse vector's live entries and nodes, the nodes and systems, and the live cells
    and cones."""

    corners: vd.TensorView[vd.u32, (3,), vd.read_write]
    runs: vd.TensorView[vd.u32, (3,), vd.read_write]
    pushes: vd.TensorView[vd.u32, (3,), vd.read_write]
    worlds: vd.TensorView[vd.u32, (3,), vd.read_write]
    dots: vd.TensorView[vd.u32, (3,), vd.read_write]
    entries: vd.TensorView[vd.u32, (3,), vd.read_write]
    nodes: vd.TensorView[vd.u32, (3,), vd.read_write]
    blend: vd.TensorView[vd.u32, (3,), vd.read_write]


@vd.func
def sweeping(mix: Mix, w: vd.i32):
    """Whether world `w` (-1 for none) still sweeps."""
    return w >= 0 and mix.running[vd.max(w, 0)] != 0


@vd.func
def ring_count(mix: Mix, sweep: vd.i32):
    """The ring's entries after the running chunk's sweep `sweep`: the chunks start at multiples of its slots."""
    return vd.min(mix.done[0] + sweep + 1, vd.i32(mix.settings[SET_RING] + 0.5))


@vd.func
def mixed(mix: Mix, sweep: vd.i32):
    """Whether the running chunk's sweep `sweep` mixes (-1 for a rebuild or push outside a mix, which always run)."""
    return sweep < 0 or ring_count(mix, sweep) >= 2


# ---- local steps ------------------------------------------------------------------------------------------------------


@vd.func
def project_cone6(r, slope):
    """`r` projected onto `|r_T| <= slope r_N` in 6 dimensions."""
    zero = r[0] * 0.0
    tr = vd.sqrt(
        r[1] * r[1] + r[2] * r[2] + r[3] * r[3] + r[4] * r[4] + r[5] * r[5]
    )
    out = r
    if tr * slope <= -r[0]:
        out = vd.Vector([zero, zero, zero, zero, zero, zero])
    elif tr > slope * r[0]:
        scale = (r[0] + slope * tr) / (1.0 + slope * slope)
        k = slope * scale / vd.max(tr, TINY)
        out = vd.Vector(
            [scale, k * r[1], k * r[2], k * r[3], k * r[4], k * r[5]]
        )
    return out


@vd.func
def project_cone3(r, mu):
    zero = r[0] * 0.0
    tr = vd.sqrt(r[1] * r[1] + r[2] * r[2])
    out = r
    if tr * mu <= -r[0]:
        out = vd.Vector([zero, zero, zero])
    elif tr > mu * r[0]:
        scale = (r[0] + mu * tr) / (1.0 + mu * mu)
        k = mu * scale / vd.max(tr, TINY)
        out = vd.Vector([scale, k * r[1], k * r[2]])
    return out


@vd.func
def cone_frame(data, c):
    normal = vd.Vector(
        [
            data[CONE_FRAME + 0, c],
            data[CONE_FRAME + 1, c],
            data[CONE_FRAME + 2, c],
        ]
    )
    first = vd.Vector(
        [
            data[CONE_FRAME + 3, c],
            data[CONE_FRAME + 4, c],
            data[CONE_FRAME + 5, c],
        ]
    )
    second = vd.Vector(
        [
            data[CONE_FRAME + 6, c],
            data[CONE_FRAME + 7, c],
            data[CONE_FRAME + 8, c],
        ]
    )
    return normal, first, second


# ---- the sweep --------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cell_sweep(
    cells: Cells,
    nodes: Nodes,
    mix: Mix,
    color: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """One color's cells of the worlds still sweeping: a lane per corner. The cell's strain rate `B u + offset`
    sums over its corners by shuffles, each lane projects the same 6D De Saxce step and updates its own node."""
    t = vd.i32(gid[0])
    begin = vd.workgroup_uniform(cells.starts[color])
    end = vd.workgroup_uniform(cells.starts[color + 1])
    if end > begin:
        a = t & 7
        c = vd.min(begin + (t >> 3), end - 1)
        valid = begin + (t >> 3) < end and sweeping(mix, mix.cell_world[c])
        column = 8 * c + a
        n = cells.nodes[a, c]
        m = nodes.inverse_mass[n]
        u0 = nodes.u[n, 0]
        u1 = nodes.u[n, 1]
        u2 = nodes.u[n, 2]
        rows = vd.tensor.zeros(REAL, (18,))
        for j in vd.static(range(18)):
            rows = rows.at[j].set(cells.b8[j, column])
        first = vd.select(a == 0, REAL(1.0), REAL(0.0))
        g = first * vd.Vector(
            [
                cells.data[0, c],
                cells.data[1, c],
                cells.data[2, c],
                cells.data[3, c],
                cells.data[4, c],
                cells.data[5, c],
            ]
        )
        g = g + u0 * vd.Vector(
            [rows[0], rows[3], rows[6], rows[9], rows[12], rows[15]]
        )
        g = g + u1 * vd.Vector(
            [rows[1], rows[4], rows[7], rows[10], rows[13], rows[16]]
        )
        g = g + u2 * vd.Vector(
            [rows[2], rows[5], rows[8], rows[11], rows[14], rows[17]]
        )
        # Every load precedes the shuffles: corner 0 stores the cell's impulse while its other corners may not yet
        # have read it (the CPU runs each stretch between collectives lane by lane).
        slope = cells.data[6, c]
        rho = cells.data[7, c]
        old = vd.Vector(
            [
                cells.impulse[0, c],
                cells.impulse[1, c],
                cells.impulse[2, c],
                cells.impulse[3, c],
                cells.impulse[4, c],
                cells.impulse[5, c],
            ]
        )
        lane = vd.subgroup_lane()
        for level in vd.static(range(3)):
            other = lane ^ vd.u32(1 << level)
            g = g + vd.Vector(
                [
                    vd.subgroup_shuffle(g[0], other),
                    vd.subgroup_shuffle(g[1], other),
                    vd.subgroup_shuffle(g[2], other),
                    vd.subgroup_shuffle(g[3], other),
                    vd.subgroup_shuffle(g[4], other),
                    vd.subgroup_shuffle(g[5], other),
                ]
            )
        tangent = vd.sqrt(
            g[1] * g[1] + g[2] * g[2] + g[3] * g[3] + g[4] * g[4] + g[5] * g[5]
        )
        shifted = g + vd.Vector(
            [
                slope * tangent,
                g[0] * 0.0,
                g[0] * 0.0,
                g[0] * 0.0,
                g[0] * 0.0,
                g[0] * 0.0,
            ]
        )
        new = project_cone6(old - rho * shifted, slope)
        d = new - old
        push = vd.Vector([d[0] * 0.0, d[0] * 0.0, d[0] * 0.0])
        for r in vd.static(range(6)):
            push = push + d[r] * vd.Vector(
                [rows[3 * r], rows[3 * r + 1], rows[3 * r + 2]]
            )
        v0 = u0 + m * push[0]
        v1 = u1 + m * push[1]
        v2 = u2 + m * push[2]
        if valid:
            vd.scatter(nodes.u, (n, 0), v0)
            vd.scatter(nodes.u, (n, 1), v1)
            vd.scatter(nodes.u, (n, 2), v2)
            if a == 0:
                for q in vd.static(range(6)):
                    vd.scatter(cells.impulse, (q, c), new[q])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cone_sweep(
    cones: Cones,
    nodes: Nodes,
    systems: Systems,
    vertices: SurfaceVertices,
    mix: Mix,
    group: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """One group's cones of the worlds still sweeping: a lane per cell runs its cones in order, each one 3D De
    Saxce step (a Newton step on the normal for a bilateral one) at the systems' and the touched vertices'
    velocities from before the group."""
    run = cones.group_runs[group] + vd.i32(gid[0])
    if run < cones.group_runs[group + 1]:
        c = cones.runs[run]
        end = cones.runs[run + 1]
        if not sweeping(mix, mix.cone_world[c]):
            end = c
        while c < end:
            relative = vd.Vector(
                [
                    -cones.data[CONE_SURFACE + 0, c],
                    -cones.data[CONE_SURFACE + 1, c],
                    -cones.data[CONE_SURFACE + 2, c],
                ]
            )
            for a in vd.static(range(8)):
                n = cones.nodes[a, c]
                w = cones.pair[a, c]
                relative = relative + w * vd.Vector(
                    [nodes.u[n, 0], nodes.u[n, 1], nodes.u[n, 2]]
                )
            s = cones.system[c]
            if s >= 0:
                for d in vd.static(range(SYSTEM_DOFS)):
                    q = systems.qd[s, d]
                    relative = relative - q * vd.Vector(
                        [
                            cones.jacobian[3 * d, c],
                            cones.jacobian[3 * d + 1, c],
                            cones.jacobian[3 * d + 2, c],
                        ]
                    )
            for k in vd.static(range(3)):
                t = cones.vertex[k, c]
                if t >= 0:
                    relative = relative - cones.weight[k, c] * vd.Vector(
                        [vertices.u[t, 0], vertices.u[t, 1], vertices.u[t, 2]]
                    )
            normal, first, second = cone_frame(cones.data, c)
            gamma = vd.Vector(
                [
                    vd.dot(normal, relative) + cones.data[CONE_APPROACH, c],
                    vd.dot(first, relative),
                    vd.dot(second, relative),
                ]
            )
            current = vd.Vector(
                [cones.impulse[0, c], cones.impulse[1, c], cones.impulse[2, c]]
            )
            mu = cones.data[CONE_MU, c]
            rho = cones.data[CONE_RHO, c]
            zero = gamma[0] * 0.0
            solved = vd.Vector([zero, zero, zero])
            if cones.data[CONE_BILATERAL, c] > 0.5:
                solved = vd.Vector(
                    [
                        current[0]
                        - gamma[0] * cones.data[CONE_NORMAL_INVERSE, c],
                        zero,
                        zero,
                    ]
                )
            else:
                tangent = vd.sqrt(gamma[1] * gamma[1] + gamma[2] * gamma[2])
                shifted = vd.Vector(
                    [gamma[0] + mu * tangent, gamma[1], gamma[2]]
                )
                solved = project_cone3(current - rho * shifted, mu)
            step = solved - current
            world = step[0] * normal + step[1] * first + step[2] * second
            for a in vd.static(range(8)):
                n = cones.nodes[a, c]
                w = cones.pair[a, c]
                if w != 0.0:
                    m = nodes.inverse_mass[n] * w
                    vd.scatter(nodes.u, (n, 0), nodes.u[n, 0] + m * world[0])
                    vd.scatter(nodes.u, (n, 1), nodes.u[n, 1] + m * world[1])
                    vd.scatter(nodes.u, (n, 2), nodes.u[n, 2] + m * world[2])
            for k in vd.static(range(3)):
                vd.scatter(cones.impulse, (k, c), solved[k])
                vd.scatter(cones.delta, (k, c), world[k])
            c += 1


@vd.kernel(workgroup_size=(REDUCE_LANES, 1, 1))
def system_push(
    cones: Cones,
    systems: Systems,
    vertices: SurfaceVertices,
    mix: Mix,
    first_group: vd.i32,
    last_group: vd.i32,
    per_world: vd.i32,
    sweep: vd.i32,
    system_count: vd.i32,
    whole: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per system, world `s // per_world`'s while it sweeps: it takes the opposite of its cones' world
    impulses `delta` from the groups `first_group` to `last_group` (exclusive), `qd -= sum A^-1 J^T delta`; after
    the mix of the running chunk's sweep `sweep` only when it mixed (`mixed`). The lanes' sums over the cones in
    order reduce in a fixed tree. The workgroups past the `system_count` systems take a touched vertex per lane,
    its world's its cones', likewise: `u -= m sum w delta` over its entries in order, from zero when `whole` (a
    rebuild's, `delta` the whole impulses)."""
    s = vd.i32(group[0])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(REDUCE_LANES, SYSTEM_DOFS))
    responding = s < system_count
    live = sweeping(mix, vd.select(responding, s // per_world, -1)) and mixed(
        mix, sweep
    )
    begin = cones.group_cones[first_group]
    end = cones.group_cones[last_group]
    if not live:
        end = begin
    sums = vd.tensor.zeros(REAL, (SYSTEM_DOFS,))
    c = begin + lane
    while c < end:
        if cones.system[c] == s:
            world = vd.Vector(
                [cones.delta[0, c], cones.delta[1, c], cones.delta[2, c]]
            )
            for d in vd.static(range(SYSTEM_DOFS)):
                sums = sums.at[d].set(
                    sums[d]
                    + cones.gain[3 * d, c] * world[0]
                    + cones.gain[3 * d + 1, c] * world[1]
                    + cones.gain[3 * d + 2, c] * world[2]
                )
        c += REDUCE_LANES
    for d in vd.static(range(SYSTEM_DOFS)):
        partial[lane, d] = sums[d]
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = (REDUCE_LANES // 2) >> level
        if lane < width:
            for d in vd.static(range(SYSTEM_DOFS)):
                partial[lane, d] = partial[lane, d] + partial[lane + width, d]
        vd.workgroup_barrier()
    if lane == 0 and live:
        for d in vd.static(range(SYSTEM_DOFS)):
            vd.scatter(systems.qd, (s, d), systems.qd[s, d] - partial[0, d])
    t = (s - system_count) * REDUCE_LANES + lane
    if not responding and t < vd.i32(vertices.count[0]):
        first = vertices.ranges[t, 0]
        last = vertices.ranges[t, 1]
        w = mix.cone_world[vd.i32(vertices.entries[first] // 3)]
        if sweeping(mix, w) and mixed(mix, sweep):
            low = cones.group_cones[first_group]
            high = cones.group_cones[last_group]
            m = vertices.inverse_mass[t]
            u = vd.Vector(
                [vertices.u[t, 0], vertices.u[t, 1], vertices.u[t, 2]]
            )
            if whole != 0:
                u = u * 0.0
            for e in range(first, last):
                entry = vd.i32(vertices.entries[e])
                c = entry // 3
                if c >= low and c < high:
                    u = u - (m * cones.weight[entry % 3, c]) * vd.Vector(
                        [
                            cones.delta[0, c],
                            cones.delta[1, c],
                            cones.delta[2, c],
                        ]
                    )
            for k in vd.static(range(3)):
                vd.scatter(vertices.u, (t, k), u[k])


# ---- the residual and the mix ----------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def save_velocities(
    nodes: Nodes,
    mix: Mix,
    count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = vd.i32(gid[0])
    if i < count:
        if sweeping(mix, mix.node_world[i]):
            for k in vd.static(range(3)):
                nodes.before[i, k] = nodes.u[i, k]


@vd.kernel(workgroup_size=(RESIDUAL_LANES, 1, 1))
def sweep_residual(
    nodes: Nodes,
    mix: Mix,
    sweep: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per world still sweeping: the running chunk's sweep `sweep`'s mass-weighted RMS change of its
    nodes' velocities over `|g| h`, 0 for a world without mass."""
    w = vd.i32(group[0])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(RESIDUAL_LANES, 2))
    live = sweeping(mix, w)
    total = mix.settings[SET_SCALE] * 0.0
    mass = total
    i = mix.starts[w, NODE_START] + lane
    end = mix.starts[w + 1, NODE_START]
    if not live:
        end = i
    while i < end:
        d0 = nodes.u[i, 0] - nodes.before[i, 0]
        d1 = nodes.u[i, 1] - nodes.before[i, 1]
        d2 = nodes.u[i, 2] - nodes.before[i, 2]
        total = total + nodes.mass[i] * (d0 * d0 + d1 * d1 + d2 * d2)
        mass = mass + nodes.mass[i]
        i += RESIDUAL_LANES
    partial[lane, 0] = total
    partial[lane, 1] = mass
    vd.workgroup_barrier()
    for level in vd.static(range(RESIDUAL_LEVELS)):
        width = (RESIDUAL_LANES // 2) >> level
        if lane < width:
            for e in vd.static(range(2)):
                partial[lane, e] = partial[lane, e] + partial[lane + width, e]
        vd.workgroup_barrier()
    if lane == 0 and live:
        residual = partial[0, 0] * 0.0
        if partial[0, 1] > 0.0:
            residual = (
                vd.sqrt(partial[0, 0] / partial[0, 1]) / mix.settings[SET_SCALE]
            )
        vd.scatter(mix.history, (mix.done[0] + sweep, w), residual)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def converge(
    mix: Mix,
    grids: SweepGrids,
    sweep: vd.i32,
    worlds: vd.i32,
    cap: vd.i32,
    chunk: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """One workgroup after the running chunk's sweep `sweep` and its mix: a world still sweeping has taken it, and
    stops once its residual is below the tolerance after its least sweeps, or at `cap` sweeps; once none sweeps,
    the sweeps' launches dispatch nothing. After the chunk's last sweep (`chunk` its sweeps, else 0) the chunk's
    sweeps are done."""
    lane = vd.i32(local[0])
    alive = vd.workgroup_storage(vd.i32, shape=(LANES,))
    done = mix.done[0]
    taken = done + sweep + 1
    least = vd.i32(mix.settings[SET_LEAST] + 0.5)
    count = vd.i32(0)
    w = lane
    while w < worlds:
        if mix.running[w] != 0:
            vd.scatter(mix.sweeps, w, taken)
            converged = (
                taken >= least
                and mix.history[done + sweep, w] < mix.settings[SET_TOLERANCE]
            )
            if converged or taken >= cap:
                vd.scatter(mix.running, w, 0)
            else:
                count += 1
        w += LANES
    alive[lane] = count
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = (LANES // 2) >> level
        if lane < width:
            alive[lane] = alive[lane] + alive[lane + width]
        vd.workgroup_barrier()
    if lane == 0 and chunk > 0:
        vd.scatter(mix.done, 0, done + chunk)
    if lane == 0 and alive[0] == 0:
        for k in vd.static(range(3)):
            vd.scatter(grids.corners, k, vd.u32(0))
            vd.scatter(grids.runs, k, vd.u32(0))
            vd.scatter(grids.pushes, k, vd.u32(0))
            vd.scatter(grids.worlds, k, vd.u32(0))
            vd.scatter(grids.dots, k, vd.u32(0))
            vd.scatter(grids.entries, k, vd.u32(0))
            vd.scatter(grids.nodes, k, vd.u32(0))
            vd.scatter(grids.blend, k, vd.u32(0))


@vd.func
def groups_of(lanes, per):
    return vd.u32((lanes + per - 1) // per)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def sweep_grids(
    cells: Cells,
    cones: Cones,
    vertices: SurfaceVertices,
    mix: Mix,
    grids: SweepGrids,
    counts: vd.TensorView[vd.u32, (2,), vd.read],
    worlds: vd.i32,
    systems: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """One workgroup before the sweeps: every world sweeps and has taken none, and the sweeps' launches cover the
    live counts (`SweepGrids`), the nodes those of the active blocks (`GridBlocks.counts`), the pushes the systems
    and then the touched vertices (`system_push`)."""
    lane = vd.i32(local[0])
    if lane == 0:
        vd.scatter(mix.done, 0, 0)
    w = lane
    while w < worlds:
        vd.scatter(mix.running, w, 1)
        vd.scatter(mix.sweeps, w, 0)
        w += LANES
    if lane == 0:
        widest = vd.i32(0)
        runs = vd.i32(0)
        for k in vd.static(range(COLORS)):
            widest = vd.max(widest, cells.starts[k + 1] - cells.starts[k])
            runs = vd.max(runs, cones.group_runs[k + 1] - cones.group_runs[k])
        live_cells = cells.starts[COLORS]
        live_cones = cones.group_cones[COLORS]
        node_count = vd.i32(counts[1]) * BLOCK_NODES
        entries = vd.max(node_count, 6 * live_cells + 3 * live_cones)
        one = vd.u32(1)
        for k in vd.static(range(1, 3)):
            vd.scatter(grids.corners, k, one)
            vd.scatter(grids.runs, k, one)
            vd.scatter(grids.pushes, k, one)
            vd.scatter(grids.worlds, k, one)
            vd.scatter(grids.entries, k, one)
            vd.scatter(grids.nodes, k, one)
            vd.scatter(grids.blend, k, one)
        vd.scatter(grids.corners, 0, groups_of(8 * widest, LANES))
        vd.scatter(grids.runs, 0, groups_of(runs, LANES))
        vd.scatter(
            grids.pushes,
            0,
            vd.u32(systems)
            + groups_of(vd.i32(vertices.count[0]), REDUCE_LANES),
        )
        vd.scatter(grids.worlds, 0, vd.u32(worlds))
        vd.scatter(grids.dots, 0, vd.u32(DOT_GROUPS))
        vd.scatter(grids.dots, 1, vd.u32(worlds))
        vd.scatter(grids.dots, 2, one)
        vd.scatter(grids.entries, 0, groups_of(entries, LANES))
        vd.scatter(
            grids.nodes, 0, groups_of(vd.max(node_count, systems), LANES)
        )
        vd.scatter(grids.blend, 0, groups_of(live_cells + live_cones, LANES))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def snapshot(
    cells: Cells,
    cones: Cones,
    nodes: Nodes,
    mix: Mix,
    result: vd.i32,
    slot: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    node_count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Of the worlds still sweeping, the `t`th live entry of the impulse vector into slot `slot` of the ring `x`
    of the sweeps' starts (`result` 0) or `g` of their results (1) (`live_entry`): the cells' 6 rows of
    `cell_capacity`, then the cones' 3 rows of `cone_capacity`; and the first `node_count` nodes' velocities where
    the sweep starts (`save_velocities`)."""
    t = vd.i32(gid[0])
    if t < node_count:
        if sweeping(mix, mix.node_world[t]):
            for k in vd.static(range(3)):
                nodes.before[t, k] = nodes.u[t, k]
    live_cells = cells.starts[COLORS]
    live_cones = cones.group_cones[COLORS]
    if t < 6 * live_cells + 3 * live_cones:
        i = live_entry(t, live_cells, live_cones, cell_capacity, cone_capacity)
        value = mix.settings[SET_SCALE] * 0.0
        live = False
        if t < 6 * live_cells:
            c = i % cell_capacity
            live = sweeping(mix, mix.cell_world[c])
            value = cells.impulse[i // cell_capacity, c]
        else:
            j = i - 6 * cell_capacity
            c = j % cone_capacity
            live = sweeping(mix, mix.cone_world[c])
            value = cones.impulse[j // cone_capacity, c]
        if live:
            if result == 0:
                vd.scatter(mix.x, (slot, i), value)
            else:
                vd.scatter(mix.g, (slot, i), value)


@vd.func
def ring_slot(mix: Mix, order: vd.i32, count: vd.i32, newest: vd.i32):
    """The slot of the `order`th oldest of the ring's `count` entries, `newest` the last one's."""
    ring = vd.i32(mix.settings[SET_RING] + 0.5)
    return (newest - (count - 1) + order + 2 * ring) % ring


@vd.func
def difference(
    mix: Mix, order: vd.i32, count: vd.i32, newest: vd.i32, i: vd.i32
):
    """`f[order + 1] - f[order]` at entry `i`, `f = g - x` the sweeps' changes."""
    later = ring_slot(mix, order + 1, count, newest)
    earlier = ring_slot(mix, order, count, newest)
    return (mix.g[later, i] - mix.x[later, i]) - (
        mix.g[earlier, i] - mix.x[earlier, i]
    )


@vd.func
def live_entry(
    t: vd.i32,
    cells: vd.i32,
    cones: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
):
    """The impulse vector's index of its `t`th live entry: the cells' 6 rows of `cells`, then the cones' 3 of
    `cones`, at their rows' capacities."""
    i = (
        6 * cell_capacity
        + (t - 6 * cells) // vd.max(cones, 1) * cone_capacity
        + (t - 6 * cells) % vd.max(cones, 1)
    )
    if t < 6 * cells:
        i = t // cells * cell_capacity + t % cells
    return i


@vd.func
def world_counts(mix: Mix, w: vd.i32):
    """World `w`'s live cells and cones."""
    cells = vd.i32(0)
    cones = vd.i32(0)
    for k in vd.static(range(COLORS)):
        cells += mix.starts[w + 1, k] - mix.starts[w, k]
        cones += mix.starts[w + 1, COLORS + k] - mix.starts[w, COLORS + k]
    return cells, cones


@vd.func
def world_entry(
    mix: Mix,
    w: vd.i32,
    t: vd.i32,
    cells: vd.i32,
    cones: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
):
    """The impulse vector's index of world `w`'s `t`th entry, of its `cells` cells' 6 rows, then its `cones`
    cones' 3, each row through the world's runs color by color; for a pool of one world, `live_entry`'s."""
    row = t // vd.max(cells, 1)
    rank = t % vd.max(cells, 1)
    base = row * cell_capacity
    first = 0
    if t >= 6 * cells:
        row = (t - 6 * cells) // vd.max(cones, 1)
        rank = (t - 6 * cells) % vd.max(cones, 1)
        base = 6 * cell_capacity + row * cone_capacity
        first = COLORS
    index = rank
    found = vd.i32(0)
    for k in vd.static(range(COLORS)):
        begin = mix.starts[w, first + k]
        run = mix.starts[w + 1, first + k] - begin
        if found == 0:
            if rank < run:
                index = begin + rank
                found = 1
            else:
                rank -= run
    return base + index


@vd.kernel(workgroup_size=(REDUCE_LANES, 1, 1))
def anderson_dots(
    mix: Mix,
    sweep: vd.i32,
    newest: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """Per world (the grid's second axis), `DOT_GROUPS` workgroups each sum their stride of its live entries into
    its normal equations' partials: `DF^T DF` (j, k), then `DF^T f` (j), over the ring's sweeps after the running
    chunk's sweep `sweep`; entries past the differences are zero. A world's sums read its entries alone in their
    order, so it mixes as it would alone."""
    g = vd.i32(group[0])
    w = vd.i32(group[1])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(REDUCE_LANES, NORMAL_ENTRIES))
    count = ring_count(mix, sweep)
    m = count - 1
    live_cells, live_cones = world_counts(mix, w)
    length = 6 * live_cells + 3 * live_cones
    if not sweeping(mix, w):
        length = 0
    zero = mix.settings[SET_SCALE] * 0.0
    sums = vd.tensor.zeros(REAL, (NORMAL_ENTRIES,))
    t = g * REDUCE_LANES + lane
    while t < length:
        i = world_entry(
            mix, w, t, live_cells, live_cones, cell_capacity, cone_capacity
        )
        f = mix.g[newest, i] - mix.x[newest, i]
        d = vd.tensor.zeros(REAL, (ANDERSON_CAP,))
        for j in vd.static(range(ANDERSON_CAP)):
            if j < m:
                d = d.at[j].set(difference(mix, j, count, newest, i))
        for j in vd.static(range(ANDERSON_CAP)):
            for k in vd.static(range(ANDERSON_CAP)):
                sums = sums.at[j * ANDERSON_CAP + k].set(
                    sums[j * ANDERSON_CAP + k] + d[j] * d[k]
                )
            sums = sums.at[ANDERSON_CAP * ANDERSON_CAP + j].set(
                sums[ANDERSON_CAP * ANDERSON_CAP + j] + d[j] * f
            )
        t += DOT_GROUPS * REDUCE_LANES
    for e in vd.static(range(NORMAL_ENTRIES)):
        partial[lane, e] = sums[e] + zero
    vd.workgroup_barrier()
    for level in vd.static(range(REDUCE_LEVELS)):
        width = (REDUCE_LANES // 2) >> level
        if lane < width:
            for e in range(NORMAL_ENTRIES):
                partial[lane, e] = partial[lane, e] + partial[lane + width, e]
        vd.workgroup_barrier()
    e = lane
    while e < NORMAL_ENTRIES:
        vd.scatter(mix.partials, (w * DOT_GROUPS + g, e), partial[0, e])
        e += REDUCE_LANES


@vd.kernel(workgroup_size=(2 * REDUCE_LANES, 1, 1))
def anderson_solve(
    mix: Mix,
    sweep: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per world: a lane per entry of its normal equations adds its workgroups' partials in their
    order; then lane 0 solves the damped equations (`mixed_mpm.anderson_weights`) by Cholesky; the rows past the
    ring's differences hold the identity."""
    w = vd.i32(group[0])
    lane = vd.i32(local[0])
    count = ring_count(mix, sweep)
    normal = vd.workgroup_storage(REAL, shape=(NORMAL_ENTRIES,))
    if lane < NORMAL_ENTRIES:
        total = mix.settings[SET_SCALE] * 0.0
        for g in range(DOT_GROUPS):
            total = total + mix.partials[w * DOT_GROUPS + g, lane]
        normal[lane] = total
    vd.workgroup_barrier()
    if lane == 0:
        depth = ANDERSON_CAP
        m = count - 1
        zero = normal[0] * 0.0
        largest = zero
        for j in vd.static(range(ANDERSON_CAP)):
            if j < m:
                largest = vd.max(largest, normal[j * depth + j])
        damping = mix.settings[SET_REGULARIZATION] * vd.max(largest, TINY)
        factor = vd.tensor.zeros(REAL, (ANDERSON_CAP * ANDERSON_CAP,))
        for j in vd.static(range(ANDERSON_CAP)):
            for k in vd.static(range(ANDERSON_CAP)):
                value = vd.select(max(j, k) < m, normal[j * depth + k], zero)
                if j == k:
                    value = value + vd.select(j < m, damping, REAL(1.0))
                factor = factor.at[j * ANDERSON_CAP + k].set(value)
        for j in vd.static(range(ANDERSON_CAP)):
            pivot = factor[j * ANDERSON_CAP + j]
            for p in vd.static(range(j)):
                pivot = (
                    pivot
                    - factor[j * ANDERSON_CAP + p]
                    * factor[j * ANDERSON_CAP + p]
                )
            pivot = vd.sqrt(vd.max(pivot, TINY))
            factor = factor.at[j * ANDERSON_CAP + j].set(pivot)
            for i in vd.static(range(j + 1, ANDERSON_CAP)):
                value = factor[i * ANDERSON_CAP + j]
                for p in vd.static(range(j)):
                    value = (
                        value
                        - factor[i * ANDERSON_CAP + p]
                        * factor[j * ANDERSON_CAP + p]
                    )
                factor = factor.at[i * ANDERSON_CAP + j].set(value / pivot)
        y = vd.tensor.zeros(REAL, (ANDERSON_CAP,))
        for j in vd.static(range(ANDERSON_CAP)):
            value = vd.select(j < m, normal[depth * depth + j], zero)
            for p in vd.static(range(j)):
                value = value - factor[j * ANDERSON_CAP + p] * y[p]
            y = y.at[j].set(value / factor[j * ANDERSON_CAP + j])
        for jj in vd.static(range(ANDERSON_CAP)):
            value = y[ANDERSON_CAP - 1 - jj]
            for p in vd.static(range(ANDERSON_CAP - jj, ANDERSON_CAP)):
                value = (
                    value
                    - factor[p * ANDERSON_CAP + ANDERSON_CAP - 1 - jj] * y[p]
                )
            y = y.at[ANDERSON_CAP - 1 - jj].set(
                value / factor[(ANDERSON_CAP - 1 - jj) * (ANDERSON_CAP + 1)]
            )
        for j in vd.static(range(ANDERSON_CAP)):
            vd.scatter(
                mix.weights,
                (w * ANDERSON_CAP + j,),
                vd.select(j < m, y[j], zero),
            )


@vd.func
def mixed_entry(mix: Mix, count: vd.i32, newest: vd.i32, i: vd.i32, w: vd.i32):
    """`g[newest] - DG w` at entry `i` of world `w`."""
    value = mix.g[newest, i]
    for j in vd.static(range(ANDERSON_CAP)):
        if j < count - 1:
            later = ring_slot(mix, j + 1, count, newest)
            earlier = ring_slot(mix, j, count, newest)
            value = value - mix.weights[w * ANDERSON_CAP + j] * (
                mix.g[later, i] - mix.g[earlier, i]
            )
    return value


@vd.kernel(workgroup_size=(LANES, 1, 1))
def anderson_blend(
    cells: Cells,
    cones: Cones,
    mix: Mix,
    sweep: vd.i32,
    newest: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A lane per live cell, then per live cone, of the worlds still sweeping, after the running chunk's sweep
    `sweep` when it mixes: the mix projected back onto its cone, and a cone's whole impulse in world axes in `delta`
    for the rebuild."""
    t = vd.i32(gid[0])
    count = ring_count(mix, sweep)
    blends = mixed(mix, sweep)
    c = t - cells.starts[COLORS]
    if t < cells.starts[COLORS]:
        w = mix.cell_world[t]
        r = vd.Vector(
            [
                mixed_entry(mix, count, newest, 0 * cell_capacity + t, w),
                mixed_entry(mix, count, newest, 1 * cell_capacity + t, w),
                mixed_entry(mix, count, newest, 2 * cell_capacity + t, w),
                mixed_entry(mix, count, newest, 3 * cell_capacity + t, w),
                mixed_entry(mix, count, newest, 4 * cell_capacity + t, w),
                mixed_entry(mix, count, newest, 5 * cell_capacity + t, w),
            ]
        )
        projected = project_cone6(r, cells.data[6, t])
        if blends and sweeping(mix, w):
            for q in vd.static(range(6)):
                cells.impulse[q, t] = projected[q]
    elif c < cones.group_cones[COLORS]:
        base = 6 * cell_capacity
        w = mix.cone_world[c]
        r = vd.Vector(
            [
                mixed_entry(mix, count, newest, base + c, w),
                mixed_entry(mix, count, newest, base + cone_capacity + c, w),
                mixed_entry(
                    mix, count, newest, base + 2 * cone_capacity + c, w
                ),
            ]
        )
        projected = project_cone3(r, cones.data[CONE_MU, c])
        if cones.data[CONE_BILATERAL, c] > 0.5:
            projected = vd.Vector([r[0], r[0] * 0.0, r[0] * 0.0])
        normal, first, second = cone_frame(cones.data, c)
        world = (
            projected[0] * normal + projected[1] * first + projected[2] * second
        )
        if blends and sweeping(mix, w):
            for k in vd.static(range(3)):
                vd.scatter(cones.impulse, (k, c), projected[k])
                vd.scatter(cones.delta, (k, c), world[k])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def rebuild(
    cells: Cells,
    nodes: Nodes,
    cones: Cones,
    systems: Systems,
    mix: Mix,
    node_count: vd.i32,
    system_count: vd.i32,
    per_world: vd.i32,
    sweep: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A lane per node of a world still sweeping: its velocity rebuilt from the impulses of the live cells it is a
    corner of, then of their cones' world impulses `delta`, `u = free + M^-1 (B^T impulse + sum pair delta)`; and
    each system's velocity (world `s // per_world`'s) reset to its free one, which `system_push` then moves by its
    cones'. After the running chunk's sweep `sweep` only when it mixed (`mixed`)."""
    i = vd.i32(gid[0])
    rebuilds = mixed(mix, sweep)
    node = mix.node_world[vd.min(i, node_count - 1)]
    if rebuilds and i < node_count and sweeping(mix, node):
        m = nodes.inverse_mass[i]
        u = vd.Vector([nodes.free[i, 0], nodes.free[i, 1], nodes.free[i, 2]])
        for a in vd.static(range(8)):
            c = nodes.corners[a, i]
            if c >= 0:
                column = 8 * c + a
                total = u * 0.0
                for r in vd.static(range(6)):
                    total = total + cells.impulse[r, c] * vd.Vector(
                        [
                            cells.b8[3 * r, column],
                            cells.b8[3 * r + 1, column],
                            cells.b8[3 * r + 2, column],
                        ]
                    )
                u = u + m * total
        for a in vd.static(range(8)):
            c = nodes.corners[a, i]
            if c >= 0:
                run = cells.run[c]
                if run >= 0:
                    k = cones.runs[run]
                    end = cones.runs[run + 1]
                    while k < end:
                        w = cones.pair[a, k]
                        if w != 0.0:
                            u = u + (m * w) * vd.Vector(
                                [
                                    cones.delta[0, k],
                                    cones.delta[1, k],
                                    cones.delta[2, k],
                                ]
                            )
                        k += 1
        for s in vd.static(range(3)):
            nodes.u[i, s] = u[s]
    if rebuilds and i < system_count and sweeping(mix, i // per_world):
        for d in vd.static(range(SYSTEM_DOFS)):
            vd.scatter(systems.qd, (i, d), systems.free[i, d])


# ---- the Module -------------------------------------------------------------------------------------------------------


class MixedSolveStart(vd.Module):
    """The solve's start of `worlds` worlds: every world sweeps, the sweeps' launches take their counts from the
    live cells, cones and nodes (`sweep_grids`), and the velocities are rebuilt from the warm impulses. `systems`
    systems of `dofs` dofs at most respond, each world's a slab of `systems // worlds`."""

    def __init__(
        self,
        real,
        dofs: int,
        node_capacity: int,
        groups: int,
        systems: int,
        worlds: int = 1,
    ) -> None:
        super().__init__()
        self.systems = systems
        self.specializations = {REAL: real, SYSTEM_DOFS: dofs}
        self.node_count = np.int32(node_capacity)
        self.system_count = np.int32(systems)
        self.world_count = np.int32(worlds)
        self.per_world = np.int32(max(systems // max(worlds, 1), 1))
        self.all_groups = (np.int32(0), np.int32(groups))
        self.always = np.int32(-1)
        self.whole = np.int32(1)

    def forward(
        self,
        cells: Cells,
        nodes: Nodes,
        cones: Cones,
        systems: Systems,
        vertices: SurfaceVertices,
        mix: Mix,
        grids: SweepGrids,
        counts: vd.TensorView[vd.u32, (2,), vd.read],
    ) -> None:
        sweep_grids(
            cells,
            cones,
            vertices,
            mix,
            grids,
            counts,
            self.world_count,
            self.system_count,
            grid=(1, 1, 1),
            specializations=self.specializations,
        )
        rebuild(
            cells,
            nodes,
            cones,
            systems,
            mix,
            self.node_count,
            self.system_count,
            self.per_world,
            self.always,
            grid=grids.nodes,
            specializations=self.specializations,
        )
        first, last = self.all_groups
        system_push(
            cones,
            systems,
            vertices,
            mix,
            first,
            last,
            self.per_world,
            self.always,
            self.system_count,
            self.whole,
            grid=grids.pushes,
            specializations=self.specializations,
        )


class MixedSweeps(vd.Module):
    """A chunk of `chunk` sweeps of the solve of `worlds` worlds (`MixedSolveStart`), each mixed with the `depth`
    sweeps before it (0 for plain sweeps), of at most `cap` sweeps in all; the host runs the chunk until the cap.
    A chunk starts at a multiple of the ring's `depth + 1` slots (`Mix.done`). A world stops after the sweep whose
    residual falls below the tolerance after its least sweeps (`converge`), as it would alone, and the launches
    dispatch nothing once every world stopped."""

    def __init__(
        self,
        real,
        dofs: int,
        depth: int,
        chunk: int,
        cap: int,
        cell_capacity: int,
        cone_capacity: int,
        node_capacity: int,
        groups: int,
        systems: int,
        worlds: int = 1,
    ) -> None:
        super().__init__()
        if chunk % (depth + 1):
            raise ValueError(
                f"a chunk of {chunk} sweeps does not hold whole rings of {depth + 1}"
            )
        self.depth = depth
        self.systems = systems
        self.specializations = {REAL: real, SYSTEM_DOFS: dofs}
        # Module.forward() is interpreted without most builtins, so the launches' scalars are laid out here.
        self.cell_count = np.int32(cell_capacity)
        self.cone_count = np.int32(cone_capacity)
        self.node_count = np.int32(node_capacity)
        self.no_nodes = np.int32(0)
        self.starts_ring = np.int32(0)
        self.results_ring = np.int32(1)
        self.system_count = np.int32(systems)
        self.world_count = np.int32(worlds)
        self.cap = np.int32(cap)
        self.per_world = np.int32(max(systems // max(worlds, 1), 1))
        self.always = np.int32(-1)
        self.part = np.int32(0)
        self.whole = np.int32(1)
        self.colors = tuple(np.int32(c) for c in range(COLORS))
        self.cone_groups = tuple(
            (np.int32(g), np.int32(g + 1)) for g in range(groups)
        )
        self.all_groups = (np.int32(0), np.int32(groups))
        ring = depth + 1
        # Per sweep: its index in the chunk, its ring slot, and its sweeps if it ends the chunk (else 0).
        self.plan = tuple(
            (
                np.int32(k),
                np.int32(k % ring),
                np.int32(chunk if k + 1 == chunk else 0),
            )
            for k in range(chunk)
        )

    def forward(
        self,
        cells: Cells,
        nodes: Nodes,
        cones: Cones,
        motion: Systems,
        vertices: SurfaceVertices,
        mix: Mix,
        grids: SweepGrids,
    ) -> None:
        for k, slot, ends in self.plan:
            if self.depth:
                snapshot(
                    cells,
                    cones,
                    nodes,
                    mix,
                    self.starts_ring,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    self.node_count,
                    grid=grids.entries,
                    specializations=self.specializations,
                )
            else:
                save_velocities(
                    nodes,
                    mix,
                    self.node_count,
                    grid=grids.nodes,
                    specializations=self.specializations,
                )
            for color in self.colors:
                cell_sweep(
                    cells,
                    nodes,
                    mix,
                    color,
                    grid=grids.corners,
                    specializations=self.specializations,
                )
            for begin, end in self.cone_groups:
                cone_sweep(
                    cones,
                    nodes,
                    motion,
                    vertices,
                    mix,
                    begin,
                    grid=grids.runs,
                    specializations=self.specializations,
                )
                system_push(
                    cones,
                    motion,
                    vertices,
                    mix,
                    begin,
                    end,
                    self.per_world,
                    self.always,
                    self.system_count,
                    self.part,
                    grid=grids.pushes,
                    specializations=self.specializations,
                )
            sweep_residual(
                nodes,
                mix,
                k,
                grid=grids.worlds,
                specializations=self.specializations,
            )
            if self.depth:
                snapshot(
                    cells,
                    cones,
                    nodes,
                    mix,
                    self.results_ring,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    self.no_nodes,
                    grid=grids.entries,
                    specializations=self.specializations,
                )
                anderson_dots(
                    mix,
                    k,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    grid=grids.dots,
                    specializations=self.specializations,
                )
                anderson_solve(
                    mix,
                    k,
                    grid=grids.worlds,
                    specializations=self.specializations,
                )
                anderson_blend(
                    cells,
                    cones,
                    mix,
                    k,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    grid=grids.blend,
                    specializations=self.specializations,
                )
                rebuild(
                    cells,
                    nodes,
                    cones,
                    motion,
                    mix,
                    self.node_count,
                    self.system_count,
                    self.per_world,
                    k,
                    grid=grids.nodes,
                    specializations=self.specializations,
                )
                first, last = self.all_groups
                system_push(
                    cones,
                    motion,
                    vertices,
                    mix,
                    first,
                    last,
                    self.per_world,
                    k,
                    self.system_count,
                    self.whole,
                    grid=grids.pushes,
                    specializations=self.specializations,
                )
            converge(
                mix,
                grids,
                k,
                self.world_count,
                self.cap,
                ends,
                grid=(1, 1, 1),
                specializations=self.specializations,
            )
