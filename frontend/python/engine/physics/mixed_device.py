"""Mixed MPM's sweeps on the device (design.md, Continuum, Mixed MPM): the Gauss-Seidel sweeps and Anderson mixes of
the NumPy reference (`mixed_mpm.py`) as one VernonDSL Module, over the cells and cones `mixed_step.py` assembles.

A sweep is a dispatch per cell color, then per cone group a dispatch of its cells' cones and one of the systems'
pushes. A cell's 8 corners take 8 lanes, which sum its strain rate by subgroup shuffles and each update their own
node. A cone group is a parity of cells, or a bilateral shape's nodes: one lane runs a cell's cones in order, as the
reference's batches of one rank after another. The Anderson mix keeps its sweeps' impulses in two rings of vectors
(the cells' 6 rows of capacity, then the cones' 3), solves its least squares from their differences' normal
equations in one lane, and rebuilds the velocities from the projected mix, a lane per node gathering the impulses
of the live cells it is a corner of and of their cones.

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

# The settings: total node mass, the residual's scale `|g| h`, Anderson's regularization and its ring's slots.
SET_TOTAL_MASS = 0
SET_SCALE = 1
SET_REGULARIZATION = 2
SET_RING = 3
SETTINGS = 4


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
    change per world impulse along i, `A^-1 J^T`). `impulse` is in the cone's frame, `delta` the last change (or, in
    a rebuild, the whole impulse) in world axes. `runs` start each cell's cones, `group_runs` each group's runs and
    `group_cones` each group's cones."""

    nodes: vd.TensorView[vd.i32, (8, vd.dyn), vd.read_write]
    pair: vd.TensorView[REAL, (8, vd.dyn), vd.read_write]
    data: vd.TensorView[REAL, (CONE_FIELDS, vd.dyn), vd.read_write]
    system: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    jacobian: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    gain: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    impulse: vd.TensorView[REAL, (3, vd.dyn), vd.read_write]
    delta: vd.TensorView[REAL, (3, vd.dyn), vd.read_write]
    runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    group_runs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    group_cones: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.params
class Systems:
    """Each system's velocity and its velocity without impulses."""

    qd: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    free: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]


@vd.params
class Mix:
    """Anderson's rings of the sweeps' starting impulses `x` and resulting impulses `g` by slot, its normal
    equations' partial sums by workgroup (`ANDERSON_CAP` squared entries, then the right-hand side) and weights,
    the residual of each sweep, the settings, and the sweeps done before the running chunk."""

    x: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    g: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]
    partials: vd.TensorView[REAL, (DOT_GROUPS, NORMAL_ENTRIES), vd.read_write]
    weights: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    history: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read]
    done: vd.TensorView[vd.i32, (1,), vd.read]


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
    color: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """One color's cells: a lane per corner. The cell's strain rate `B u + offset` sums over its corners by
    shuffles, each lane projects the same 6D De Saxce step and updates its own node."""
    t = vd.i32(gid[0])
    begin = vd.workgroup_uniform(cells.starts[color])
    end = vd.workgroup_uniform(cells.starts[color + 1])
    if end > begin:
        a = t & 7
        c = vd.min(begin + (t >> 3), end - 1)
        valid = begin + (t >> 3) < end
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
    group: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """One group's cones: a lane per cell runs its cones in order, each one 3D De Saxce step (a Newton step on the
    normal for a bilateral one) at the systems' velocities from before the group."""
    run = cones.group_runs[group] + vd.i32(gid[0])
    if run < cones.group_runs[group + 1]:
        c = cones.runs[run]
        end = cones.runs[run + 1]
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
    first_group: vd.i32,
    last_group: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per system: it takes the opposite of its cones' world impulses `delta` from the groups
    `first_group` to `last_group` (exclusive), `qd -= sum A^-1 J^T delta`. The lanes' sums over the cones in order
    reduce in a fixed tree."""
    s = vd.i32(group[0])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(REDUCE_LANES, SYSTEM_DOFS))
    begin = cones.group_cones[first_group]
    end = cones.group_cones[last_group]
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
    if lane == 0:
        for d in vd.static(range(SYSTEM_DOFS)):
            vd.scatter(systems.qd, (s, d), systems.qd[s, d] - partial[0, d])


# ---- the residual and the mix ----------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def save_velocities(
    nodes: Nodes,
    count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = vd.i32(gid[0])
    if i < count:
        for k in vd.static(range(3)):
            nodes.before[i, k] = nodes.u[i, k]


@vd.kernel(workgroup_size=(RESIDUAL_LANES, 1, 1))
def sweep_residual(
    nodes: Nodes,
    mix: Mix,
    counts: vd.TensorView[vd.u32, (2,), vd.read],
    sweep: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The sweep's mass-weighted RMS change of the active nodes' velocities (`GridBlocks.counts`) over `|g| h`, in
    one workgroup; `sweep` counts from the running chunk's first."""
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(RESIDUAL_LANES,))
    total = mix.settings[SET_TOTAL_MASS] * 0.0
    count = vd.i32(counts[1]) * BLOCK_NODES
    i = lane
    while i < count:
        d0 = nodes.u[i, 0] - nodes.before[i, 0]
        d1 = nodes.u[i, 1] - nodes.before[i, 1]
        d2 = nodes.u[i, 2] - nodes.before[i, 2]
        total = total + nodes.mass[i] * (d0 * d0 + d1 * d1 + d2 * d2)
        i += RESIDUAL_LANES
    partial[lane] = total
    vd.workgroup_barrier()
    for level in vd.static(range(RESIDUAL_LEVELS)):
        width = (RESIDUAL_LANES // 2) >> level
        if lane < width:
            partial[lane] = partial[lane] + partial[lane + width]
        vd.workgroup_barrier()
    if lane == 0:
        vd.scatter(
            mix.history,
            (mix.done[0] + sweep,),
            vd.sqrt(partial[0] / mix.settings[SET_TOTAL_MASS])
            / mix.settings[SET_SCALE],
        )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def snapshot(
    cells: Cells,
    cones: Cones,
    nodes: Nodes,
    ring: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    slot: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    node_count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The `t`th live entry of the impulse vector into the ring's `slot` (`live_entry`): the cells' 6 rows of
    `cell_capacity`, then the cones' 3 rows of `cone_capacity`; and the first `node_count` nodes' velocities where
    the sweep starts (`save_velocities`)."""
    t = vd.i32(gid[0])
    if t < node_count:
        for k in vd.static(range(3)):
            nodes.before[t, k] = nodes.u[t, k]
    live_cells = cells.starts[COLORS]
    live_cones = cones.group_cones[COLORS]
    if t < 6 * live_cells + 3 * live_cones:
        i = live_entry(t, live_cells, live_cones, cell_capacity, cone_capacity)
        if t < 6 * live_cells:
            vd.scatter(
                ring,
                (slot, i),
                cells.impulse[i // cell_capacity, i % cell_capacity],
            )
        else:
            j = i - 6 * cell_capacity
            vd.scatter(
                ring,
                (slot, i),
                cones.impulse[j // cone_capacity, j % cone_capacity],
            )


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


@vd.kernel(workgroup_size=(REDUCE_LANES, 1, 1))
def anderson_dots(
    cells: Cells,
    cones: Cones,
    mix: Mix,
    count: vd.i32,
    newest: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """`DOT_GROUPS` workgroups each sum their stride of the live entries into the normal equations' partials:
    `DF^T DF` (j, k), then `DF^T f` (j), over the ring's `count` sweeps; entries past the differences are zero."""
    w = vd.i32(group[0])
    lane = vd.i32(local[0])
    partial = vd.workgroup_storage(REAL, shape=(REDUCE_LANES, NORMAL_ENTRIES))
    m = count - 1
    live_cells = cells.starts[COLORS]
    live_cones = cones.group_cones[COLORS]
    length = 6 * live_cells + 3 * live_cones
    zero = mix.settings[SET_SCALE] * 0.0
    sums = vd.tensor.zeros(REAL, (NORMAL_ENTRIES,))
    t = w * REDUCE_LANES + lane
    while t < length:
        i = live_entry(t, live_cells, live_cones, cell_capacity, cone_capacity)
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
        vd.scatter(mix.partials, (w, e), partial[0, e])
        e += REDUCE_LANES


@vd.kernel(workgroup_size=(2 * REDUCE_LANES, 1, 1))
def anderson_solve(
    mix: Mix,
    count: vd.i32,
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A lane per entry of the normal equations adds the workgroups' partials in their order; then lane 0 solves
    the damped equations (`mixed_mpm.anderson_weights`) by Cholesky; the rows past the ring's differences hold
    the identity."""
    lane = vd.i32(local[0])
    normal = vd.workgroup_storage(REAL, shape=(NORMAL_ENTRIES,))
    if lane < NORMAL_ENTRIES:
        total = mix.settings[SET_SCALE] * 0.0
        for w in range(DOT_GROUPS):
            total = total + mix.partials[w, lane]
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
            vd.scatter(mix.weights, (j,), vd.select(j < m, y[j], zero))


@vd.func
def mixed_entry(mix: Mix, count: vd.i32, newest: vd.i32, i: vd.i32):
    """`g[newest] - DG w` at entry `i`."""
    value = mix.g[newest, i]
    for j in vd.static(range(ANDERSON_CAP)):
        if j < count - 1:
            later = ring_slot(mix, j + 1, count, newest)
            earlier = ring_slot(mix, j, count, newest)
            value = value - mix.weights[j] * (
                mix.g[later, i] - mix.g[earlier, i]
            )
    return value


@vd.kernel(workgroup_size=(LANES, 1, 1))
def anderson_blend(
    cells: Cells,
    cones: Cones,
    mix: Mix,
    count: vd.i32,
    newest: vd.i32,
    cell_capacity: vd.i32,
    cone_capacity: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A lane per live cell, then per live cone: the mix projected back onto its cone, and a cone's whole impulse in
    world axes in `delta` for the rebuild."""
    t = vd.i32(gid[0])
    c = t - cell_capacity
    if t < cells.starts[COLORS]:
        r = vd.Vector(
            [
                mixed_entry(mix, count, newest, 0 * cell_capacity + t),
                mixed_entry(mix, count, newest, 1 * cell_capacity + t),
                mixed_entry(mix, count, newest, 2 * cell_capacity + t),
                mixed_entry(mix, count, newest, 3 * cell_capacity + t),
                mixed_entry(mix, count, newest, 4 * cell_capacity + t),
                mixed_entry(mix, count, newest, 5 * cell_capacity + t),
            ]
        )
        projected = project_cone6(r, cells.data[6, t])
        for q in vd.static(range(6)):
            cells.impulse[q, t] = projected[q]
    elif c >= 0 and c < cones.group_cones[COLORS]:
        base = 6 * cell_capacity
        r = vd.Vector(
            [
                mixed_entry(mix, count, newest, base + c),
                mixed_entry(mix, count, newest, base + cone_capacity + c),
                mixed_entry(mix, count, newest, base + 2 * cone_capacity + c),
            ]
        )
        projected = project_cone3(r, cones.data[CONE_MU, c])
        if cones.data[CONE_BILATERAL, c] > 0.5:
            projected = vd.Vector([r[0], r[0] * 0.0, r[0] * 0.0])
        normal, first, second = cone_frame(cones.data, c)
        world = (
            projected[0] * normal + projected[1] * first + projected[2] * second
        )
        for k in vd.static(range(3)):
            vd.scatter(cones.impulse, (k, c), projected[k])
            vd.scatter(cones.delta, (k, c), world[k])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def rebuild(
    cells: Cells,
    nodes: Nodes,
    cones: Cones,
    systems: Systems,
    node_count: vd.i32,
    system_count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A lane per node: its velocity rebuilt from the impulses of the live cells it is a corner of, then of their
    cones' world impulses `delta`, `u = free + M^-1 (B^T impulse + sum pair delta)`; and each system's velocity
    reset to its free one, which `system_push` then moves by its cones'."""
    i = vd.i32(gid[0])
    if i < node_count:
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
    if i < system_count:
        for d in vd.static(range(SYSTEM_DOFS)):
            vd.scatter(systems.qd, (i, d), systems.free[i, d])


# ---- the Module -------------------------------------------------------------------------------------------------------


class MixedSweeps(vd.Module):
    """A chunk of `sweeps` sweeps, mixing over `depth` sweeps before each (0 for plain sweeps), at the capacities and
    counts the launches cover. A chunk starts at a multiple of the ring's `depth + 1` slots; the `opening` one starts
    the solve, while its ring fills."""

    def __init__(
        self,
        real,
        dofs: int,
        depth: int,
        opening: bool,
        sweeps: int,
        cell_capacity: int,
        cone_capacity: int,
        node_capacity: int,
        color_capacity: int,
        run_capacity: int,
        groups: int,
        systems: int,
    ) -> None:
        super().__init__()
        self.real = real
        self.dofs = dofs
        self.depth = depth
        self.opening = opening
        self.sweeps = sweeps
        self.cell_capacity = cell_capacity
        self.cone_capacity = cone_capacity
        self.node_capacity = node_capacity
        self.color_capacity = color_capacity
        self.run_capacity = run_capacity
        self.groups = groups
        self.systems = systems
        self.specializations = {REAL: real, SYSTEM_DOFS: dofs}
        # Module.forward() is interpreted without most builtins, so the launches' grids and scalars are laid out here.
        length = 6 * cell_capacity + 3 * cone_capacity
        self.length = np.int32(length)
        self.cell_count = np.int32(cell_capacity)
        self.cone_count = np.int32(cone_capacity)
        self.node_count = np.int32(node_capacity)
        self.no_nodes = np.int32(0)
        self.system_count = np.int32(systems)
        self.corner_grid = (-(-8 * color_capacity // LANES), 1, 1)
        self.run_grid = (max(-(-run_capacity // LANES), 1), 1, 1)
        self.node_grid = (-(-max(node_capacity, systems) // LANES), 1, 1)
        self.vector_grid = (-(-length // LANES), 1, 1)
        self.blend_grid = (-(-(cell_capacity + cone_capacity) // LANES), 1, 1)
        self.push_grid = (max(systems, 1), 1, 1)
        self.dots_grid = (DOT_GROUPS, 1, 1)
        self.colors = tuple(np.int32(c) for c in range(COLORS))
        self.cone_groups = tuple(
            (np.int32(g), np.int32(g + 1)) for g in range(groups)
        )
        self.all_groups = (np.int32(0), np.int32(groups))
        ring = depth + 1
        # Per sweep: its index in the chunk, its ring slot, the ring's count after it, and whether it mixes.
        self.plan = tuple(
            (
                np.int32(k),
                np.int32(k % ring),
                np.int32(min(k + 1, ring) if opening else ring),
                depth > 0 and (k >= 1 or not opening),
            )
            for k in range(sweeps)
        )

    def forward(
        self,
        cells: Cells,
        nodes: Nodes,
        cones: Cones,
        systems: Systems,
        mix: Mix,
        counts: vd.TensorView[vd.u32, (2,), vd.read],
    ) -> None:
        for k, slot, count, mixes in self.plan:
            if self.depth:
                snapshot(
                    cells,
                    cones,
                    nodes,
                    mix.x,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    self.node_count,
                    grid=self.vector_grid,
                    specializations=self.specializations,
                )
            else:
                save_velocities(
                    nodes,
                    self.node_count,
                    grid=self.node_grid,
                    specializations=self.specializations,
                )
            for color in self.colors:
                cell_sweep(
                    cells,
                    nodes,
                    color,
                    grid=self.corner_grid,
                    specializations=self.specializations,
                )
            for begin, end in self.cone_groups:
                cone_sweep(
                    cones,
                    nodes,
                    systems,
                    begin,
                    grid=self.run_grid,
                    specializations=self.specializations,
                )
                if self.systems:
                    system_push(
                        cones,
                        systems,
                        begin,
                        end,
                        grid=self.push_grid,
                        specializations=self.specializations,
                    )
            sweep_residual(
                nodes,
                mix,
                counts,
                k,
                grid=(1, 1, 1),
                specializations=self.specializations,
            )
            if self.depth:
                snapshot(
                    cells,
                    cones,
                    nodes,
                    mix.g,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    self.no_nodes,
                    grid=self.vector_grid,
                    specializations=self.specializations,
                )
            if mixes:
                anderson_dots(
                    cells,
                    cones,
                    mix,
                    count,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    grid=self.dots_grid,
                    specializations=self.specializations,
                )
                anderson_solve(
                    mix,
                    count,
                    grid=(1, 1, 1),
                    specializations=self.specializations,
                )
                anderson_blend(
                    cells,
                    cones,
                    mix,
                    count,
                    slot,
                    self.cell_count,
                    self.cone_count,
                    grid=self.blend_grid,
                    specializations=self.specializations,
                )
                rebuild(
                    cells,
                    nodes,
                    cones,
                    systems,
                    self.node_count,
                    self.system_count,
                    grid=self.node_grid,
                    specializations=self.specializations,
                )
                if self.systems:
                    first, last = self.all_groups
                    system_push(
                        cones,
                        systems,
                        first,
                        last,
                        grid=self.push_grid,
                        specializations=self.specializations,
                    )
