"""Articulations in a scene's islands (architecture.md 3.3, 7.4; design.md "Articulations in islands").

A scene steps its articulation rows (`tree_rows.py`) with its pools. Each link has a proxy row in the body pool
(`bodies.Scene.add_articulation`) carrying the link's shapes, so the broadphase and the narrowphase take them as
any body's; `pose_links` writes the proxies' poses and twists from the cooked kinematics each substep.

In the islands an articulation row is one member of its dofs, the node of its first link's proxy (`body_nodes`).
A cone on a link has rows through the tree (`link_side`), which `islands.contact_rows` writes per slot side to a
cache that the solve reads. An articulation alone keeps the cooked solve; one in an island with cones is solved
there, its own cooked rows with them, and its row is marked coupled so the cooked solve only integrates it.

The island vectors hold a row's dofs past the bodies' 6 per member position, at `tree_base`, DOFS apart; the helpers
here run over the row's dofs with runtime loops, which keeps the solve kernel small enough to compile quickly.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .bodies import BodyState
from .kernels import (
    CONE_SIZE,
    LINKS,
    Dynamics,
    Topology,
    pose_origin,
    pose_rotation,
    row_sizes,
    tree_row,
)
from .spatial import DOFS, REAL, matrix_quaternion

# 1 when the scene has articulations; a 0 scene passes a placeholder row the kernels never read.
ARTICULATED = vd.specialization("ARTICULATED", vd.i32)
LANES = 64


@vd.kernel(workgroup_size=(LANES, 1, 1))
def pose_links(
    topology: Topology,
    dynamics: Dynamics,
    v: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read],
    link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
    state: BodyState,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Link `i % LINKS` of row `i / LINKS`: its proxy's pose at the substep's start, from `predict`, and its twist
    at `v`, its angular velocity and its origin's velocity."""
    i = gid[0]
    if i < count:
        w = vd.i32(i) // LINKS
        link = vd.i32(i) % LINKS
        t = tree_row(w)
        links, dofs, unused_configs, unused_loops, unused_contacts = row_sizes(
            topology, t
        )
        if link < links:
            row = link_rows[w, link]
            origin = pose_origin(dynamics, link, w)
            arm = origin - pose_origin(dynamics, topology.joints[t, link, 4], w)
            spin = vd.tensor.zeros(REAL, (3,))
            moving = vd.tensor.zeros(REAL, (3,))
            for e in range(dofs):
                moved = topology.dof_links[t, e]
                if moved <= link and link < moved + topology.spans[t, moved]:
                    column = dynamics.columns[w, e]
                    spin = spin + v[w, e] * column[0:3]
                    moving = moving + v[w, e] * column[3:6]
            rotation = matrix_quaternion(pose_rotation(dynamics, link, w))
            pose = vd.Vector([rotation, origin])
            twist = vd.Vector([spin, moving + vd.cross(spin, arm)])
            for e in vd.static(range(7)):
                vd.scatter(state.q, (row, e), pose[e])
            for e in vd.static(range(6)):
                vd.scatter(state.v, (row, e), twist[e])


@vd.kernel(workgroup_size=(LANES, 1, 1))
def body_nodes(
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    link_rows: vd.TensorView[vd.i32, (vd.dyn, vd.dyn), vd.read],
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each body row's island node: itself, or for a link's proxy its articulation's first link's proxy."""
    i = gid[0]
    if i < count:
        node = vd.i32(i)
        if link[i, 0] >= 0:
            node = link_rows[link[i, 0], 0]
        nodes[i] = node


@vd.func
def tree_dofs(topology, w):
    """Row `w`'s dofs."""
    unused_links, dofs, unused_configs, unused_loops, unused_contacts = (
        row_sizes(topology, tree_row(w))
    )
    return dofs


@vd.func
def link_side(topology, dynamics, cache, slot, w, link, frame, side, size):
    """A cone's rows on one side's link through its tree, as `islands.side_rows` gives a body's: the point rows along
    the frame's axes at the side's witness, then torsion and rolling about them, signed. Row `k` on dof `e` is
    `W_k . s_e` for the dof's motion column `s_e` (`Dynamics.columns`) when the dof moves the link, else 0, so the
    side's `W` goes to `cache` and the solve takes its rows through the columns (`link_wrenches`). Returns
    `J A^-1 J^T`'s diagonal of the point rows, `|L^-1 J^T|^2` with predict's L^-1, and the normal row's free
    velocity."""
    t = tree_row(w)
    dofs = tree_dofs(topology, w)
    point = frame[9:12]
    sign = REAL(1.0)
    if side == 1:
        point = frame[12:15]
        sign = REAL(-1.0)
    # A point row `f . (v + omega x arm)` along axis `f` is `(arm x f, f)` against the column's (angular, linear).
    arm = point - pose_origin(dynamics, topology.joints[t, link, 4], w)
    first_roll = 3
    if size == 4 or size == 6:
        first_roll = 4
    wrenches = vd.tensor.zeros(REAL, (CONE_SIZE, 6))
    for k in vd.static(range(3)):
        axis = frame[3 * k : 3 * k + 3]
        wrench = sign * vd.Vector([vd.cross(arm, axis), axis])
        for a in vd.static(range(6)):
            wrenches = wrenches.at[k, a].set(wrench[a])
    for k in vd.static(range(3, CONE_SIZE)):
        if k < size:
            axis = frame[6:9]
            if k < first_roll:
                axis = frame[0:3]
            elif k == first_roll:
                axis = frame[3:6]
            for a in vd.static(range(3)):
                wrenches = wrenches.at[k, a].set(sign * axis[a])
    for k in vd.static(range(CONE_SIZE)):
        for a in vd.static(range(6)):
            cache[slot, side, k, a] = wrenches[k, a]
    free_twist = vd.tensor.zeros(REAL, (6,))
    masses = vd.tensor.zeros(REAL, (3,))
    for i in range(dofs):
        free_twist = free_twist + dynamics.free[w, i] * moving_column(
            topology, dynamics.columns, t, w, i, link
        )
        # Row i of L^-1 J^T for the point rows: W's point rows times the columns weighted by L^-1's row i.
        weighted = vd.tensor.zeros(REAL, (6,))
        for j in range(i + 1):
            weighted = weighted + dynamics.inverse[
                w, i * (i + 1) // 2 + j
            ] * moving_column(topology, dynamics.columns, t, w, j, link)
        product = vd.tensor.zeros(REAL, (3,))
        for k in vd.static(range(3)):
            value = REAL(0.0)
            for a in vd.static(range(6)):
                value = value + wrenches[k, a] * weighted[a]
            product = product.at[k].set(value)
        masses = masses + product * product
    free = REAL(0.0)
    for a in vd.static(range(6)):
        free = free + wrenches[0, a] * free_twist[a]
    return masses, free


@vd.func
def tree_base(capacity, w):
    return 6 * capacity + DOFS * w


# ---- a link side's rows ----------------------------------------------------------------------------------------------


@vd.func
def moving_column(topology, columns, t, w, e, link):
    """Dof `e`'s motion column (`Dynamics.columns`) when it moves `link`, else 0."""
    column = vd.tensor.zeros(REAL, (6,))
    moved = topology.dof_links[t, e]
    if moved <= link and link < moved + topology.spans[t, moved]:
        column = columns[w, e]
    return column


@vd.func
def link_wrenches(cache, slot, side):
    """A slot side's `W` (`link_side`): its rows on a dof are `W s` for the dof's column `s`."""
    wrenches = vd.tensor.zeros(REAL, (CONE_SIZE, 6))
    for k in vd.static(range(CONE_SIZE)):
        for a in vd.static(range(6)):
            wrenches = wrenches.at[k, a].set(cache[slot, side, k, a])
    return wrenches


@vd.func
def link_change(
    cache, topology, columns, slot, side, w, link, vector, base, dofs
):
    """A slot side's rows on articulation row `w`'s `link` times the row's entries of `vector` at `base`: `W` times
    the link's twist at them."""
    t = tree_row(w)
    twist = vd.tensor.zeros(REAL, (6,))
    for e in range(dofs):
        twist = twist + vector[base + e] * moving_column(
            topology, columns, t, w, e, link
        )
    return link_wrenches(cache, slot, side) @ twist


@vd.func
def add_link_transpose(
    cache,
    topology,
    columns,
    slot,
    side,
    w,
    link,
    values,
    target,
    base,
    scale,
    dofs,
):
    """Adds `scale J^T values` of a slot side's rows to `target` at `base`: `W^T values` along each column."""
    t = tree_row(w)
    wrenches = link_wrenches(cache, slot, side)
    wrench = vd.tensor.zeros(REAL, (6,))
    for a in vd.static(range(6)):
        total = REAL(0.0)
        for k in vd.static(range(CONE_SIZE)):
            total = total + wrenches[k, a] * values[k]
        wrench = wrench.at[a].set(total)
    for e in range(dofs):
        entry = base + e
        vd.scatter(
            target,
            entry,
            target[entry]
            + scale
            * vd.dot(wrench, moving_column(topology, columns, t, w, e, link)),
        )


@vd.func
def add_link_block(
    cache, topology, columns, slot, side, w, link, g, blocks, base, dofs
):
    """Adds the lower triangle of `J^T G J` of a slot side's rows to the packed block at `base`: `s_i^T W^T G W s_j`
    over the columns."""
    t = tree_row(w)
    wrenches = link_wrenches(cache, slot, side)
    pulled = vd.tensor.zeros(REAL, (CONE_SIZE, 6))
    for k in vd.static(range(CONE_SIZE)):
        for b in vd.static(range(6)):
            total = REAL(0.0)
            for r in vd.static(range(CONE_SIZE)):
                total = total + g[k, r] * wrenches[r, b]
            pulled = pulled.at[k, b].set(total)
    weighted = vd.tensor.zeros(REAL, (6, 6))
    for a in vd.static(range(6)):
        for b in vd.static(range(6)):
            total = REAL(0.0)
            for k in vd.static(range(CONE_SIZE)):
                total = total + wrenches[k, a] * pulled[k, b]
            weighted = weighted.at[a, b].set(total)
    for i in range(dofs):
        pushed = weighted @ moving_column(topology, columns, t, w, i, link)
        for j in range(i + 1):
            entry = base + i * (i + 1) // 2 + j
            vd.scatter(
                blocks,
                entry,
                blocks[entry]
                + vd.dot(
                    pushed, moving_column(topology, columns, t, w, j, link)
                ),
            )


# ---- an articulation's cooked rows -----------------------------------------------------------------------------------


@vd.func
def tree_coordinate(rows, w, c, contacts):
    """The dof of a coordinate constraint (a stop or dry friction), whose one row is `sign v[dof]`, else -1."""
    coordinate = rows.constraints[w, c, 3]
    if c < contacts:
        coordinate = -1
    return coordinate


@vd.func
def tree_change(rows, w, c, contacts, vector, base, dofs):
    """Constraint `c`'s rows times the articulation's entries of `vector` at `base`, padded to the cone size."""
    first = rows.constraints[w, c, 1]
    size = rows.constraints[w, c, 2]
    coordinate = tree_coordinate(rows, w, c, contacts)
    change = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for a in vd.static(range(CONE_SIZE)):
        if a < size:
            value = REAL(0.0)
            if coordinate >= 0:
                value = rows.rows[w, first + a, 2] * vector[base + coordinate]
            else:
                for e in range(dofs):
                    value = (
                        value
                        + rows.jacobian[w, first + a, e] * vector[base + e]
                    )
            change = change.at[a].set(value)
    return change


@vd.func
def tree_fields(rows, w, c):
    first = rows.constraints[w, c, 1]
    size = rows.constraints[w, c, 2]
    regularizations = vd.tensor.full(REAL, (CONE_SIZE,), 1.0)
    stabilizations = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for a in vd.static(range(CONE_SIZE)):
        if a < size:
            regularizations = regularizations.at[a].set(
                rows.rows[w, first + a, 0]
            )
            stabilizations = stabilizations.at[a].set(
                rows.rows[w, first + a, 1]
            )
    return regularizations, stabilizations


@vd.func
def add_tree_transpose(rows, w, c, contacts, values, target, base, scale, dofs):
    """Adds `scale J^T values` of constraint `c`'s rows to `target` at `base`."""
    first = rows.constraints[w, c, 1]
    size = rows.constraints[w, c, 2]
    coordinate = tree_coordinate(rows, w, c, contacts)
    if coordinate >= 0:
        entry = base + coordinate
        vd.scatter(
            target,
            entry,
            target[entry] + scale * rows.rows[w, first, 2] * values[0],
        )
    else:
        for e in range(dofs):
            total = REAL(0.0)
            for a in vd.static(range(CONE_SIZE)):
                if a < size:
                    total = total + rows.jacobian[w, first + a, e] * values[a]
            vd.scatter(target, base + e, target[base + e] + scale * total)


@vd.func
def add_tree_block(rows, w, c, contacts, g, blocks, base, dofs):
    """Adds the lower triangle of `J^T G J` of constraint `c`'s rows to the packed block at `base`."""
    first = rows.constraints[w, c, 1]
    size = rows.constraints[w, c, 2]
    coordinate = tree_coordinate(rows, w, c, contacts)
    if coordinate >= 0:
        entry = base + coordinate * (coordinate + 3) // 2
        vd.scatter(blocks, entry, blocks[entry] + g[0, 0])
    else:
        for i in range(dofs):
            weighted = vd.tensor.zeros(REAL, (CONE_SIZE,))
            for k in vd.static(range(CONE_SIZE)):
                total = REAL(0.0)
                for r in vd.static(range(CONE_SIZE)):
                    if r < size:
                        total = total + g[r, k] * rows.jacobian[w, first + r, i]
                weighted = weighted.at[k].set(total)
            for j in range(i + 1):
                value = REAL(0.0)
                for k in vd.static(range(CONE_SIZE)):
                    if k < size:
                        value = (
                            value + weighted[k] * rows.jacobian[w, first + k, j]
                        )
                entry = base + i * (i + 1) // 2 + j
                vd.scatter(blocks, entry, blocks[entry] + value)


# ---- an articulation's mass and preconditioner block -----------------------------------------------------------------


@vd.func
def tree_mass_times(mass, w, vector, base, i, dofs):
    """Row `i` of `A` (`Dynamics.mass`) times the articulation's entries of `vector` at `base`."""
    value = REAL(0.0)
    for j in range(dofs):
        index = i * (i + 1) // 2 + j
        if j > i:
            index = j * (j + 1) // 2 + i
        value = value + mass[w, index] * vector[base + j]
    return value


@vd.func
def factor_tree_block(blocks, base, dofs):
    """`P = L D L^T` in place in the packed block at `base`, as `islands.newton_step` factors."""
    for col in range(dofs):
        inverse = 1.0 / blocks[base + col * (col + 3) // 2]
        for j in range(col + 1, dofs):
            factor = blocks[base + j * (j + 1) // 2 + col] * inverse
            for i in range(j, dofs):
                entry = base + i * (i + 1) // 2 + j
                vd.scatter(
                    blocks,
                    entry,
                    blocks[entry]
                    - blocks[base + i * (i + 1) // 2 + col] * factor,
                )


@vd.func
def tree_block_solve(blocks, block_base, source, target, base, dofs):
    """`P^-1` of `source`'s articulation entries into `target`'s, both at `base`, from the factored block."""
    for e in range(dofs):
        vd.scatter(target, base + e, source[base + e])
    for col in range(dofs):
        value = target[base + col] / blocks[block_base + col * (col + 3) // 2]
        for j in range(col + 1, dofs):
            entry = base + j
            vd.scatter(
                target,
                entry,
                target[entry]
                - blocks[block_base + j * (j + 1) // 2 + col] * value,
            )
    for back in range(dofs):
        k = dofs - 1 - back
        value = target[base + k] / blocks[block_base + k * (k + 3) // 2]
        vd.scatter(target, base + k, value)
        for i in range(k):
            entry = base + i
            vd.scatter(
                target,
                entry,
                target[entry]
                - blocks[block_base + k * (k + 1) // 2 + i] * value,
            )
