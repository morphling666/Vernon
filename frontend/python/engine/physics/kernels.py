"""The articulation rows' kernels: predict, constrain, solve (with integration) and sense, each with one workgroup
per row, whose lanes split the row's links, dofs, rows or packed matrix entries.

A row is one articulation's template (`template.py`): a forest of link trees whose dofs make one dense system, solved
by SAP (Castro et al. 2022) with Newton's method and an exact line search. The rules of its rows (regularization,
stabilization) are specs/physics/design.md's. A row's links touch the world through their proxies' cones, which the
scene's islands solve with the row's own constraints (`islands.py`).

The storages' per-row extents (LINKS, DOFS, ...) are the row layout's (`tree_rows.py`); each row has its own topology
and its counts within them. A launch steps `count` rows from row `row_start`, each of at most DOF_CAP dofs and LANES
links; the rows of more dofs take another launch of more lanes, specialized on the same extents.

Scratch per row, written by one kernel and read by the next of the same substep. A workgroup keeps what its lanes
share in workgroup storage; a store to the scratch at an index the lane did not get from its lane id is not provably
its own, so such results are copied out a row per lane:

- `Dynamics`: `A = M + diag(armature + h damping + drive stiffness)` and `L^-1` for `A = L L^T`, packed lower triangles world first;
  the free velocity `v*` and the actuators' applied forces; per link its pose at the substep's start (rotation rows,
  then origin) and its twist; and the motion subspace columns.
- `Rows`: the substep's constraints, the loop closures first, then the coordinate constraints. A constraint is
  `[set, first row, row count, aux]`, `aux` -1 for a loop closure's dense row and its dof for a coordinate constraint
  (a joint stop or dry friction, whose one row is `sign * v[dof]` and has no dense Jacobian row). Each row is
  `[R, stabilization, sign]`; the dense Jacobian rows, the first ones, are world first.

A lane's work over the dofs unrolls over constant indices up to DOF_CAP, so its vectors stay in registers; a dense
matrix of the row's dofs lives in workgroup storage, a packed entry or a column per lane. A packed lower triangle's
entry (i, j) is at the same index whatever its order, so a row of fewer dofs fills the start of the extent's.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .spatial import (
    DOFS,
    REAL,
    axis_angle_matrix,
    column,
    congruent,
    force_cross,
    inertia_times,
    matrix_quaternion,
    motion_cross,
    quaternion_matrix,
    quaternion_product,
    shifted_inertia,
    transposed_times,
)
from .template import (
    ACT_CONTROL,
    ACT_EFFORT,
    ACT_FLAGS,
    ACT_GEAR,
    ACT_HAS_DC,
    ACT_HAS_RANGE,
    ACT_HIGH,
    ACT_KP,
    ACT_KV,
    ACT_LOW,
    ACT_SATURATION,
    ACT_VELOCITY_LIMIT,
    COUPLING_FIELDS,
    COUPLING_POLYNOMIAL,
    COUPLING_SOFT,
    COUPLING_WEIGHT,
    DOF_ARMATURE,
    DOF_DAMPING,
    DOF_FRICTIONLOSS,
    DOF_LIMITED,
    DOF_LOWER,
    DOF_SPRINGREF,
    DOF_STIFFNESS,
    DOF_UPPER,
    LOOP_FRAME_FIELDS,
    LOOP_SOFT,
    SOFT_FIELDS,
    TENDON_DAMPING,
    TENDON_FIELDS,
    TENDON_FRICTIONLOSS,
    TENDON_LIMITED,
    TENDON_LOWER,
    TENDON_OFFSET,
    TENDON_SOFT,
    TENDON_SPRING_HIGH,
    TENDON_SPRING_LOW,
    TENDON_STIFFNESS,
    TENDON_UPPER,
    TENDON_WEIGHT,
)

LINKS = vd.specialization("LINKS", vd.i32)
CONFIGS = vd.specialization("CONFIGS", vd.i32)
CONSTRAINTS = vd.specialization("CONSTRAINTS", vd.i32)
ROWS = vd.specialization("ROWS", vd.i32)
# The rows with a dense Jacobian row, the loop closures', which come before the others.
DENSE_ROWS = vd.specialization("DENSE_ROWS", vd.i32)
# DOFS (DOFS + 1) / 2, the entries of a packed lower triangle.
TRIANGLE = vd.specialization("TRIANGLE", vd.i32)
# The scratch's world extent is static so that, with the scratch contiguous, an unrolled access at constant indices
# addresses an immediate offset from the world's base; with a runtime extent each one keeps its own address live.
WORLDS = vd.specialization("WORLDS", vd.i32)

# The invocations of one row's workgroup. Lane `i` owns link `i` and dof `i` wherever a kernel works by link or by
# dof, so a row has at most LINK_CAP <= LANES links and DOF_CAP <= LANES dofs; the caps size workgroup storage.
LANES = vd.specialization("LANES", vd.i32)
LINK_CAP = vd.specialization("LINK_CAP", vd.i32)
DOF_CAP = vd.specialization("DOF_CAP", vd.i32)
FIXED = 0
REVOLUTE = 1
PRISMATIC = 2
BALL = 3
FREE = 4

WELD = 0
LOOP_REVOLUTE = 1

POSITION_CONTROL = 2
VELOCITY_CONTROL = 3

CONE = 0
NON_NEGATIVE = 1
INTERVAL = 2
EQUALITY = 3

COMBINE_MIN = 1
COMBINE_MAX = 2
COMBINE_MULTIPLY = 3

# Settings, one REAL each.
SET_STEP = 0
SET_RELATIVE_TOLERANCE = 1
SET_ABSOLUTE_TOLERANCE = 2
SET_NEWTON_ITERATIONS = 3
SET_SEARCH_ITERATIONS = 4
SET_SEARCH_TOLERANCE = 5
SET_FRAME_STEP = 6
# The pools' sleeping (`bodies.SleepOptions`): the time an island rests before it sleeps, 0 to never sleep, and the
# center speed and spin below which a body rests.
SET_SLEEP_TIME = 7
SET_SLEEP_SPEED = 8
SET_SLEEP_SPIN = 9
SETTINGS = 10

# SAP's near-rigid regularization `s = beta^2 / (4 pi^2)` with beta 1, and its dissipation time `h beta / pi`;
# literals, so that other kernel modules can import them as compile-time constants.
NEAR_RIGID_SCALE = 0.025330295910584444
INVERSE_PI = 0.3183098861837907
FRICTION_REGULARIZATION = 1e-3
# A redundant loop row, such as a planar mechanism's out-of-plane rows, has a zero Jacobian and Delassus diagonal; its R
# stays positive so the cost stays strictly convex.
LOOP_DELASSUS_FLOOR = 1e-8
# A cone's normal Delassus diagonal at or below this (1/kg) has no dof to move it; the cone stays out.
CONE_DELASSUS_FLOOR = 1e-8
BOUNCE_SPEED = 1.0
# The speculative margin is this speed times the substep.
MARGIN_SPEED = 10.0
SEARCH_MAX_STEP = 1.5
# The rows of the largest contact cone: 3, plus 1 if a material has torsional friction and 2 if one rolls. A
# per-world friction parameter cannot add a friction mode the template's materials lack.
CONE_SIZE = vd.specialization("CONE_SIZE", vd.i32)


# A topology row's counts.
SIZE_LINKS = 0
SIZE_DOFS = 1
SIZE_CONFIGS = 2
SIZE_LOOPS = 3
SIZE_COUPLINGS = 4
SIZE_TENDONS = 5
SIZE_FIELDS = 6


@vd.params
class Topology:
    """Per row its template's structure; links are in depth-first order (`template.py`)."""

    # Links, dofs, configuration entries, loops, couplings and tendons; an empty row has no links.
    sizes: vd.TensorView[vd.i32, (vd.dyn, SIZE_FIELDS), vd.read]
    # Per link: parent, joint type, first dof, first configuration entry, tree root.
    joints: vd.TensorView[vd.i32, (vd.dyn, LINKS, 5), vd.read]
    # Per link: joint axis, rest position, rest rotation (w, x, y, z).
    frames: vd.TensorView[REAL, (vd.dyn, LINKS, 10), vd.read]
    # Per link its subtree's link count, itself included: link `j` is on link `i`'s path to its root, `i` included,
    # exactly when `j <= i < j + spans[j]`.
    spans: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read]
    dof_links: vd.TensorView[vd.i32, (vd.dyn, DOFS), vd.read]
    # Per link MuJoCo's `body_invweight0`, translational then rotational (`reference.ReferenceWeights`): the
    # diagonal a soft row takes, so that its softness does not follow the configuration.
    weights: vd.TensorView[REAL, (vd.dyn, LINKS, 2), vd.read]
    # Per loop: kind, link a, link b (-1 for the world).
    loops: vd.TensorView[vd.i32, (vd.dyn, vd.dyn, 3), vd.read]
    # Per loop: frame a's position and rotation on link a, then frame b's on link b, then its soft constraint
    # (`template.LOOP_SOFT`).
    loop_frames: vd.TensorView[
        REAL, (vd.dyn, vd.dyn, LOOP_FRAME_FIELDS), vd.read
    ]
    # Per coupling the dof coefficients of its first side's value and of its second's, and its polynomial and soft
    # constraint (`template.COUPLING_*`): its row holds `first . q - poly(second . q)` at 0.
    couplings: vd.TensorView[REAL, (vd.dyn, vd.dyn, 2, DOFS), vd.read]
    coupling_fields: vd.TensorView[
        REAL, (vd.dyn, vd.dyn, COUPLING_FIELDS), vd.read
    ]
    # Per fixed tendon its coefficient per dof, its length `offset + coefficients . q`, and its fields
    # (`template.TENDON_*`).
    tendons: vd.TensorView[REAL, (vd.dyn, vd.dyn, DOFS), vd.read]
    tendon_fields: vd.TensorView[REAL, (vd.dyn, vd.dyn, TENDON_FIELDS), vd.read]


@vd.params
class Parameters:
    inertia: vd.TensorView[REAL, (vd.dyn, LINKS, 10), vd.read]
    dofs: vd.TensorView[REAL, (vd.dyn, DOFS, 8), vd.read]
    actuators: vd.TensorView[REAL, (vd.dyn, DOFS, 10), vd.read]
    gravity: vd.TensorView[REAL, (vd.dyn, 3), vd.read]


@vd.params
class State:
    q: vd.TensorView[REAL, (vd.dyn, CONFIGS), vd.read_write]
    v: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read_write]


@vd.params
class Control:
    # Generalized forces added to every dof.
    force: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read]
    # Actuator commands, by the dof each actuator drives.
    command: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read]
    # Per link a torque and a force at its center of mass, along world axes.
    wrench: vd.TensorView[REAL, (vd.dyn, LINKS, 6), vd.read]
    # A command's latency: while a row's `delay` (s) is above half a substep its actuators act on `previous`, the
    # command the caller replaced, and each substep takes its step off it, so a command written with a delay d acts
    # from the substep nearest d on. A delay of 0 acts on `command` at once.
    previous: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read]
    delay: vd.TensorView[REAL, (vd.dyn,), vd.read_write]


@vd.params
class Dynamics:
    # Packed lower triangles, entry (i, j <= i) at i (i + 1) / 2 + j: A, and L^-1 for A = L L^T.
    mass: vd.TensorView[REAL, (WORLDS, TRIANGLE), vd.read_write]
    inverse: vd.TensorView[REAL, (WORLDS, TRIANGLE), vd.read_write]
    free: vd.TensorView[REAL, (WORLDS, DOFS), vd.read_write]
    applied: vd.TensorView[REAL, (WORLDS, DOFS), vd.read_write]
    poses: vd.TensorView[REAL, (WORLDS, LINKS, 12), vd.read_write]
    # Spatial vectors (angular, linear) along world axes about the link's tree root.
    twists: vd.TensorView[REAL, (WORLDS, LINKS, 6), vd.read_write]
    columns: vd.TensorView[REAL, (WORLDS, DOFS, 6), vd.read_write]


@vd.params
class Rows:
    constraints: vd.TensorView[vd.i32, (WORLDS, CONSTRAINTS, 4), vd.read_write]
    bounds: vd.TensorView[REAL, (WORLDS, CONSTRAINTS), vd.read_write]
    rows: vd.TensorView[REAL, (WORLDS, ROWS, 3), vd.read_write]
    jacobian: vd.TensorView[REAL, (WORLDS, DENSE_ROWS, DOFS), vd.read_write]
    # Constraints and rows of the substep, then Newton iterations taken.
    counts: vd.TensorView[vd.i32, (WORLDS, 3), vd.read_write]
    # 1 when a scene's islands solved the row's velocity and row impulses this substep, with its rows and the
    # contacts its links make with the scene's pools (`articulated.py`); `solve` then only integrates.
    coupled: vd.TensorView[vd.i32, (WORLDS,), vd.read_write]


@vd.params
class SensorLayout:
    """Per row its sensors."""

    # Per row its IMUs and its rays, the first entries of the axes below.
    counts: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    # Per row and IMU its link, and its position and rotation in the link's frame.
    imu_links: vd.TensorView[vd.i32, (vd.dyn, vd.dyn), vd.read]
    imu_frames: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read]
    # Per row the link its height scan follows, then the scan's ray origins in that link's heading frame, cast down
    # world z.
    ray_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    rays: vd.TensorView[REAL, (vd.dyn, vd.dyn, 3), vd.read]


@vd.params
class Sensors:
    # Per link its origin and rotation (w, x, y, z), and its angular velocity and its origin's velocity.
    link_poses: vd.TensorView[REAL, (vd.dyn, LINKS, 7), vd.read_write]
    link_velocities: vd.TensorView[REAL, (vd.dyn, LINKS, 6), vd.read_write]
    # The contact force on each link, summed over its contacts, along world axes.
    contact_forces: vd.TensorView[REAL, (vd.dyn, LINKS, 3), vd.read_write]
    # Per IMU the specific force and the angular velocity, along its own axes.
    imu: vd.TensorView[REAL, (vd.dyn, vd.dyn, 6), vd.read_write]
    # Per IMU its velocity along world axes at the previous sensing, for the finite difference.
    imu_velocity: vd.TensorView[REAL, (vd.dyn, vd.dyn, 3), vd.read_write]
    # Per ray the ground height it hits.
    heights: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write]


# ---- rows -----------------------------------------------------------------------------------------------------------


@vd.func
def row_sizes(topology, w):
    """Row `w`'s links, dofs, configuration entries and loops."""
    return (
        topology.sizes[w, SIZE_LINKS],
        topology.sizes[w, SIZE_DOFS],
        topology.sizes[w, SIZE_CONFIGS],
        topology.sizes[w, SIZE_LOOPS],
    )


@vd.func
def launch_links(topology, count, row_start, group):
    """The links of the row a class launch's workgroup `group` takes, 0 past its `count` rows. A row kernel skips an
    empty row whole: its lanes have no work, but its barriers would still cost, on the CPU most of the launch."""
    links = 0
    if group < count:
        links = topology.sizes[vd.i32(row_start + group), SIZE_LINKS]
    return links


@vd.func
def dof_paths(topology, w, dofs):
    """Per dof below DOF_CAP its link and the end of the link's subtree span: the dof moves link `i` exactly when
    `link <= i < end`, never for a dof past the row's."""
    links = vd.tensor.zeros(vd.i32, (DOF_CAP,))
    ends = vd.tensor.zeros(vd.i32, (DOF_CAP,))
    for e in vd.static(range(DOF_CAP)):
        if e < dofs:
            link = topology.dof_links[w, e]
            links = links.at[e].set(link)
            ends = ends.at[e].set(link + topology.spans[w, link])
    return links, ends


@vd.func
def moves(links, ends, e, link):
    """Whether dof `e`, of `dof_paths`, moves `link`; a negative link, the world, moves with none."""
    return links[e] <= link and link < ends[e]


@vd.func
def dof_positions(topology, state, w, dofs):
    """Per dof below DOF_CAP its one-dof joint's coordinate, which tendons and couplings are linear in; 0 for a dof
    of another joint or past the row's."""
    positions = vd.tensor.zeros(REAL, (DOF_CAP,))
    for e in vd.static(range(DOF_CAP)):
        if e < dofs:
            joint = topology.joints[w, topology.dof_links[w, e]]
            if joint[1] == REVOLUTE or joint[1] == PRISMATIC:
                positions = positions.at[e].set(state.q[w, joint[3]])
    return positions


@vd.func
def dof_dot(coefficients, values, dofs):
    """`coefficients . values` over the row's dofs."""
    total = REAL(0.0)
    for e in vd.static(range(DOF_CAP)):
        if e < dofs:
            total = total + coefficients[e] * values[e]
    return total


@vd.func
def polynomial(fields, x):
    """A coupling's polynomial `a0 + a1 x + ... + a4 x^4` and its slope at `x`, by Horner."""
    value = fields[COUPLING_POLYNOMIAL + 4]
    slope = REAL(0.0)
    for power in vd.static(range(3, -1, -1)):
        slope = slope * x + value
        value = value * x + fields[COUPLING_POLYNOMIAL + power]
    return value, slope


@vd.func
def soft_row(soft, position, depth, speed, diagonal, h):
    """MuJoCo's soft constraint row (`physics::SoftConstraint`) at its violation `position` (a contact's distance,
    below 0 inside; an equality's error; a limit's gap) and its speed `J v` at the substep's start: the impedance d at
    `depth`, the violation's size (`|position|` for a one-row constraint, the norm of every row's for a connect or
    weld), regularization `(1 - d) / d W` for the reference weight W, and the target `v + h aref` of its reference
    acceleration `aref = -B v - K d position`, so that `J v' + R p` meets it as MuJoCo's `a + R f = aref` does; and
    `1 - h B`, the share of its speed a friction row's target keeps, its reference acceleration being `-B v`. A
    timeconst below two substeps is raised to it, as MuJoCo's `refsafe` does."""
    dmin = vd.clamp(soft[2], REAL(1e-4), REAL(0.9999))
    dmax = vd.clamp(soft[3], REAL(1e-4), REAL(0.9999))
    width = soft[4]
    mid = vd.clamp(soft[5], REAL(1e-4), REAL(0.9999))
    power = vd.max(soft[6], REAL(1.0))
    d = dmax
    if width > 1e-15 and depth < width:
        x = depth / width
        y = x
        if power != 1.0:
            if x <= mid:
                y = vd.pow(x, power) / vd.pow(mid, power - 1.0)
            else:
                y = 1.0 - vd.pow(1.0 - x, power) / vd.pow(
                    1.0 - mid, power - 1.0
                )
        d = dmin + y * (dmax - dmin)
    time = soft[0]
    ratio = soft[1]
    stiffness = -time / (dmax * dmax)
    damping = -ratio / dmax
    if time > 0.0:
        time = vd.max(time, 2.0 * h)
        stiffness = 1.0 / (dmax * dmax * time * time * ratio * ratio)
        damping = 2.0 / (dmax * time)
    regularization = (1.0 - d) / d * diagonal
    target = speed - h * (damping * speed + stiffness * d * position)
    return regularization, target, 1.0 - h * damping


@vd.func
def delassus(inverse, row, dofs):
    """`row A^-1 row^T = |L^-1 row|^2` of a dense row over the dofs, by predict's packed L^-1."""
    mass = REAL(0.0)
    for i in vd.static(range(DOF_CAP)):
        if i < dofs:
            product = REAL(0.0)
            for j in vd.static(range(i + 1)):
                product = product + inverse[i * (i + 1) // 2 + j] * row[j]
            mass = mass + product * product
    return mass


@vd.func
def dense_terms(soft, error, depth, speed, mass, weight, h):
    """A dense row's regularization and stabilization at its `error` (the gap of a one-sided row) and its speed at
    the substep's start: MuJoCo's soft row on its reference `weight` at impedance `depth` where `soft` holds a
    solref, else near-rigid on its Delassus diagonal `mass`."""
    regularization = NEAR_RIGID_SCALE * vd.max(mass, LOOP_DELASSUS_FLOOR)
    stabilization = -error / (h + h * INVERSE_PI)
    if soft[0] != 0.0:
        regularization, stabilization, unused_kept = soft_row(
            soft, error, depth, speed, vd.max(weight, LOOP_DELASSUS_FLOOR), h
        )
    return regularization, stabilization


@vd.func
def put_dense_row(
    jacobian,
    row_fields,
    constraint_fields,
    bounds,
    r,
    row,
    kind,
    regularization,
    stabilization,
    bound,
):
    """Writes dense row `r` over the dofs as constraint `r` of `kind`, the dense rows' constraints being theirs."""
    for e in vd.static(range(DOF_CAP)):
        jacobian[r, e] = row[e]
    row_fields[r, 0] = regularization
    row_fields[r, 1] = stabilization
    row_fields[r, 2] = 1.0
    constraint_fields[r, 0] = kind
    constraint_fields[r, 1] = r
    constraint_fields[r, 2] = 1
    constraint_fields[r, 3] = -1
    bounds[r] = bound


@vd.func
def tendon_dense_rows(topology, w, t, positions, dofs):
    """Tendon `t`'s dense rows: a near-rigid limit's two, a soft limit's one only while its length lies past a
    bound (MuJoCo makes no row within them), and its dry friction's."""
    fields = topology.tendon_fields[w, t]
    count = 0
    if fields[TENDON_LIMITED] > 0.5:
        count = 2
        if fields[TENDON_SOFT] != 0.0:
            length = fields[TENDON_OFFSET] + dof_dot(
                topology.tendons[w, t], positions, dofs
            )
            count = 0
            if length < fields[TENDON_LOWER] or length > fields[TENDON_UPPER]:
                count = 1
    if fields[TENDON_FRICTIONLOSS] > 0.0:
        count = count + 1
    return count


# ---- scratch access -------------------------------------------------------------------------------------------------


@vd.func
def load3(view, i, k, w):
    return vd.Vector([view[w, i, k], view[w, i, k + 1], view[w, i, k + 2]])


@vd.func
def pose_rotation(dynamics, i, w):
    poses = dynamics.poses
    return vd.Matrix(
        [
            [poses[w, i, 0], poses[w, i, 1], poses[w, i, 2]],
            [poses[w, i, 3], poses[w, i, 4], poses[w, i, 5]],
            [poses[w, i, 6], poses[w, i, 7], poses[w, i, 8]],
        ]
    )


@vd.func
def pose_origin(dynamics, i, w):
    return load3(dynamics.poses, i, 9, w)


@vd.func
def packed(i, j):
    """Entry (i, j) of a symmetric matrix kept as its packed lower triangle."""
    index = i * (i + 1) // 2 + j
    if j > i:
        index = j * (j + 1) // 2 + i
    return index


# ---- kinematics and dynamics ----------------------------------------------------------------------------------------


@vd.func
def state_vector3(view, w, k):
    return vd.Vector([view[w, k], view[w, k + 1], view[w, k + 2]])


@vd.func
def state_vector4(view, w, k):
    return vd.Vector(
        [view[w, k], view[w, k + 1], view[w, k + 2], view[w, k + 3]]
    )


@vd.func
def joint_transform(state, w, kind, c, frame):
    """A link's rotation and origin in its parent's frame: its rest frame moved by its joint's configuration."""
    axis = frame[0:3]
    rest = quaternion_matrix(frame[6:10])
    motion = vd.tensor.eye(REAL, 3)
    offset = vd.tensor.zeros(REAL, (3,))
    if kind == REVOLUTE:
        motion = axis_angle_matrix(axis, state.q[w, c])
    elif kind == PRISMATIC:
        offset = axis * state.q[w, c]
    elif kind == BALL:
        motion = quaternion_matrix(state_vector4(state.q, w, c))
    elif kind == FREE:
        motion = quaternion_matrix(state_vector4(state.q, w, c))
        offset = state_vector3(state.q, w, c + 4)
    return rest @ motion, frame[3:6] + rest @ offset


@vd.func
def motion_column(kind, k, rest, arm, axis):
    """Motion subspace column `k` of a joint with rest rotation `rest` along world axes, `arm` from its tree's root."""
    turned = rest @ axis
    if kind == BALL or kind == FREE:
        turned = column(rest, 0)
        if k == 1:
            turned = column(rest, 1)
        elif k == 2:
            turned = column(rest, 2)
    s = vd.Vector([turned, vd.cross(arm, turned)])
    if kind == PRISMATIC:
        s = vd.Vector([vd.tensor.zeros(REAL, (3,)), turned])
    elif kind == FREE and k >= 3:
        unit = vd.Vector([1.0, 0.0, 0.0])
        if k == 4:
            unit = vd.Vector([0.0, 1.0, 0.0])
        elif k == 5:
            unit = vd.Vector([0.0, 0.0, 1.0])
        s = vd.Vector([vd.tensor.zeros(REAL, (3,)), unit])
    return s


@vd.func
def motor_drive(actuator, command, position, velocity, h):
    """An actuator's force before its gear, as articulation.cpp's motorForce, and its drive's stiffness over a step
    `h`: a position servo's error taken at the step's end, `position + h velocity`, with `h kp + kv` on the motor's
    speed (`kv` for a velocity servo, 0 for torque or at a limit), so the dynamics put `h gear^2` times it on the
    dof's diagonal and the drive is implicit in the velocity. Explicit, a drive is stable only while
    `h gear^2 kv` is below about twice its dof's inertia: LittleDog's lower legs (4e-5 kg m^2) chattered at
    +-7 rad/s under kv 0.5 at a 2.5 ms substep, bounded only by their effort limit."""
    flags = vd.i32(actuator[ACT_FLAGS] + 0.5)
    value = command
    if (flags & ACT_HAS_RANGE) != 0:
        value = vd.clamp(value, actuator[ACT_LOW], actuator[ACT_HIGH])
    gear = actuator[ACT_GEAR]
    speed = gear * velocity
    mode = vd.i32(actuator[ACT_CONTROL] + 0.5)
    force = value
    slope = REAL(0.0)
    if mode == POSITION_CONTROL:
        length = gear * (position + h * velocity)
        force = actuator[ACT_KP] * (value - length) - actuator[ACT_KV] * speed
        slope = h * actuator[ACT_KP] + actuator[ACT_KV]
    elif mode == VELOCITY_CONTROL:
        force = actuator[ACT_KV] * (value - speed)
        slope = actuator[ACT_KV]
    upper = actuator[ACT_EFFORT]
    lower = -upper
    if (flags & ACT_HAS_DC) != 0:
        back = speed / actuator[ACT_VELOCITY_LIMIT]
        upper = vd.clamp(actuator[ACT_SATURATION] * (1.0 - back), 0.0, upper)
        lower = vd.clamp(actuator[ACT_SATURATION] * (-1.0 - back), lower, 0.0)
    if force <= lower or force >= upper:
        slope = REAL(0.0)
    return vd.clamp(force, lower, upper), h * gear * gear * slope


@vd.kernel(workgroup_size=(LANES, 1, 1))
def predict(
    topology: Topology,
    parameters: Parameters,
    state: State,
    control: Control,
    dynamics: Dynamics,
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    row_start: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    # A link per lane for the kinematics and RNEA, a dof per lane for the motion subspace and the joint forces, a
    # packed entry per lane for A. A link's pose composes the joint transforms on its path, its acceleration sums its
    # path's velocity terms, and a dof's composite inertia and force sum its link's subtree, so within a pass no lane
    # waits on another's result. Links are numbered parents first, so a path in index order runs from its root.
    # Per link its joint's rotation rows and origin in its parent's frame, and its rest rotation along world axes.
    joints = vd.workgroup_storage(REAL, shape=(LINK_CAP, 12))
    rests = vd.workgroup_storage(REAL, shape=(LINK_CAP, 9))
    poses = vd.workgroup_storage(REAL, shape=(LINK_CAP, 12))
    columns = vd.workgroup_storage(REAL, shape=(DOF_CAP, 6))
    twists = vd.workgroup_storage(REAL, shape=(LINK_CAP, 6))
    # Per link the velocity product its joint adds to its acceleration, its spatial inertia about its tree's root
    # (mass, first moment, then the rotational inertia's xx, yy, zz, xy, xz, yz) and its RNEA force.
    terms = vd.workgroup_storage(REAL, shape=(LINK_CAP, 6))
    inertias = vd.workgroup_storage(REAL, shape=(LINK_CAP, 10))
    forces = vd.workgroup_storage(REAL, shape=(LINK_CAP, 6))
    # Per dof its link's composite inertia times its column.
    pushed = vd.workgroup_storage(REAL, shape=(DOF_CAP, 6))
    # A, factored in place as in the solve, then overwritten by L^-1.
    matrix = vd.workgroup_storage(REAL, shape=(DOF_CAP * (DOF_CAP + 1) // 2,))
    # The velocity, the right-hand side `tau - bias`, and L^-1 times it.
    vectors = vd.workgroup_storage(REAL, shape=(3, DOF_CAP))
    lane = vd.i32(local[0])
    if (
        vd.workgroup_uniform(launch_links(topology, count, row_start, group[0]))
        > 0
    ):
        w = row_start + group[0]
        row_links, row_dofs, unused_configs, unused_loops = row_sizes(
            topology, w
        )
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        tendons = vd.workgroup_uniform(topology.sizes[w, SIZE_TENDONS])
        triangle = dofs * (dofs + 1) // 2
        h = settings[SET_STEP]
        dof_link, dof_end = dof_paths(topology, w, dofs)
        if lane < links:
            joint = topology.joints[w, lane]
            rotation, origin = joint_transform(
                state, w, joint[1], joint[3], topology.frames[w, lane]
            )
            for r in vd.static(range(3)):
                for k in vd.static(range(3)):
                    joints[lane, 3 * r + k] = rotation[r, k]
                joints[lane, 9 + r] = origin[r]
        if lane < dofs:
            vectors[0, lane] = state.v[w, lane]
        vd.workgroup_barrier()

        if lane < links:
            rotation = vd.tensor.eye(REAL, 3)
            position = vd.tensor.zeros(REAL, (3,))
            parent_rotation = vd.tensor.eye(REAL, 3)
            for j in range(lane + 1):
                if lane < j + topology.spans[w, j]:
                    parent_rotation = rotation
                    position = position + rotation @ vd.Vector(
                        [joints[j, 9], joints[j, 10], joints[j, 11]]
                    )
                    rotation = rotation @ vd.Matrix(
                        [
                            [joints[j, 0], joints[j, 1], joints[j, 2]],
                            [joints[j, 3], joints[j, 4], joints[j, 5]],
                            [joints[j, 6], joints[j, 7], joints[j, 8]],
                        ]
                    )
            rest = parent_rotation @ quaternion_matrix(
                topology.frames[w, lane][6:10]
            )
            for r in vd.static(range(3)):
                for k in vd.static(range(3)):
                    poses[lane, 3 * r + k] = rotation[r, k]
                    rests[lane, 3 * r + k] = rest[r, k]
                    dynamics.poses[w, lane, 3 * r + k] = rotation[r, k]
                poses[lane, 9 + r] = position[r]
                dynamics.poses[w, lane, 9 + r] = position[r]
        vd.workgroup_barrier()

        if lane < dofs:
            link = topology.dof_links[w, lane]
            joint = topology.joints[w, link]
            rest = vd.Matrix(
                [
                    [rests[link, 0], rests[link, 1], rests[link, 2]],
                    [rests[link, 3], rests[link, 4], rests[link, 5]],
                    [rests[link, 6], rests[link, 7], rests[link, 8]],
                ]
            )
            root = joint[4]
            arm = vd.Vector(
                [
                    poses[link, 9] - poses[root, 9],
                    poses[link, 10] - poses[root, 10],
                    poses[link, 11] - poses[root, 11],
                ]
            )
            s = motion_column(
                joint[1],
                lane - joint[2],
                rest,
                arm,
                topology.frames[w, link][0:3],
            )
            for e in vd.static(range(6)):
                columns[lane, e] = s[e]
                dynamics.columns[w, lane, e] = s[e]
        vd.workgroup_barrier()

        # By link: its twist, and its spatial inertia about its tree's root.
        twist = vd.tensor.zeros(REAL, (6,))
        center = vd.tensor.zeros(REAL, (3,))
        if lane < links:
            for e in vd.static(range(DOF_CAP)):
                if moves(dof_link, dof_end, e, lane):
                    twist = twist + vectors[0, e] * vd.Vector(
                        [
                            columns[e, 0],
                            columns[e, 1],
                            columns[e, 2],
                            columns[e, 3],
                            columns[e, 4],
                            columns[e, 5],
                        ]
                    )
            for e in vd.static(range(6)):
                twists[lane, e] = twist[e]
            inertia = parameters.inertia[w, lane]
            mass = inertia[0]
            rotation = vd.Matrix(
                [
                    [poses[lane, 0], poses[lane, 1], poses[lane, 2]],
                    [poses[lane, 3], poses[lane, 4], poses[lane, 5]],
                    [poses[lane, 6], poses[lane, 7], poses[lane, 8]],
                ]
            )
            root = topology.joints[w, lane, 4]
            arm = vd.Vector(
                [
                    poses[lane, 9] - poses[root, 9],
                    poses[lane, 10] - poses[root, 10],
                    poses[lane, 11] - poses[root, 11],
                ]
            )
            center = arm + rotation @ inertia[1:4]
            local_inertia = vd.Matrix(
                [
                    [inertia[4], inertia[7], inertia[8]],
                    [inertia[7], inertia[5], inertia[9]],
                    [inertia[8], inertia[9], inertia[6]],
                ]
            )
            moment = mass * center
            rotational = shifted_inertia(
                mass, center, congruent(rotation, local_inertia)
            )
            inertias[lane, 0] = mass
            for e in vd.static(range(3)):
                inertias[lane, 1 + e] = moment[e]
                inertias[lane, 4 + e] = rotational[e, e]
            inertias[lane, 7] = rotational[0, 1]
            inertias[lane, 8] = rotational[0, 2]
            inertias[lane, 9] = rotational[1, 2]
        vd.workgroup_barrier()

        # By link: the velocity product its joint adds, `v_parent x (v - v_parent)`, plus a free joint's
        # `omega x v` of its origin's velocity about the root.
        if lane < links:
            joint = topology.joints[w, lane]
            parent = joint[0]
            parent_twist = vd.tensor.zeros(REAL, (6,))
            if parent >= 0:
                parent_twist = vd.Vector(
                    [
                        twists[parent, 0],
                        twists[parent, 1],
                        twists[parent, 2],
                        twists[parent, 3],
                        twists[parent, 4],
                        twists[parent, 5],
                    ]
                )
            term = motion_cross(parent_twist, twist - parent_twist)
            if joint[1] == FREE:
                d = joint[2]
                spin = vd.Vector(
                    [vectors[0, d], vectors[0, d + 1], vectors[0, d + 2]]
                )
                velocity = vd.Vector(
                    [vectors[0, d + 3], vectors[0, d + 4], vectors[0, d + 5]]
                )
                term = term + vd.Vector(
                    [vd.tensor.zeros(REAL, (3,)), vd.cross(velocity, spin)]
                )
            for e in vd.static(range(6)):
                terms[lane, e] = term[e]
        vd.workgroup_barrier()

        # By link: RNEA's force at zero joint accelerations.
        if lane < links:
            acceleration = vd.Vector(
                [vd.tensor.zeros(REAL, (3,)), -parameters.gravity[w]]
            )
            for j in range(lane + 1):
                if lane < j + topology.spans[w, j]:
                    acceleration = acceleration + vd.Vector(
                        [
                            terms[j, 0],
                            terms[j, 1],
                            terms[j, 2],
                            terms[j, 3],
                            terms[j, 4],
                            terms[j, 5],
                        ]
                    )
            mass = inertias[lane, 0]
            moment = vd.Vector(
                [inertias[lane, 1], inertias[lane, 2], inertias[lane, 3]]
            )
            rotational = vd.Matrix(
                [
                    [inertias[lane, 4], inertias[lane, 7], inertias[lane, 8]],
                    [inertias[lane, 7], inertias[lane, 5], inertias[lane, 9]],
                    [inertias[lane, 8], inertias[lane, 9], inertias[lane, 6]],
                ]
            )
            momentum = inertia_times(
                mass, moment, rotational, twist[0:3], twist[3:6]
            )
            force = inertia_times(
                mass, moment, rotational, acceleration[0:3], acceleration[3:6]
            )
            force = force + force_cross(twist, momentum)
            wrench = control.wrench[w, lane]
            force = force - vd.Vector(
                [wrench[0:3] + vd.cross(center, wrench[3:6]), wrench[3:6]]
            )
            for e in vd.static(range(6)):
                forces[lane, e] = force[e]
        vd.workgroup_barrier()

        # By dof: its link's composite inertia times its column, and the right-hand side: joint damping (implicit),
        # springs and actuators less the subtree's bias force along the column.
        if lane < dofs:
            link = topology.dof_links[w, lane]
            composite = vd.tensor.zeros(REAL, (10,))
            subtree_force = vd.tensor.zeros(REAL, (6,))
            for j in range(link, link + topology.spans[w, link]):
                for e in vd.static(range(10)):
                    composite = composite.at[e].add(inertias[j, e])
                for e in vd.static(range(6)):
                    subtree_force = subtree_force.at[e].add(forces[j, e])
            s = vd.Vector(
                [
                    columns[lane, 0],
                    columns[lane, 1],
                    columns[lane, 2],
                    columns[lane, 3],
                    columns[lane, 4],
                    columns[lane, 5],
                ]
            )
            rotational = vd.Matrix(
                [
                    [composite[4], composite[7], composite[8]],
                    [composite[7], composite[5], composite[9]],
                    [composite[8], composite[9], composite[6]],
                ]
            )
            push = inertia_times(
                composite[0], composite[1:4], rotational, s[0:3], s[3:6]
            )
            for e in vd.static(range(6)):
                pushed[lane, e] = push[e]
            joint = topology.joints[w, link]
            parameter = parameters.dofs[w, lane]
            velocity = vectors[0, lane]
            force = control.force[w, lane] - parameter[DOF_DAMPING] * velocity
            # The tendons' springs (explicit, toward their dead band) and dampers (implicit, as MuJoCo's
            # implicitfast takes them), along each tendon's coefficients.
            if tendons > 0:
                positions = dof_positions(topology, state, w, dofs)
                rates = vd.tensor.zeros(REAL, (DOF_CAP,))
                for e in vd.static(range(DOF_CAP)):
                    if e < dofs:
                        rates = rates.at[e].set(vectors[0, e])
                for t in range(tendons):
                    coefficient = topology.tendons[w, t, lane]
                    if coefficient != 0.0:
                        fields = topology.tendon_fields[w, t]
                        length = fields[TENDON_OFFSET] + dof_dot(
                            topology.tendons[w, t], positions, dofs
                        )
                        tension = -fields[TENDON_DAMPING] * dof_dot(
                            topology.tendons[w, t], rates, dofs
                        )
                        if length > fields[TENDON_SPRING_HIGH]:
                            tension = tension - fields[TENDON_STIFFNESS] * (
                                length - fields[TENDON_SPRING_HIGH]
                            )
                        elif length < fields[TENDON_SPRING_LOW]:
                            tension = tension - fields[TENDON_STIFFNESS] * (
                                length - fields[TENDON_SPRING_LOW]
                            )
                        force = force + coefficient * tension
            applied = REAL(0.0)
            stiffness = REAL(0.0)
            if joint[1] == REVOLUTE or joint[1] == PRISMATIC:
                position = state.q[w, joint[3]]
                force = force - parameter[DOF_STIFFNESS] * (
                    position - parameter[DOF_SPRINGREF]
                )
                actuator = parameters.actuators[w, lane]
                if actuator[ACT_CONTROL] > 0.5:
                    command = control.command[w, lane]
                    if control.delay[w] > 0.5 * h:
                        command = control.previous[w, lane]
                    motor, stiffness = motor_drive(
                        actuator,
                        command,
                        position,
                        velocity,
                        h,
                    )
                    applied = actuator[ACT_GEAR] * motor
                    force = force + applied
            vectors[1, lane] = force - vd.dot(s, subtree_force)
            # Free until L^-1 times the right-hand side; the CRBA reads the drive's stiffness from it.
            vectors[2, lane] = stiffness
            dynamics.applied[w, lane] = applied
        vd.workgroup_barrier()
        # After the barrier, as every dof's lane read the delay above.
        if lane == 0:
            control.delay[w] = vd.max(control.delay[w] - h, REAL(0.0))

        # CRBA by the lane's packed entries: A[i, j] = s_j^T Ic s_i when dof j's link is on dof i's link's path, plus
        # armature, implicit damping and the drives' stiffness on the diagonal.
        entry_rows = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        entry_columns = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        for slot in vd.static(
            range((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES)
        ):
            k = lane + slot * LANES
            i = 0
            while (i + 1) * (i + 2) // 2 <= k:
                i = i + 1
            entry_rows = entry_rows.at[slot].set(i)
            entry_columns = entry_columns.at[slot].set(k - i * (i + 1) // 2)
            if k < triangle:
                j = k - i * (i + 1) // 2
                value = REAL(0.0)
                link_i = topology.dof_links[w, i]
                link_j = topology.dof_links[w, j]
                # A tendon's implicit damping `h b c c^T` keeps only M's entries, as MuJoCo's implicitfast does: a
                # damper across two trees, or two branches, is implicit on each dof alone.
                if (
                    link_j <= link_i
                    and link_i < link_j + topology.spans[w, link_j]
                ):
                    for e in vd.static(range(6)):
                        value = value + columns[j, e] * pushed[i, e]
                    for t in range(tendons):
                        value = value + (
                            h
                            * topology.tendon_fields[w, t, TENDON_DAMPING]
                            * topology.tendons[w, t, i]
                            * topology.tendons[w, t, j]
                        )
                if i == j:
                    value = (
                        value
                        + parameters.dofs[w, i, DOF_ARMATURE]
                        + h * parameters.dofs[w, i, DOF_DAMPING]
                        + vectors[2, i]
                    )
                matrix[k] = value
        for k in range(lane, triangle, LANES):
            dynamics.mass[w, k] = matrix[k]
        vd.workgroup_barrier()

        # A = L D L^T in place, as the solve factors its Hessian: column `col` keeps `D[col] L[i, col]`, the diagonal
        # keeps D.
        for col in range(dofs):
            inverse_pivot = 1.0 / matrix[col * (col + 3) // 2]
            for slot in vd.static(
                range((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES)
            ):
                k = lane + slot * LANES
                j = entry_columns[slot]
                if k < triangle and j > col:
                    i = entry_rows[slot]
                    matrix[k] = (
                        matrix[k]
                        - matrix[i * (i + 1) // 2 + col]
                        * inverse_pivot
                        * matrix[j * (j + 1) // 2 + col]
                    )
            vd.workgroup_barrier()

        # Column `lane` of L^-1 = D^-1/2 Lu^-1 for the unit factor Lu: `u = Lu^-1 e_lane`, carried as `u / D`, since
        # the stored column is `D Lu`. A lane reads the factor's columns from its own on, so it holds its column of
        # L^-1 until every lane has read the factor, then writes it over the factor's.
        column = vd.tensor.zeros(REAL, (DOF_CAP,))
        if lane < dofs:
            scaled = vd.tensor.zeros(REAL, (DOF_CAP,))
            for i in vd.static(range(DOF_CAP)):
                if i < dofs:
                    u = REAL(0.0)
                    if i == lane:
                        u = REAL(1.0)
                    for j in vd.static(range(i)):
                        u = u - matrix[i * (i + 1) // 2 + j] * scaled[j]
                    pivot = matrix[i * (i + 3) // 2]
                    scaled = scaled.at[i].set(u / pivot)
                    column = column.at[i].set(u / vd.sqrt(pivot))
        vd.workgroup_barrier()
        if lane < dofs:
            for i in vd.static(range(DOF_CAP)):
                if i >= lane and i < dofs:
                    matrix[i * (i + 1) // 2 + lane] = column[i]
        vd.workgroup_barrier()

        # v* = v + h A^-1 rhs = v + h L^-T (L^-1 rhs), a row of L^-1 then a column per lane.
        if lane < dofs:
            product = REAL(0.0)
            for j in vd.static(range(DOF_CAP)):
                if j <= lane:
                    product = (
                        product
                        + matrix[lane * (lane + 1) // 2 + j] * vectors[1, j]
                    )
            vectors[2, lane] = product
        vd.workgroup_barrier()
        if lane < dofs:
            product = REAL(0.0)
            for i in vd.static(range(DOF_CAP)):
                if i >= lane and i < dofs:
                    product = (
                        product
                        + matrix[i * (i + 1) // 2 + lane] * vectors[2, i]
                    )
            dynamics.free[w, lane] = vectors[0, lane] + h * product
        for k in range(lane, triangle, LANES):
            dynamics.inverse[w, k] = matrix[k]


# ---- constraints ----------------------------------------------------------------------------------------------------


@vd.func
def combined(a, b, mode_a, mode_b, priority_a, priority_b):
    """The later of two combine modes applied to `a` and `b`, or the value of the higher priority's material."""
    mode = vd.max(vd.i32(mode_a + 0.5), vd.i32(mode_b + 0.5))
    value = 0.5 * (a + b)
    if mode == COMBINE_MIN:
        value = vd.min(a, b)
    elif mode == COMBINE_MAX:
        value = vd.max(a, b)
    elif mode == COMBINE_MULTIPLY:
        value = a * b
    if priority_a > priority_b:
        value = a
    elif priority_b > priority_a:
        value = b
    return value


@vd.kernel(workgroup_size=(LANES, 1, 1))
def constrain(
    topology: Topology,
    parameters: Parameters,
    state: State,
    dynamics: Dynamics,
    rows: Rows,
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    row_start: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    # The row's constraints are built in its workgroup's storage, a dof per lane placed by the lanes' prefix sums,
    # and copied out a row per lane: a store at a row a lane found by counting is not provably its own. With
    # predict's L^-1, `row A^-1 row^T = |L^-1 row|^2` is a product rather than a chain of divisions.
    columns = vd.workgroup_storage(REAL, shape=(DOF_CAP, 6))
    inverse = vd.workgroup_storage(REAL, shape=(DOF_CAP * (DOF_CAP + 1) // 2,))
    jacobian = vd.workgroup_storage(REAL, shape=(DENSE_ROWS, DOF_CAP))
    row_fields = vd.workgroup_storage(REAL, shape=(ROWS, 3))
    constraint_fields = vd.workgroup_storage(vd.i32, shape=(CONSTRAINTS, 4))
    bounds = vd.workgroup_storage(REAL, shape=(CONSTRAINTS,))
    # Per lane the constraints it adds.
    tallies = vd.workgroup_storage(vd.i32, shape=(LANES,))
    lane = vd.i32(local[0])
    if (
        vd.workgroup_uniform(launch_links(topology, count, row_start, group[0]))
        > 0
    ):
        w = row_start + group[0]
        unused_links, row_dofs, unused_configs, row_loops = row_sizes(
            topology, w
        )
        dofs = vd.workgroup_uniform(row_dofs)
        loops = vd.workgroup_uniform(row_loops)
        h = settings[SET_STEP]
        dissipation_rigid = h * INVERSE_PI
        for x in range(lane, dofs * 6, LANES):
            columns[x // 6, x % 6] = dynamics.columns[w, x // 6, x % 6]
        dof_link, dof_end = dof_paths(topology, w, dofs)
        for k in range(lane, dofs * (dofs + 1) // 2, LANES):
            inverse[k] = dynamics.inverse[w, k]
        vd.workgroup_barrier()
        # The dense rows, on lane 0, each its own constraint: the loop closures' equality rows on the cut joint's
        # relative motion, the couplings' equality rows, then the tendons' limit and dry friction rows. Each is
        # near-rigid, or MuJoCo's soft row where its soft constraint has a solref.
        couplings = vd.workgroup_uniform(topology.sizes[w, SIZE_COUPLINGS])
        tendons = vd.workgroup_uniform(topology.sizes[w, SIZE_TENDONS])
        positions = dof_positions(topology, state, w, dofs)
        dense_count = couplings
        for k in range(loops):
            loop_rows = 3
            if topology.loops[w, k, 0] == LOOP_REVOLUTE:
                loop_rows = 5
            elif topology.loops[w, k, 0] == WELD:
                loop_rows = 6
            dense_count = dense_count + loop_rows
        for t in range(tendons):
            dense_count = dense_count + tendon_dense_rows(
                topology, w, t, positions, dofs
            )
        dense_count = vd.workgroup_uniform(dense_count)
        if lane == 0:
            zero3 = vd.tensor.zeros(REAL, (3,))
            eye = vd.tensor.eye(REAL, 3)
            velocity = vd.tensor.zeros(REAL, (DOF_CAP,))
            for e in vd.static(range(DOF_CAP)):
                if e < dofs:
                    velocity = velocity.at[e].set(state.v[w, e])
            r = 0
            for k in range(loops):
                loop = topology.loops[w, k]
                loop_frames = topology.loop_frames[w, k]
                link_a = loop[1]
                link_b = loop[2]
                rotation_a = pose_rotation(
                    dynamics, link_a, w
                ) @ quaternion_matrix(loop_frames[3:7])
                position_a = (
                    pose_origin(dynamics, link_a, w)
                    + pose_rotation(dynamics, link_a, w) @ loop_frames[0:3]
                )
                arm_a = position_a - pose_origin(
                    dynamics, topology.joints[w, link_a, 4], w
                )
                rotation_b = quaternion_matrix(loop_frames[10:14])
                position_b = loop_frames[7:10]
                arm_b = zero3
                if link_b >= 0:
                    rotation_b = pose_rotation(dynamics, link_b, w) @ rotation_b
                    position_b = (
                        pose_origin(dynamics, link_b, w)
                        + pose_rotation(dynamics, link_b, w) @ loop_frames[7:10]
                    )
                    arm_b = position_b - pose_origin(
                        dynamics, topology.joints[w, link_b, 4], w
                    )
                errors = vd.tensor.zeros(REAL, (6,))
                loop_rows = 3
                delta = position_a - position_b
                for axis in vd.static(range(3)):
                    errors = errors.at[axis].set(delta[axis])
                xa = column(rotation_a, 0)
                ya = column(rotation_a, 1)
                xb = column(rotation_b, 0)
                yb = column(rotation_b, 1)
                zb = column(rotation_b, 2)
                if loop[0] == LOOP_REVOLUTE or loop[0] == WELD:
                    errors = errors.at[3].set(vd.dot(zb, ya))
                    errors = errors.at[4].set(-vd.dot(zb, xa))
                    loop_rows = 5
                if loop[0] == WELD:
                    errors = errors.at[5].set(
                        0.5 * (vd.dot(yb, xa) - vd.dot(xb, ya))
                    )
                    loop_rows = 6
                soft_loop = loop_frames[LOOP_SOFT] != 0.0
                # MuJoCo takes one impedance for all of a connect's or weld's rows, at their errors' norm.
                depth = REAL(0.0)
                for q in vd.static(range(6)):
                    if q < loop_rows:
                        part = errors[q]
                        if q >= 3 and soft_loop:
                            part = 0.5 * part
                        depth = depth + part * part
                depth = vd.sqrt(depth)
                for q in vd.static(range(6)):
                    if q < loop_rows:
                        linear = zero3
                        angular = zero3
                        # A soft loop's rotation rows are MuJoCo's weld rows, on the relative rotation's quaternion,
                        # about half its angle: R takes the unscaled reference weight, so the scale is not free.
                        scale = REAL(1.0)
                        if q < 3:
                            linear = eye[q % 3]
                        else:
                            angular = column(rotation_a, q % 3)
                            if soft_loop:
                                scale = REAL(0.5)
                        row = vd.tensor.zeros(REAL, (DOF_CAP,))
                        for e in vd.static(range(DOF_CAP)):
                            spin = vd.Vector(
                                [columns[e, 0], columns[e, 1], columns[e, 2]]
                            )
                            along = vd.Vector(
                                [columns[e, 3], columns[e, 4], columns[e, 5]]
                            )
                            value = REAL(0.0)
                            if moves(dof_link, dof_end, e, link_a):
                                value = (
                                    value
                                    + vd.dot(
                                        linear, along + vd.cross(spin, arm_a)
                                    )
                                    + vd.dot(angular, spin)
                                )
                            if moves(dof_link, dof_end, e, link_b):
                                value = (
                                    value
                                    - vd.dot(
                                        linear, along + vd.cross(spin, arm_b)
                                    )
                                    - vd.dot(angular, spin)
                                )
                            row = row.at[e].set(scale * value)
                        # MuJoCo weighs a connect's and a weld's position rows by the bodies' translational
                        # weights, a weld's rotation rows by their rotational ones.
                        weight = topology.weights[w, link_a, min(q // 3, 1)]
                        if link_b >= 0:
                            weight = (
                                weight
                                + topology.weights[w, link_b, min(q // 3, 1)]
                            )
                        regularization, stabilization = dense_terms(
                            loop_frames[LOOP_SOFT : LOOP_SOFT + SOFT_FIELDS],
                            scale * errors[q],
                            depth,
                            dof_dot(row, velocity, dofs),
                            delassus(inverse, row, dofs),
                            weight,
                            h,
                        )
                        put_dense_row(
                            jacobian,
                            row_fields,
                            constraint_fields,
                            bounds,
                            r,
                            row,
                            EQUALITY,
                            regularization,
                            stabilization,
                            REAL(0.0),
                        )
                        r = r + 1
            # A coupling holds `first . q - poly(second . q)` at 0, its row the gradient of that.
            for k in range(couplings):
                sides = topology.couplings[w, k]
                fields = topology.coupling_fields[w, k]
                x = dof_dot(sides[1], positions, dofs)
                value, slope = polynomial(fields, x)
                row = vd.tensor.zeros(REAL, (DOF_CAP,))
                for e in vd.static(range(DOF_CAP)):
                    if e < dofs:
                        row = row.at[e].set(sides[0, e] - slope * sides[1, e])
                error = dof_dot(sides[0], positions, dofs) - value
                regularization, stabilization = dense_terms(
                    fields[COUPLING_SOFT : COUPLING_SOFT + SOFT_FIELDS],
                    error,
                    vd.abs(error),
                    dof_dot(row, velocity, dofs),
                    delassus(inverse, row, dofs),
                    fields[COUPLING_WEIGHT],
                    h,
                )
                put_dense_row(
                    jacobian,
                    row_fields,
                    constraint_fields,
                    bounds,
                    r,
                    row,
                    EQUALITY,
                    regularization,
                    stabilization,
                    REAL(0.0),
                )
                r = r + 1
            # A limit's rows push the length back within its bounds, `sign (L - bound) >= 0`, as a joint stop's do.
            for t in range(tendons):
                fields = topology.tendon_fields[w, t]
                coefficients = vd.tensor.zeros(REAL, (DOF_CAP,))
                for e in vd.static(range(DOF_CAP)):
                    if e < dofs:
                        coefficients = coefficients.at[e].set(
                            topology.tendons[w, t, e]
                        )
                length = fields[TENDON_OFFSET] + dof_dot(
                    coefficients, positions, dofs
                )
                mass = delassus(inverse, coefficients, dofs)
                speed = dof_dot(coefficients, velocity, dofs)
                soft = fields[TENDON_SOFT : TENDON_SOFT + SOFT_FIELDS]
                if fields[TENDON_LIMITED] > 0.5:
                    gaps = vd.Vector(
                        [
                            length - fields[TENDON_LOWER],
                            fields[TENDON_UPPER] - length,
                        ]
                    )
                    for side in vd.static(range(2)):
                        sign = 1.0 - 2.0 * side
                        if soft[0] == 0.0 or gaps[side] < 0.0:
                            regularization, stabilization = dense_terms(
                                soft,
                                gaps[side],
                                vd.abs(gaps[side]),
                                sign * speed,
                                mass,
                                fields[TENDON_WEIGHT],
                                h,
                            )
                            put_dense_row(
                                jacobian,
                                row_fields,
                                constraint_fields,
                                bounds,
                                r,
                                sign * coefficients,
                                NON_NEGATIVE,
                                regularization,
                                stabilization,
                                REAL(0.0),
                            )
                            r = r + 1
                if fields[TENDON_FRICTIONLOSS] > 0.0:
                    put_dense_row(
                        jacobian,
                        row_fields,
                        constraint_fields,
                        bounds,
                        r,
                        coefficients,
                        INTERVAL,
                        FRICTION_REGULARIZATION
                        * vd.max(mass, LOOP_DELASSUS_FLOOR),
                        REAL(0.0),
                        h * fields[TENDON_FRICTIONLOSS],
                    )
                    r = r + 1
        constraint_total = dense_count
        row_total = dense_count
        dense_total = row_total

        # Joint stops on every finite side, and dry friction, a dof per lane, on its one coordinate each.
        added = 0
        if lane < dofs:
            parameter = parameters.dofs[w, lane]
            if parameter[DOF_LIMITED] > 0.5:
                added = 2
            if parameter[DOF_FRICTIONLOSS] > 0.0:
                added = added + 1
        tallies[lane] = added
        vd.workgroup_barrier()
        before = 0
        coordinate_total = 0
        for other in vd.static(range(LANES)):
            if other < lane:
                before = before + tallies[other]
            coordinate_total = coordinate_total + tallies[other]
        if added > 0:
            parameter = parameters.dofs[w, lane]
            inverse_mass = REAL(0.0)
            for i in vd.static(range(DOF_CAP)):
                if i >= lane and i < dofs:
                    inverse_mass = (
                        inverse_mass
                        + inverse[i * (i + 1) // 2 + lane]
                        * inverse[i * (i + 1) // 2 + lane]
                    )
            c = constraint_total + before
            r = row_total + before
            if parameter[DOF_LIMITED] > 0.5:
                position = state.q[
                    w, topology.joints[w, topology.dof_links[w, lane], 3]
                ]
                stop_r = NEAR_RIGID_SCALE * inverse_mass
                gaps = vd.Vector(
                    [
                        position - parameter[DOF_LOWER],
                        parameter[DOF_UPPER] - position,
                    ]
                )
                for side in vd.static(range(2)):
                    row_fields[r + side, 0] = stop_r
                    row_fields[r + side, 1] = -gaps[side] / (
                        h + dissipation_rigid
                    )
                    row_fields[r + side, 2] = 1.0 - 2.0 * side
                    constraint_fields[c + side, 0] = NON_NEGATIVE
                    constraint_fields[c + side, 1] = r + side
                    constraint_fields[c + side, 2] = 1
                    constraint_fields[c + side, 3] = lane
                    bounds[c + side] = 0.0
                c = c + 2
                r = r + 2
            if parameter[DOF_FRICTIONLOSS] > 0.0:
                row_fields[r, 0] = FRICTION_REGULARIZATION * inverse_mass
                row_fields[r, 1] = 0.0
                row_fields[r, 2] = 1.0
                constraint_fields[c, 0] = INTERVAL
                constraint_fields[c, 1] = r
                constraint_fields[c, 2] = 1
                constraint_fields[c, 3] = lane
                bounds[c] = h * parameter[DOF_FRICTIONLOSS]
        constraint_total = vd.workgroup_uniform(
            constraint_total + coordinate_total
        )
        row_total = vd.workgroup_uniform(row_total + coordinate_total)
        vd.workgroup_barrier()

        for r in range(lane, dense_total, LANES):
            for e in vd.static(range(DOF_CAP)):
                rows.jacobian[w, r, e] = jacobian[r, e]
        for r in range(lane, row_total, LANES):
            for f in vd.static(range(3)):
                rows.rows[w, r, f] = row_fields[r, f]
        for c in range(lane, constraint_total, LANES):
            for f in vd.static(range(4)):
                rows.constraints[w, c, f] = constraint_fields[c, f]
            rows.bounds[w, c] = bounds[c]
        if lane == 0:
            rows.counts[w, 0] = constraint_total
            rows.counts[w, 1] = row_total
            rows.coupled[w] = 0


# ---- solve ----------------------------------------------------------------------------------------------------------


@vd.func
def project(kind, size, y, r, bound):
    """A constraint's impulse `P(y)` in the norm of its regularization `r`, and `G = dP/dy R^-1`; rows past `size`
    are padding with `y = 0` and `r = 1`."""
    impulse = vd.tensor.zeros(REAL, (CONE_SIZE,))
    hessian = vd.tensor.zeros(REAL, (CONE_SIZE, CONE_SIZE))
    if kind == CONE:
        root = vd.tensor.zeros(REAL, (CONE_SIZE,))
        for i in vd.static(range(CONE_SIZE)):
            root = root.at[i].set(vd.sqrt(r[i]))
        scaled = y * root
        mu = bound * vd.sqrt(r[1] / r[0])
        normal = scaled[0]
        slip_squared = REAL(0.0)
        for i in vd.static(range(1, CONE_SIZE)):
            slip_squared = slip_squared + scaled[i] * scaled[i]
        slip = vd.sqrt(slip_squared)
        projected = vd.tensor.zeros(REAL, (CONE_SIZE,))
        derivative = vd.tensor.zeros(REAL, (CONE_SIZE, CONE_SIZE))
        if slip <= mu * normal:
            projected = scaled
            derivative = vd.tensor.eye(REAL, CONE_SIZE)
        elif mu * slip > -normal:
            direction = scaled / slip
            direction = direction.at[0].set(0.0)
            denominator = 1.0 + mu * mu
            pressed = (normal + mu * slip) / denominator
            projected = mu * pressed * direction
            projected = projected.at[0].set(pressed)
            sliding = mu * pressed / slip
            for i in vd.static(range(CONE_SIZE)):
                for j in vd.static(range(CONE_SIZE)):
                    value = REAL(0.0)
                    if i == 0 and j == 0:
                        value = 1.0 / denominator
                    elif i == 0:
                        value = mu * direction[j] / denominator
                    elif j == 0:
                        value = mu * direction[i] / denominator
                    else:
                        value = (
                            (mu * mu / denominator - sliding)
                            * direction[i]
                            * direction[j]
                        )
                        if i == j:
                            value = value + sliding
                    derivative = derivative.at[i, j].set(value)
        for i in vd.static(range(CONE_SIZE)):
            impulse = impulse.at[i].set(projected[i] / root[i])
            for j in vd.static(range(CONE_SIZE)):
                hessian = hessian.at[i, j].set(
                    derivative[i, j] / (root[i] * root[j])
                )
    elif kind == NON_NEGATIVE:
        if y[0] > 0.0:
            impulse = impulse.at[0].set(y[0])
            hessian = hessian.at[0, 0].set(1.0 / r[0])
    elif kind == INTERVAL:
        if vd.abs(y[0]) < bound:
            impulse = impulse.at[0].set(y[0])
            hessian = hessian.at[0, 0].set(1.0 / r[0])
        else:
            impulse = impulse.at[0].set(bound if y[0] >= 0.0 else -bound)
    else:
        impulse = impulse.at[0].set(y[0])
        hessian = hessian.at[0, 0].set(1.0 / r[0])
    return impulse, hessian


@vd.func
def constraint_terms(
    kind, size, bound, velocities, regularizations, stabilizations
):
    """The constraint's impulse and `G` from its rows' velocities, regularizations and stabilizations, padded to the
    cone size with 0, 1 and 0, through `y = R^-1 (stabilization - vc)`."""
    return project(
        kind,
        size,
        (stabilizations - velocities) / regularizations,
        regularizations,
        bound,
    )


@vd.func
def search_advance(
    attempt,
    first_derivative,
    second_derivative,
    slope,
    search_tolerance,
    trial,
    step,
    low,
    high,
):
    """One iteration of the exact line search, a safeguarded Newton search for the root of the cost's derivative
    along the direction, from the derivatives at `trial`: the next trial, the step so far, the bracket and whether to
    go on. The first trial is the longest step, then 1."""
    searching = True
    if attempt == 0:
        if first_derivative <= 0.0:
            step = REAL(SEARCH_MAX_STEP)
            searching = False
        else:
            trial = REAL(1.0)
    else:
        step = trial
        if vd.abs(first_derivative) <= search_tolerance * vd.abs(slope):
            searching = False
        else:
            if first_derivative < 0.0:
                low = trial
            else:
                high = trial
            newton = low - 1.0
            if second_derivative > 0.0:
                newton = trial - first_derivative / second_derivative
            if newton > low and newton < high:
                trial = newton
            else:
                trial = 0.5 * (low + high)
            step = trial
            searching = high - low > search_tolerance * SEARCH_MAX_STEP
    return trial, step, low, high, searching


# The solve's dof vectors and row values in workgroup storage.
V = 0
FREE_VELOCITY = 1
GRADIENT = 2
SOLVED = 3
DIRECTION = 4
COORDINATE_DIAGONAL = 5
VELOCITY = 0
CHANGE = 1
IMPULSE = 2
REGULARIZATION = 3
STABILIZATION = 4
SIGN = 5


@vd.kernel(workgroup_size=(LANES, 1, 1))
def solve(
    topology: Topology,
    state: State,
    dynamics: Dynamics,
    rows: Rows,
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    row_start: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    # The row's Newton system, shared by its lanes: the packed lower triangle of the Hessian, factored in place;
    # the dof vectors; per row its velocity, its change along the direction, its impulse and its fields;
    # per constraint its G, of its one row; and the lanes' partial sums. A barrier separates every pass that writes
    # one of them from the next that reads it.
    hessian = vd.workgroup_storage(REAL, shape=(DOF_CAP * (DOF_CAP + 1) // 2,))
    vectors = vd.workgroup_storage(REAL, shape=(6, DOF_CAP))
    row_values = vd.workgroup_storage(REAL, shape=(6, ROWS + 1))
    scalars = vd.workgroup_storage(REAL, shape=(CONSTRAINTS + 1,))
    partials = vd.workgroup_storage(REAL, shape=(3, LANES))
    # The constraints' fields and bounds, and the count of dense rows followed by their constraints.
    info = vd.workgroup_storage(vd.i32, shape=(CONSTRAINTS + 1, 4))
    limits = vd.workgroup_storage(REAL, shape=(CONSTRAINTS + 1,))
    dense = vd.workgroup_storage(vd.i32, shape=(CONSTRAINTS + 2,))
    # The dense rows, read by loops whose every trip would otherwise wait on global memory; the mass matrix is read
    # only by unrolled loops, so it stays in global memory.
    jacobian = vd.workgroup_storage(REAL, shape=(DENSE_ROWS, DOF_CAP))
    configuration = vd.workgroup_storage(REAL, shape=(CONFIGS,))
    lane = vd.i32(local[0])
    if (
        vd.workgroup_uniform(launch_links(topology, count, row_start, group[0]))
        > 0
    ):
        w = row_start + group[0]
        row_links, row_dofs, row_configs, unused_loops = row_sizes(topology, w)
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        configs = vd.workgroup_uniform(row_configs)
        triangle = dofs * (dofs + 1) // 2
        h = settings[SET_STEP]
        # A coupled row's velocity, in `state.v` and so in V, is already solved and its impulses are written, so it
        # stages no rows and only integrates.
        coupled = vd.workgroup_uniform(rows.coupled[w]) != 0
        # The lane's packed triangle entries `lane + slot * LANES`, by row and column.
        entry_rows = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        entry_columns = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        for slot in vd.static(
            range((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES)
        ):
            if not coupled:
                k = lane + slot * LANES
                i = 0
                while (i + 1) * (i + 2) // 2 <= k:
                    i = i + 1
                entry_rows = entry_rows.at[slot].set(i)
                entry_columns = entry_columns.at[slot].set(k - i * (i + 1) // 2)
        constraint_count = 0
        row_count = 0
        if not coupled:
            constraint_count = rows.counts[w, 0]
            row_count = rows.counts[w, 1]
        constraint_count = vd.workgroup_uniform(constraint_count)
        # The copies are unrolled so that their loads overlap. The dense rows come first, so those past them that
        # the jacobian's copy takes are never read.
        for x in vd.static(range((CONSTRAINTS + LANES - 1) // LANES)):
            c = lane + x * LANES
            if c < constraint_count:
                for f in vd.static(range(4)):
                    info[c, f] = rows.constraints[w, c, f]
                limits[c] = rows.bounds[w, c]
        for x in vd.static(range((ROWS + LANES - 1) // LANES)):
            r = lane + x * LANES
            if r < row_count:
                row_values[REGULARIZATION, r] = rows.rows[w, r, 0]
                row_values[STABILIZATION, r] = rows.rows[w, r, 1]
                row_values[SIGN, r] = rows.rows[w, r, 2]
        dense_entries = vd.min(row_count, DENSE_ROWS) * DOF_CAP
        for x in vd.static(range((DENSE_ROWS * DOF_CAP + LANES - 1) // LANES)):
            e = lane + x * LANES
            if e < dense_entries:
                jacobian[e // DOF_CAP, e % DOF_CAP] = rows.jacobian[
                    w, e // DOF_CAP, e % DOF_CAP
                ]
        for x in vd.static(range((CONFIGS + LANES - 1) // LANES)):
            entry = lane + x * LANES
            if entry < configs:
                configuration[entry] = state.q[w, entry]
        if lane < dofs:
            vectors[V, lane] = state.v[w, lane]
            vectors[FREE_VELOCITY, lane] = dynamics.free[w, lane]
        vd.workgroup_barrier()
        if lane == 0:
            dense_total = 0
            for c in range(constraint_count):
                if info[c, 3] < 0:
                    dense[1 + dense_total] = c
                    dense_total = dense_total + 1
            dense[0] = dense_total
        # The dof lane's coordinate constraints (its stops and dry friction), with their rows' signs.
        coordinates = vd.tensor.zeros(vd.i32, (3,))
        coordinate_signs = vd.tensor.zeros(REAL, (3,))
        coordinate_count = 0
        if lane < dofs:
            for c in range(constraint_count):
                if info[c, 3] == lane:
                    for slot in vd.static(range(3)):
                        if coordinate_count == slot:
                            coordinates = coordinates.at[slot].set(c)
                            coordinate_signs = coordinate_signs.at[slot].set(
                                row_values[SIGN, info[c, 1]]
                            )
                    coordinate_count = coordinate_count + 1
        vd.workgroup_barrier()
        dense_count = vd.workgroup_uniform(dense[0])
        iterations = 0
        if constraint_count > 0 and not coupled:
            relative_tolerance = settings[SET_RELATIVE_TOLERANCE]
            absolute_tolerance = settings[SET_ABSOLUTE_TOLERANCE]
            newton_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_NEWTON_ITERATIONS] + 0.5)
            )
            search_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_SEARCH_ITERATIONS] + 0.5)
            )
            search_tolerance = vd.workgroup_uniform(
                settings[SET_SEARCH_TOLERANCE]
            )
            # The rows' velocities and the dof lane's `M v` and `M v*`, which each step moves along the line by the
            # changes the line search computes rather than recomputing them.
            for c in range(lane, constraint_count, LANES):
                first = info[c, 1]
                size = info[c, 2]
                coordinate = info[c, 3]
                for a in vd.static(range(CONE_SIZE)):
                    if a < size:
                        row = first + a
                        value = REAL(0.0)
                        if coordinate >= 0:
                            value = (
                                row_values[SIGN, row] * vectors[V, coordinate]
                            )
                        else:
                            for e in vd.static(range(DOF_CAP)):
                                if e < dofs:
                                    value = (
                                        value + jacobian[row, e] * vectors[V, e]
                                    )
                        row_values[VELOCITY, row] = value
            momenta = REAL(0.0)
            free_momenta = REAL(0.0)
            if lane < dofs:
                for j in vd.static(range(DOF_CAP)):
                    if j < dofs:
                        m = dynamics.mass[w, packed(lane, j)]
                        momenta = momenta + m * vectors[V, j]
                        free_momenta = (
                            free_momenta + m * vectors[FREE_VELOCITY, j]
                        )
            vd.workgroup_barrier()
            for _ in range(newton_iterations):
                # By constraint: its impulse and its G.
                for c in range(lane, constraint_count, LANES):
                    kind = info[c, 0]
                    first = info[c, 1]
                    size = info[c, 2]
                    velocities = vd.tensor.zeros(REAL, (CONE_SIZE,))
                    regularizations = vd.tensor.full(REAL, (CONE_SIZE,), 1.0)
                    stabilizations = vd.tensor.zeros(REAL, (CONE_SIZE,))
                    for a in vd.static(range(CONE_SIZE)):
                        if a < size:
                            row = first + a
                            velocities = velocities.at[a].set(
                                row_values[VELOCITY, row]
                            )
                            regularizations = regularizations.at[a].set(
                                row_values[REGULARIZATION, row]
                            )
                            stabilizations = stabilizations.at[a].set(
                                row_values[STABILIZATION, row]
                            )
                    impulse, g = constraint_terms(
                        kind,
                        size,
                        limits[c],
                        velocities,
                        regularizations,
                        stabilizations,
                    )
                    for a in vd.static(range(CONE_SIZE)):
                        if a < size:
                            row_values[IMPULSE, first + a] = impulse[a]
                    scalars[c] = g[0, 0]
                vd.workgroup_barrier()

                # By dof: the gradient `M (v - v*) - J^T impulses`, the coordinate rows' share of the Hessian's
                # diagonal, and the shares of the convergence norms.
                momentum = REAL(0.0)
                residual = REAL(0.0)
                impulse_norm = REAL(0.0)
                if lane < dofs:
                    generalized = REAL(0.0)
                    diagonal = REAL(0.0)
                    for d in range(dense_count):
                        first = info[dense[1 + d], 1]
                        generalized = (
                            generalized
                            + jacobian[first, lane] * row_values[IMPULSE, first]
                        )
                    for slot in vd.static(range(3)):
                        if slot < coordinate_count:
                            c = coordinates[slot]
                            first = info[c, 1]
                            generalized = (
                                generalized
                                + coordinate_signs[slot]
                                * row_values[IMPULSE, first]
                            )
                            diagonal = diagonal + scalars[c]
                    gradient = momenta - free_momenta - generalized
                    vectors[GRADIENT, lane] = gradient
                    vectors[COORDINATE_DIAGONAL, lane] = diagonal
                    scale = 1.0 / dynamics.mass[w, lane * (lane + 3) // 2]
                    momentum = scale * momenta * momenta
                    residual = scale * gradient * gradient
                    impulse_norm = scale * generalized * generalized
                partials[0, lane] = momentum
                partials[1, lane] = residual
                partials[2, lane] = impulse_norm
                vd.workgroup_barrier()
                # Every lane adds the partials in lane order, so every lane holds the same totals.
                momentum = REAL(0.0)
                residual = REAL(0.0)
                impulse_norm = REAL(0.0)
                for other in vd.static(range(LANES)):
                    momentum = momentum + partials[0, other]
                    residual = residual + partials[1, other]
                    impulse_norm = impulse_norm + partials[2, other]
                converged = vd.sqrt(
                    residual
                ) <= absolute_tolerance + relative_tolerance * vd.sqrt(
                    vd.max(momentum, impulse_norm)
                )
                if vd.workgroup_uniform(converged):
                    break
                iterations = iterations + 1

                # By the lane's packed entries: the Hessian `M + J^T G J`.
                values = vd.tensor.zeros(
                    REAL, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
                )
                for slot in vd.static(
                    range((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES)
                ):
                    i = entry_rows[slot]
                    j = entry_columns[slot]
                    entry = lane + slot * LANES
                    if entry < triangle:
                        value = dynamics.mass[w, entry]
                        if i == j:
                            value = value + vectors[COORDINATE_DIAGONAL, i]
                        values = values.at[slot].set(value)
                for d in range(dense_count):
                    c = dense[1 + d]
                    first = info[c, 1]
                    weight = scalars[c]
                    for slot in vd.static(
                        range(
                            (DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES
                        )
                    ):
                        entry = lane + slot * LANES
                        if entry < triangle:
                            values = values.at[slot].add(
                                jacobian[first, entry_rows[slot]]
                                * weight
                                * jacobian[first, entry_columns[slot]]
                            )
                for slot in vd.static(
                    range((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES)
                ):
                    entry = lane + slot * LANES
                    if entry < triangle:
                        hessian[entry] = values[slot]
                vd.workgroup_barrier()

                # The direction `-H^-1 gradient` through `H = L D L^T`, eliminating in place without scaling: column
                # `col` keeps `D[col] L[i, col]` and the diagonal keeps `D`. A column's elimination reads only that
                # column and writes only columns past it, and carries the forward substitution along as one more
                # column, so each column costs one barrier; one lane factoring alone is slower still.
                if lane < dofs:
                    vectors[SOLVED, lane] = -vectors[GRADIENT, lane]
                vd.workgroup_barrier()
                for col in range(dofs):
                    pivot = hessian[col * (col + 3) // 2]
                    inverse = 1.0 / pivot
                    # The entries left to update, those past column `col`, start at row col + 1's first entry, so a
                    # slot wholly before it is skipped by the whole workgroup.
                    remaining = (col + 1) * (col + 2) // 2
                    for slot in vd.static(
                        range(
                            (DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES
                        )
                    ):
                        slot_end = (slot + 1) * LANES
                        if slot_end > remaining:
                            k = lane + slot * LANES
                            j = entry_columns[slot]
                            if k < triangle and j > col:
                                i = entry_rows[slot]
                                hessian[k] = (
                                    hessian[k]
                                    - hessian[i * (i + 1) // 2 + col]
                                    * inverse
                                    * hessian[j * (j + 1) // 2 + col]
                                )
                    below = col + 1 + lane
                    if below < dofs:
                        vectors[SOLVED, below] = (
                            vectors[SOLVED, below]
                            - hessian[below * (below + 1) // 2 + col]
                            * inverse
                            * vectors[SOLVED, col]
                        )
                    vd.workgroup_barrier()
                # The back substitution is a short chain of dependent steps, so every lane runs it unrolled rather
                # than paying a barrier per column.
                remainder = vd.tensor.zeros(REAL, (DOF_CAP,))
                for e in vd.static(range(DOF_CAP)):
                    if e < dofs:
                        remainder = remainder.at[e].set(vectors[SOLVED, e])
                for back in vd.static(range(DOF_CAP)):
                    row = DOF_CAP - 1 - back
                    if row < dofs:
                        solved = (
                            remainder[DOF_CAP - 1 - back]
                            / hessian[
                                (DOF_CAP - 1 - back) * (DOF_CAP + 2 - back) // 2
                            ]
                        )
                        for i in vd.static(range(DOF_CAP - 1 - back)):
                            remainder = remainder.at[i].set(
                                remainder[i]
                                - hessian[
                                    (DOF_CAP - 1 - back) * (DOF_CAP - back) // 2
                                    + i
                                ]
                                * solved
                            )
                        if lane == 0:
                            vectors[DIRECTION, DOF_CAP - 1 - back] = solved
                vd.workgroup_barrier()

                # Exact line search: a safeguarded Newton search for the root of the cost's derivative along the
                # direction, which grows along the line since the cost is convex. By constraint the rows' changes
                # along the direction, and by dof the line's quadratic terms.
                for c in range(lane, constraint_count, LANES):
                    first = info[c, 1]
                    size = info[c, 2]
                    coordinate = info[c, 3]
                    for a in vd.static(range(CONE_SIZE)):
                        if a < size:
                            row = first + a
                            value = REAL(0.0)
                            if coordinate >= 0:
                                value = (
                                    row_values[SIGN, row]
                                    * vectors[DIRECTION, coordinate]
                                )
                            else:
                                for e in vd.static(range(DOF_CAP)):
                                    if e < dofs:
                                        value = (
                                            value
                                            + jacobian[row, e]
                                            * vectors[DIRECTION, e]
                                        )
                            row_values[CHANGE, row] = value
                curvature_share = REAL(0.0)
                offset_share = REAL(0.0)
                slope_share = REAL(0.0)
                pushed = REAL(0.0)
                if lane < dofs:
                    for j in vd.static(range(DOF_CAP)):
                        if j < dofs:
                            pushed = (
                                pushed
                                + dynamics.mass[w, packed(lane, j)]
                                * vectors[DIRECTION, j]
                            )
                    curvature_share = vectors[DIRECTION, lane] * pushed
                    offset_share = (
                        vectors[V, lane] - vectors[FREE_VELOCITY, lane]
                    ) * pushed
                    slope_share = (
                        vectors[GRADIENT, lane] * vectors[DIRECTION, lane]
                    )
                partials[0, lane] = curvature_share
                partials[1, lane] = offset_share
                partials[2, lane] = slope_share
                vd.workgroup_barrier()
                # Totals assigned once: after the convergence break every later assignment merges with the value
                # the variable held before, which a lane's share would make lane-varying.
                curvature_total = REAL(0.0)
                offset_total = REAL(0.0)
                slope_total = REAL(0.0)
                for other in vd.static(range(LANES)):
                    curvature_total = curvature_total + partials[0, other]
                    offset_total = offset_total + partials[1, other]
                    slope_total = slope_total + partials[2, other]
                curvature = vd.workgroup_uniform(curvature_total)
                offset = vd.workgroup_uniform(offset_total)
                slope = vd.workgroup_uniform(slope_total)
                vd.workgroup_barrier()
                step = REAL(1.0)
                low = REAL(0.0)
                high = REAL(SEARCH_MAX_STEP)
                trial = REAL(SEARCH_MAX_STEP)
                for attempt in range(search_iterations + 1):
                    first_share = REAL(0.0)
                    second_share = REAL(0.0)
                    for c in range(lane, constraint_count, LANES):
                        first = info[c, 1]
                        size = info[c, 2]
                        velocities = vd.tensor.zeros(REAL, (CONE_SIZE,))
                        regularizations = vd.tensor.full(
                            REAL, (CONE_SIZE,), 1.0
                        )
                        stabilizations = vd.tensor.zeros(REAL, (CONE_SIZE,))
                        for a in vd.static(range(CONE_SIZE)):
                            if a < size:
                                velocities = velocities.at[a].set(
                                    row_values[VELOCITY, first + a]
                                    + trial * row_values[CHANGE, first + a]
                                )
                                regularizations = regularizations.at[a].set(
                                    row_values[REGULARIZATION, first + a]
                                )
                                stabilizations = stabilizations.at[a].set(
                                    row_values[STABILIZATION, first + a]
                                )
                        impulse, g = constraint_terms(
                            info[c, 0],
                            size,
                            limits[c],
                            velocities,
                            regularizations,
                            stabilizations,
                        )
                        for a in vd.static(range(CONE_SIZE)):
                            if a < size:
                                change_a = row_values[CHANGE, first + a]
                                first_share = (
                                    first_share - impulse[a] * change_a
                                )
                                for b in vd.static(range(CONE_SIZE)):
                                    if b < size:
                                        second_share = (
                                            second_share
                                            + change_a
                                            * g[a, b]
                                            * row_values[CHANGE, first + b]
                                        )
                    partials[0, lane] = first_share
                    partials[1, lane] = second_share
                    vd.workgroup_barrier()
                    first_total = offset + trial * curvature
                    second_total = curvature
                    for other in vd.static(range(LANES)):
                        first_total = first_total + partials[0, other]
                        second_total = second_total + partials[1, other]
                    first_derivative = vd.workgroup_uniform(first_total)
                    second_derivative = vd.workgroup_uniform(second_total)
                    vd.workgroup_barrier()
                    trial, step, low, high, searching = search_advance(
                        attempt,
                        first_derivative,
                        second_derivative,
                        slope,
                        search_tolerance,
                        trial,
                        step,
                        low,
                        high,
                    )
                    if not searching:
                        break
                if lane < dofs:
                    vectors[V, lane] = (
                        vectors[V, lane] + step * vectors[DIRECTION, lane]
                    )
                momenta = momenta + step * pushed
                for r in range(lane, row_count, LANES):
                    row_values[VELOCITY, r] = (
                        row_values[VELOCITY, r] + step * row_values[CHANGE, r]
                    )
                vd.workgroup_barrier()
        elif not coupled:
            # V holds the warm start; with nothing to solve the step is the free velocity.
            if lane < dofs:
                vectors[V, lane] = vectors[FREE_VELOCITY, lane]
            vd.workgroup_barrier()

        # A link's lane integrates its joint's configuration entries, which the topology picks, so they go through
        # workgroup storage.
        if not coupled:
            if lane < dofs:
                state.v[w, lane] = vectors[V, lane]
            if lane == 0:
                rows.counts[w, 2] = iterations
        if lane < links:
            joint = topology.joints[w, lane]
            kind = joint[1]
            d = joint[2]
            c = joint[3]
            if kind == REVOLUTE or kind == PRISMATIC:
                configuration[c] = configuration[c] + h * vectors[V, d]
            elif kind == BALL or kind == FREE:
                rotation = vd.Vector(
                    [
                        configuration[c],
                        configuration[c + 1],
                        configuration[c + 2],
                        configuration[c + 3],
                    ]
                )
                spin = vd.Vector(
                    [0.0, vectors[V, d], vectors[V, d + 1], vectors[V, d + 2]]
                )
                turned = rotation + 0.5 * h * quaternion_product(spin, rotation)
                turned = turned / vd.norm(turned)
                for k in vd.static(range(4)):
                    configuration[c + k] = turned[k]
                if kind == FREE:
                    for k in vd.static(range(3)):
                        configuration[c + 4 + k] = (
                            configuration[c + 4 + k] + h * vectors[V, d + 3 + k]
                        )
        vd.workgroup_barrier()
        for x in range(lane, configs, LANES):
            state.q[w, x] = configuration[x]


# ---- sensors --------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def sense(
    topology: Topology,
    parameters: Parameters,
    state: State,
    layout: SensorLayout,
    sensors: Sensors,
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    count: vd.u32,
    row_start: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    # The kinematics as predict's, at the step's end: a link per lane, then a dof per lane, then a link per lane.
    joints = vd.workgroup_storage(REAL, shape=(LINK_CAP, 12))
    rests = vd.workgroup_storage(REAL, shape=(LINK_CAP, 9))
    poses = vd.workgroup_storage(REAL, shape=(LINK_CAP, 12))
    columns = vd.workgroup_storage(REAL, shape=(DOF_CAP, 6))
    twists = vd.workgroup_storage(REAL, shape=(LINK_CAP, 6))
    lane = vd.i32(local[0])
    if (
        vd.workgroup_uniform(launch_links(topology, count, row_start, group[0]))
        > 0
    ):
        w = row_start + group[0]
        row_links, row_dofs, unused_configs, unused_loops = row_sizes(
            topology, w
        )
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        frame_step = settings[SET_FRAME_STEP]
        dof_link, dof_end = dof_paths(topology, w, dofs)
        if lane < links:
            joint = topology.joints[w, lane]
            rotation, origin = joint_transform(
                state, w, joint[1], joint[3], topology.frames[w, lane]
            )
            for r in vd.static(range(3)):
                for k in vd.static(range(3)):
                    joints[lane, 3 * r + k] = rotation[r, k]
                joints[lane, 9 + r] = origin[r]
        vd.workgroup_barrier()
        if lane < links:
            rotation = vd.tensor.eye(REAL, 3)
            position = vd.tensor.zeros(REAL, (3,))
            parent_rotation = vd.tensor.eye(REAL, 3)
            for j in range(lane + 1):
                if lane < j + topology.spans[w, j]:
                    parent_rotation = rotation
                    position = position + rotation @ vd.Vector(
                        [joints[j, 9], joints[j, 10], joints[j, 11]]
                    )
                    rotation = rotation @ vd.Matrix(
                        [
                            [joints[j, 0], joints[j, 1], joints[j, 2]],
                            [joints[j, 3], joints[j, 4], joints[j, 5]],
                            [joints[j, 6], joints[j, 7], joints[j, 8]],
                        ]
                    )
            rest = parent_rotation @ quaternion_matrix(
                topology.frames[w, lane][6:10]
            )
            for r in vd.static(range(3)):
                for k in vd.static(range(3)):
                    poses[lane, 3 * r + k] = rotation[r, k]
                    rests[lane, 3 * r + k] = rest[r, k]
                poses[lane, 9 + r] = position[r]
        vd.workgroup_barrier()
        if lane < dofs:
            link = topology.dof_links[w, lane]
            joint = topology.joints[w, link]
            rest = vd.Matrix(
                [
                    [rests[link, 0], rests[link, 1], rests[link, 2]],
                    [rests[link, 3], rests[link, 4], rests[link, 5]],
                    [rests[link, 6], rests[link, 7], rests[link, 8]],
                ]
            )
            root = joint[4]
            arm = vd.Vector(
                [
                    poses[link, 9] - poses[root, 9],
                    poses[link, 10] - poses[root, 10],
                    poses[link, 11] - poses[root, 11],
                ]
            )
            s = motion_column(
                joint[1],
                lane - joint[2],
                rest,
                arm,
                topology.frames[w, link][0:3],
            )
            for e in vd.static(range(6)):
                columns[lane, e] = s[e]
        vd.workgroup_barrier()

        # By link: its twist, pose and velocity.
        if lane < links:
            twist = vd.tensor.zeros(REAL, (6,))
            for e in vd.static(range(DOF_CAP)):
                if moves(dof_link, dof_end, e, lane):
                    twist = twist + state.v[w, e] * vd.Vector(
                        [
                            columns[e, 0],
                            columns[e, 1],
                            columns[e, 2],
                            columns[e, 3],
                            columns[e, 4],
                            columns[e, 5],
                        ]
                    )
            for e in vd.static(range(6)):
                twists[lane, e] = twist[e]
            root = topology.joints[w, lane, 4]
            position = vd.Vector(
                [poses[lane, 9], poses[lane, 10], poses[lane, 11]]
            )
            arm = position - vd.Vector(
                [poses[root, 9], poses[root, 10], poses[root, 11]]
            )
            rotation = vd.Matrix(
                [
                    [poses[lane, 0], poses[lane, 1], poses[lane, 2]],
                    [poses[lane, 3], poses[lane, 4], poses[lane, 5]],
                    [poses[lane, 6], poses[lane, 7], poses[lane, 8]],
                ]
            )
            angular = twist[0:3]
            pose = vd.Vector([position, matrix_quaternion(rotation)])
            velocity = vd.Vector([angular, twist[3:6] + vd.cross(angular, arm)])
            # A row's sensors are its workgroup's alone, which a runtime `row_start` hides from the store proof.
            for k in vd.static(range(7)):
                vd.scatter(sensors.link_poses, (w, lane, k), pose[k])
            for k in vd.static(range(6)):
                vd.scatter(sensors.link_velocities, (w, lane, k), velocity[k])
        vd.workgroup_barrier()

        gravity = parameters.gravity[w]
        for k in range(lane, layout.counts[w, 0], LANES):
            link = layout.imu_links[w, k]
            frame = layout.imu_frames[w, k]
            link_rotation = vd.Matrix(
                [
                    [poses[link, 0], poses[link, 1], poses[link, 2]],
                    [poses[link, 3], poses[link, 4], poses[link, 5]],
                    [poses[link, 6], poses[link, 7], poses[link, 8]],
                ]
            )
            root = topology.joints[w, link, 4]
            arm = vd.Vector(
                [
                    poses[link, 9] - poses[root, 9],
                    poses[link, 10] - poses[root, 10],
                    poses[link, 11] - poses[root, 11],
                ]
            )
            rotation = link_rotation @ quaternion_matrix(frame[3:7])
            angular = vd.Vector(
                [twists[link, 0], twists[link, 1], twists[link, 2]]
            )
            linear = vd.Vector(
                [twists[link, 3], twists[link, 4], twists[link, 5]]
            )
            velocity = linear + vd.cross(
                angular, arm + link_rotation @ frame[0:3]
            )
            acceleration = (velocity - sensors.imu_velocity[w, k]) / frame_step
            reading = vd.Vector(
                [
                    transposed_times(rotation, acceleration - gravity),
                    transposed_times(rotation, angular),
                ]
            )
            for e in vd.static(range(3)):
                vd.scatter(sensors.imu_velocity, (w, k, e), velocity[e])
            for e in vd.static(range(6)):
                vd.scatter(sensors.imu, (w, k, e), reading[e])
