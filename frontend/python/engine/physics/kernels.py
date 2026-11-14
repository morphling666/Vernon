"""The step's kernels: predict, constrain, solve (with integration) and sense, each with one workgroup per row,
whose lanes split the row's links, dofs, rows or packed matrix entries.

A row is one cooked template (`template.py`): a forest of link trees whose dofs make one dense system, solved by
SAP (Castro et al. 2022) with Newton's method and an exact line search. The rules of its rows (regularization,
stabilization, restitution, material combination) are specs/physics/design.md's.

A batch's rows are a training batch's worlds, one template each, or a world's articulations, each its own template.
The storages' per-row extents (LINKS, DOFS, ...) are a batch's; each row has its own topology and its counts within
them. An exact batch (EXACT 1) is one template, whose counts are the extents: its kernels read the one topology row
and every count is a constant. Otherwise a launch steps `count` rows from row `row_start`, each of at most DOF_CAP dofs
and LANES links; the batch's rows of more dofs take another launch of more lanes, specialized on the same extents.

Scratch per row, written by one kernel and read by the next of the same substep. A workgroup keeps what its lanes
share in workgroup storage; a store to the scratch at an index the lane did not get from its lane id is not provably
its own, so such results are copied out a row per lane:

- `Dynamics`: `A = M + diag(armature + h damping)` and `L^-1` for `A = L L^T`, packed lower triangles world first;
  the free velocity `v*` and the actuators' applied forces; per link its pose at the substep's start (rotation rows,
  then origin) and its twist; and the motion subspace columns.
- `Rows`: the substep's constraints. Contacts come first, in shape order, so constraint `c < counts[2]` is contact
  `c`; then the loop closures, then the coordinate constraints. A constraint is `[set, first row, row count, aux]`,
  `aux` its link for a contact, -1 for a loop closure's dense row, and its dof for a coordinate constraint (a joint
  stop or dry friction, whose one row is `sign * v[dof]` and has no dense Jacobian row). Each row is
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
    tangent_basis,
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
    DOF_ARMATURE,
    DOF_DAMPING,
    DOF_FRICTIONLOSS,
    DOF_LIMITED,
    DOF_LOWER,
    DOF_SPRINGREF,
    DOF_STIFFNESS,
    DOF_UPPER,
    MAT_DISSIPATION,
    MAT_FIELDS,
    MAT_FRICTION,
    MAT_FRICTION_COMBINE,
    MAT_RESTITUTION,
    MAT_RESTITUTION_COMBINE,
    MAT_ROLLING,
    MAT_STIFFNESS,
    MAT_TORSIONAL,
)

LINKS = vd.specialization("LINKS", vd.i32)
CONFIGS = vd.specialization("CONFIGS", vd.i32)
SHAPES = vd.specialization("SHAPES", vd.i32)
LOOPS = vd.specialization("LOOPS", vd.i32)
CONTACTS = vd.specialization("CONTACTS", vd.i32)
CONSTRAINTS = vd.specialization("CONSTRAINTS", vd.i32)
ROWS = vd.specialization("ROWS", vd.i32)
# The rows with a dense Jacobian row, the contacts' and the loop closures', which come before the others.
DENSE_ROWS = vd.specialization("DENSE_ROWS", vd.i32)
# DOFS (DOFS + 1) / 2, the entries of a packed lower triangle.
TRIANGLE = vd.specialization("TRIANGLE", vd.i32)
# The scratch's world extent is static so that, with the scratch contiguous, an unrolled access at constant indices
# addresses an immediate offset from the world's base; with a runtime extent each one keeps its own address live.
WORLDS = vd.specialization("WORLDS", vd.i32)
# 0 for a plane, 1 for a heightmap.
GROUND = vd.specialization("GROUND", vd.i32)
IMUS = vd.specialization("IMUS", vd.i32)
RAYS = vd.specialization("RAYS", vd.i32)

# The invocations of one row's workgroup. Lane `i` owns link `i` and dof `i` wherever a kernel works by link or by
# dof, so a row has at most LINK_CAP <= LANES links and DOF_CAP <= LANES dofs; the caps size workgroup storage.
LANES = vd.specialization("LANES", vd.i32)
LINK_CAP = vd.specialization("LINK_CAP", vd.i32)
DOF_CAP = vd.specialization("DOF_CAP", vd.i32)
EXACT = vd.specialization("EXACT", vd.i32)
# An exact batch's lanes, unless its template has more links or dofs.
SOLVE_LANES = 32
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
SIZE_CONTACTS = 4
SIZE_FIELDS = 5


@vd.params
class Topology:
    """Per row (`tree_row`) its template's structure; links are in depth-first order (`template.py`)."""

    # Links, dofs, configuration entries, loops and contact slots; an empty row has no links.
    sizes: vd.TensorView[vd.i32, (vd.dyn, SIZE_FIELDS), vd.read]
    # Per link: parent, joint type, first dof, first configuration entry, tree root.
    joints: vd.TensorView[vd.i32, (vd.dyn, LINKS, 5), vd.read]
    # Per link: joint axis, rest position, rest rotation (w, x, y, z).
    frames: vd.TensorView[REAL, (vd.dyn, LINKS, 10), vd.read]
    # Per link its subtree's link count, itself included: link `j` is on link `i`'s path to its root, `i` included,
    # exactly when `j <= i < j + spans[j]`.
    spans: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read]
    dof_links: vd.TensorView[vd.i32, (vd.dyn, DOFS), vd.read]
    # Per shape: link, kind, material.
    shapes: vd.TensorView[vd.i32, (vd.dyn, vd.dyn, 3), vd.read]
    # Per shape: size (3), position (3) and rotation (4) in its link's frame.
    shape_geometry: vd.TensorView[REAL, (vd.dyn, vd.dyn, 10), vd.read]
    # Per contact slot its shape and the shape's candidate point, shapes in order.
    contact_slots: vd.TensorView[vd.i32, (vd.dyn, CONTACTS, 2), vd.read]
    # Per loop: kind, link a, link b (-1 for the world).
    loops: vd.TensorView[vd.i32, (vd.dyn, vd.dyn, 3), vd.read]
    # Per loop: frame a's position and rotation on link a, then frame b's on link b.
    loop_frames: vd.TensorView[REAL, (vd.dyn, vd.dyn, 14), vd.read]


@vd.params
class Parameters:
    inertia: vd.TensorView[REAL, (vd.dyn, LINKS, 10), vd.read]
    dofs: vd.TensorView[REAL, (vd.dyn, DOFS, 8), vd.read]
    actuators: vd.TensorView[REAL, (vd.dyn, DOFS, 10), vd.read]
    materials: vd.TensorView[REAL, (vd.dyn, vd.dyn, MAT_FIELDS), vd.read]
    gravity: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    # A plane's unit normal and offset (n.x = d), then a heightmap's placement (its center's x, y and height).
    ground: vd.TensorView[REAL, (vd.dyn, 8), vd.read]


@vd.params
class Terrain:
    # Rows along y and columns along x, centered on the placement, as geometry::Heightmap.
    heights: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read]
    # Cell size along x and y, then the row and column counts.
    grid: vd.TensorView[REAL, (4,), vd.read]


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
    impulses: vd.TensorView[REAL, (WORLDS, ROWS), vd.read_write]
    # Per contact its normal and tangents, along world axes, and its point.
    contacts: vd.TensorView[REAL, (WORLDS, CONTACTS, 12), vd.read_write]
    # Constraints, rows and contacts of the substep, then Newton iterations taken.
    counts: vd.TensorView[vd.i32, (WORLDS, 4), vd.read_write]
    # 1 when a scene's islands solved the world's velocity and row impulses this substep, with its rows and the
    # contacts its links make with the scene's pools (`articulated.py`); `solve` then only integrates.
    coupled: vd.TensorView[vd.i32, (WORLDS,), vd.read_write]


@vd.params
class SensorLayout:
    # Per IMU its link, and its position and rotation in the link's frame.
    imu_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    imu_frames: vd.TensorView[REAL, (vd.dyn, 7), vd.read]
    # The link the height scan follows, then the scan's ray origins in the link's heading frame, cast down world z.
    ray_link: vd.TensorView[vd.i32, (1,), vd.read]
    rays: vd.TensorView[REAL, (vd.dyn, 3), vd.read]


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
def tree_row(w):
    """Row `w`'s topology row."""
    t = vd.i32(w)
    if EXACT == 1:
        t = 0
    return t


@vd.func
def row_sizes(topology, t):
    """Topology row `t`'s links, dofs, configuration entries, loops and contact slots."""
    links = LINKS
    dofs = DOFS
    configs = CONFIGS
    loops = LOOPS
    contacts = CONTACTS
    if EXACT == 0:
        links = topology.sizes[t, SIZE_LINKS]
        dofs = topology.sizes[t, SIZE_DOFS]
        configs = topology.sizes[t, SIZE_CONFIGS]
        loops = topology.sizes[t, SIZE_LOOPS]
        contacts = topology.sizes[t, SIZE_CONTACTS]
    return links, dofs, configs, loops, contacts


@vd.func
def launch_links(topology, count, row_start, group):
    """The links of the row a class launch's workgroup `group` takes, 0 past its `count` rows. A row kernel skips an
    empty row whole: its lanes have no work, but its barriers would still cost, on the CPU most of the launch."""
    links = 0
    if group < count:
        (
            row_links,
            unused_dofs,
            unused_configs,
            unused_loops,
            unused_contacts,
        ) = row_sizes(topology, tree_row(row_start + group))
        links = row_links
    return links


@vd.func
def dof_paths(topology, t, dofs):
    """Per dof below DOF_CAP its link and the end of the link's subtree span: the dof moves link `i` exactly when
    `link <= i < end`, never for a dof past the row's."""
    links = vd.tensor.zeros(vd.i32, (DOF_CAP,))
    ends = vd.tensor.zeros(vd.i32, (DOF_CAP,))
    for e in vd.static(range(DOF_CAP)):
        if e < dofs:
            link = topology.dof_links[t, e]
            links = links.at[e].set(link)
            ends = ends.at[e].set(link + topology.spans[t, link])
    return links, ends


@vd.func
def moves(links, ends, e, link):
    """Whether dof `e`, of `dof_paths`, moves `link`; a negative link, the world, moves with none."""
    return links[e] <= link and link < ends[e]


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
def motor_force(actuator, command, position, velocity):
    """An actuator's force before its gear, as articulation.cpp's motorForce."""
    flags = vd.i32(actuator[ACT_FLAGS] + 0.5)
    value = command
    if (flags & ACT_HAS_RANGE) != 0:
        value = vd.clamp(value, actuator[ACT_LOW], actuator[ACT_HIGH])
    gear = actuator[ACT_GEAR]
    length = gear * position
    speed = gear * velocity
    mode = vd.i32(actuator[ACT_CONTROL] + 0.5)
    force = value
    if mode == POSITION_CONTROL:
        force = actuator[ACT_KP] * (value - length) - actuator[ACT_KV] * speed
    elif mode == VELOCITY_CONTROL:
        force = actuator[ACT_KV] * (value - speed)
    upper = actuator[ACT_EFFORT]
    lower = -upper
    if (flags & ACT_HAS_DC) != 0:
        back = speed / actuator[ACT_VELOCITY_LIMIT]
        upper = vd.clamp(actuator[ACT_SATURATION] * (1.0 - back), 0.0, upper)
        lower = vd.clamp(actuator[ACT_SATURATION] * (-1.0 - back), lower, 0.0)
    return vd.clamp(force, lower, upper)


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
        t = tree_row(w)
        row_links, row_dofs, unused_configs, unused_loops, unused_contacts = (
            row_sizes(topology, t)
        )
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        triangle = dofs * (dofs + 1) // 2
        h = settings[SET_STEP]
        dof_link, dof_end = dof_paths(topology, t, dofs)
        if lane < links:
            joint = topology.joints[t, lane]
            rotation, origin = joint_transform(
                state, w, joint[1], joint[3], topology.frames[t, lane]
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
                if lane < j + topology.spans[t, j]:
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
                topology.frames[t, lane][6:10]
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
            link = topology.dof_links[t, lane]
            joint = topology.joints[t, link]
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
                topology.frames[t, link][0:3],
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
            root = topology.joints[t, lane, 4]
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
            joint = topology.joints[t, lane]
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
                if lane < j + topology.spans[t, j]:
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
            link = topology.dof_links[t, lane]
            composite = vd.tensor.zeros(REAL, (10,))
            subtree_force = vd.tensor.zeros(REAL, (6,))
            for j in range(link, link + topology.spans[t, link]):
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
            joint = topology.joints[t, link]
            parameter = parameters.dofs[w, lane]
            velocity = vectors[0, lane]
            force = control.force[w, lane] - parameter[DOF_DAMPING] * velocity
            applied = REAL(0.0)
            if joint[1] == REVOLUTE or joint[1] == PRISMATIC:
                position = state.q[w, joint[3]]
                force = force - parameter[DOF_STIFFNESS] * (
                    position - parameter[DOF_SPRINGREF]
                )
                actuator = parameters.actuators[w, lane]
                if actuator[ACT_CONTROL] > 0.5:
                    applied = actuator[ACT_GEAR] * motor_force(
                        actuator, control.command[w, lane], position, velocity
                    )
                    force = force + applied
            vectors[1, lane] = force - vd.dot(s, subtree_force)
            dynamics.applied[w, lane] = applied
        vd.workgroup_barrier()

        # CRBA by the lane's packed entries: A[i, j] = s_j^T Ic s_i when dof j's link is on dof i's link's path, plus
        # armature and implicit damping on the diagonal.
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
                link_i = topology.dof_links[t, i]
                link_j = topology.dof_links[t, j]
                if (
                    link_j <= link_i
                    and link_i < link_j + topology.spans[t, link_j]
                ):
                    for e in vd.static(range(6)):
                        value = value + columns[j, e] * pushed[i, e]
                if i == j:
                    value = (
                        value
                        + parameters.dofs[w, i, DOF_ARMATURE]
                        + h * parameters.dofs[w, i, DOF_DAMPING]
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
def combined(a, b, mode_a, mode_b):
    mode = vd.max(vd.i32(mode_a + 0.5), vd.i32(mode_b + 0.5))
    value = 0.5 * (a + b)
    if mode == COMBINE_MIN:
        value = vd.min(a, b)
    elif mode == COMBINE_MAX:
        value = vd.max(a, b)
    elif mode == COMBINE_MULTIPLY:
        value = a * b
    return value


@vd.func
def heightmap_plane(terrain, ground, point):
    """The upward unit normal and offset `n.x = d` of the heightmap triangle under world point `point`, the point
    moved onto the grid's edge when it is off the grid; triangles as geometry::Heightmap splits its cells."""
    cell_x = terrain.grid[0]
    cell_y = terrain.grid[1]
    rows = vd.i32(terrain.grid[2] + 0.5)
    cols = vd.i32(terrain.grid[3] + 0.5)
    half_x = 0.5 * cell_x * REAL(cols - 1)
    half_y = 0.5 * cell_y * REAL(rows - 1)
    gx = vd.clamp((point[0] - ground[4] + half_x) / cell_x, 0.0, REAL(cols - 1))
    gy = vd.clamp((point[1] - ground[5] + half_y) / cell_y, 0.0, REAL(rows - 1))
    col = vd.clamp(vd.i32(vd.floor(gx)), 0, cols - 2)
    row = vd.clamp(vd.i32(vd.floor(gy)), 0, rows - 2)
    u = gx - REAL(col)
    t = gy - REAL(row)
    x0 = REAL(col) * cell_x - half_x + ground[4]
    y0 = REAL(row) * cell_y - half_y + ground[5]
    base = ground[6]
    h00 = terrain.heights[row, col] + base
    h01 = terrain.heights[row, col + 1] + base
    h10 = terrain.heights[row + 1, col] + base
    h11 = terrain.heights[row + 1, col + 1] + base
    corner = vd.Vector([x0, y0, h00])
    edge_a = vd.Vector([cell_x, 0.0, h01 - h00])
    edge_b = vd.Vector([0.0, cell_y, h10 - h00])
    if u + t > 1.0:
        corner = vd.Vector([x0 + cell_x, y0 + cell_y, h11])
        edge_a = vd.Vector([-cell_x, 0.0, h10 - h11])
        edge_b = vd.Vector([0.0, -cell_y, h01 - h11])
    normal = vd.normalize(vd.cross(edge_a, edge_b))
    return normal, vd.dot(normal, corner)


@vd.func
def ground_plane(terrain, ground, point):
    normal = ground[0:3]
    offset = ground[3]
    if GROUND == 1:
        normal, offset = heightmap_plane(terrain, ground, point)
    return normal, offset


@vd.func
def contact_candidates(kind, size, rotation, center, up):
    """The points of a shape that may touch a plane below it, along world axes, as plane_vs_convex.hpp and the
    contact manifold pick them: the supporting face toward the plane, its points pushed out by the shape's margin."""
    points = vd.tensor.zeros(REAL, (4, 3))
    count = 1
    local = transposed_times(rotation, -up)
    if kind == 0:
        points = points.at[0].set(center - size[0] * up)
    elif kind == 1:
        axis = column(rotation, 2)
        along = local[2]
        if vd.abs(along) <= 0.1:
            points = points.at[0].set(center + size[1] * axis - size[0] * up)
            points = points.at[1].set(center - size[1] * axis - size[0] * up)
            count = 2
        else:
            side = REAL(1.0)
            if along < 0.0:
                side = REAL(-1.0)
            points = points.at[0].set(
                center + side * size[1] * axis - size[0] * up
            )
    elif kind == 2:
        # The face whose axis best aligns with the direction toward the plane.
        face = 0
        if vd.abs(local[1]) > vd.abs(local[face]):
            face = 1
        if vd.abs(local[2]) > vd.abs(local[face]):
            face = 2
        sign = REAL(1.0)
        if local[face] < 0.0:
            sign = REAL(-1.0)
        first = (face + 1) % 3
        second = (face + 2) % 3
        for k in vd.static(range(4)):
            a = 1.0 if k == 0 or k == 3 else -1.0
            b = 1.0 if k < 2 else -1.0
            corner = vd.tensor.zeros(REAL, (3,))
            corner = corner.at[face].set(sign * size[face])
            corner = corner.at[first].set(a * size[first])
            corner = corner.at[second].set(b * size[second])
            points = points.at[k].set(center + rotation @ corner)
        count = 4
    else:
        radius = size[0]
        half = size[1]
        cosine = local[2]
        radial = vd.sqrt(local[0] * local[0] + local[1] * local[1])
        side = REAL(1.0)
        if cosine < 0.0:
            side = REAL(-1.0)
        across_x = REAL(1.0)
        across_y = REAL(0.0)
        if radial > 1e-9:
            across_x = local[0] / radial
            across_y = local[1] / radial
        if vd.abs(cosine) >= 0.995:
            # The cap's inscribed polygon reduced to four corners, the first under the tilt.
            for k in vd.static(range(4)):
                cx = across_x
                cy = across_y
                if k == 1:
                    cx = -across_y
                    cy = across_x
                elif k == 2:
                    cx = -across_x
                    cy = -across_y
                elif k == 3:
                    cx = across_y
                    cy = -across_x
                points = points.at[k].set(
                    center
                    + rotation
                    @ vd.Vector([radius * cx, radius * cy, side * half])
                )
            count = 4
        elif vd.abs(cosine) <= 0.1:
            rim = vd.Vector([radius * across_x, radius * across_y, 0.0])
            points = points.at[0].set(
                center + rotation @ (rim - vd.Vector([0.0, 0.0, half]))
            )
            points = points.at[1].set(
                center + rotation @ (rim + vd.Vector([0.0, 0.0, half]))
            )
            count = 2
        else:
            points = points.at[0].set(
                center
                + rotation
                @ vd.Vector([radius * across_x, radius * across_y, side * half])
            )
    return points, count


@vd.kernel(workgroup_size=(LANES, 1, 1))
def constrain(
    topology: Topology,
    parameters: Parameters,
    terrain: Terrain,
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
    # The row's constraints are built in its workgroup's storage, a contact slot or a dof per lane, placed by the
    # lanes' prefix sums, and copied out a row per lane: a store at a row a lane found by counting is not provably its
    # own. With predict's L^-1, `row A^-1 row^T = |L^-1 row|^2` is a product rather than a chain of divisions.
    columns = vd.workgroup_storage(REAL, shape=(DOF_CAP, 6))
    inverse = vd.workgroup_storage(REAL, shape=(DOF_CAP * (DOF_CAP + 1) // 2,))
    free = vd.workgroup_storage(REAL, shape=(DOF_CAP,))
    jacobian = vd.workgroup_storage(REAL, shape=(DENSE_ROWS, DOF_CAP))
    row_fields = vd.workgroup_storage(REAL, shape=(ROWS, 3))
    constraint_fields = vd.workgroup_storage(vd.i32, shape=(CONSTRAINTS, 4))
    bounds = vd.workgroup_storage(REAL, shape=(CONSTRAINTS,))
    frames = vd.workgroup_storage(REAL, shape=(CONTACTS, 12))
    # Per lane the constraints and rows it adds.
    tallies = vd.workgroup_storage(vd.i32, shape=(2, LANES))
    lane = vd.i32(local[0])
    if (
        vd.workgroup_uniform(launch_links(topology, count, row_start, group[0]))
        > 0
    ):
        w = row_start + group[0]
        t = tree_row(w)
        unused_links, row_dofs, unused_configs, row_loops, row_contacts = (
            row_sizes(topology, t)
        )
        dofs = vd.workgroup_uniform(row_dofs)
        loops = vd.workgroup_uniform(row_loops)
        contacts = vd.workgroup_uniform(row_contacts)
        h = settings[SET_STEP]
        for x in range(lane, dofs * 6, LANES):
            columns[x // 6, x % 6] = dynamics.columns[w, x // 6, x % 6]
        dof_link, dof_end = dof_paths(topology, t, dofs)
        if lane < dofs:
            free[lane] = dynamics.free[w, lane]
        for k in range(lane, dofs * (dofs + 1) // 2, LANES):
            inverse[k] = dynamics.inverse[w, k]
        vd.workgroup_barrier()
        ground = parameters.ground[w]
        ground_material = parameters.materials[w, 0]
        margin = MARGIN_SPEED * h
        dissipation_rigid = h * INVERSE_PI

        # Contacts, a slot per lane, in slot order.
        contact_total = 0
        row_total = 0
        for base in range(0, contacts, LANES):
            slot = base + lane
            shape_index = -1
            point_index = 0
            if slot < contacts:
                shape_index = topology.contact_slots[t, slot, 0]
                point_index = topology.contact_slots[t, slot, 1]
            active = False
            size = 0
            link = 0
            friction = REAL(0.0)
            frame = vd.tensor.zeros(REAL, (12,))
            # The cone's rows, and each row's R and stabilization.
            cone = vd.tensor.zeros(REAL, (CONE_SIZE, DOF_CAP))
            fields = vd.tensor.zeros(REAL, (CONE_SIZE, 2))
            if shape_index >= 0:
                shape = topology.shapes[t, shape_index]
                link = shape[0]
                geometry = topology.shape_geometry[t, shape_index]
                link_rotation = pose_rotation(dynamics, link, w)
                root_position = pose_origin(
                    dynamics, topology.joints[t, link, 4], w
                )
                rotation = link_rotation @ quaternion_matrix(geometry[6:10])
                center = (
                    pose_origin(dynamics, link, w)
                    + link_rotation @ geometry[3:6]
                )
                up, _ = ground_plane(terrain, ground, center)
                points, point_count = contact_candidates(
                    shape[1], geometry[0:3], rotation, center, up
                )
                point = points[0]
                for j in vd.static(range(1, 4)):
                    if point_index == j:
                        point = points[j]
                normal, offset = ground_plane(terrain, ground, point)
                distance = vd.dot(normal, point) - offset
                if point_index < point_count and distance <= margin:
                    active = True
                    material = parameters.materials[w, shape[2]]
                    friction_mode_a = material[MAT_FRICTION_COMBINE]
                    friction_mode_b = ground_material[MAT_FRICTION_COMBINE]
                    friction = combined(
                        material[MAT_FRICTION],
                        ground_material[MAT_FRICTION],
                        friction_mode_a,
                        friction_mode_b,
                    )
                    torsional = combined(
                        material[MAT_TORSIONAL],
                        ground_material[MAT_TORSIONAL],
                        friction_mode_a,
                        friction_mode_b,
                    )
                    rolling = combined(
                        material[MAT_ROLLING],
                        ground_material[MAT_ROLLING],
                        friction_mode_a,
                        friction_mode_b,
                    )
                    restitution = combined(
                        material[MAT_RESTITUTION],
                        ground_material[MAT_RESTITUTION],
                        material[MAT_RESTITUTION_COMBINE],
                        ground_material[MAT_RESTITUTION_COMBINE],
                    )
                    ka = material[MAT_STIFFNESS]
                    kb = ground_material[MAT_STIFFNESS]
                    stiffness = vd.max(ka, kb)
                    if ka > 0.0 and kb > 0.0:
                        stiffness = ka * kb / (ka + kb)
                    compliance_time = (
                        material[MAT_DISSIPATION]
                        + ground_material[MAT_DISSIPATION]
                    )
                    spins = (
                        friction > 0.0
                        and torsional > 0.0
                        and (CONE_SIZE == 4 or CONE_SIZE == 6)
                    )
                    rolls = friction > 0.0 and rolling > 0.0 and CONE_SIZE >= 5
                    # The cone's rows past the tangents: torsion about the normal if it spins, then rolling about
                    # the tangent and the bitangent if it rolls.
                    size = 3
                    first_roll = 3
                    if spins:
                        size = 4
                        first_roll = 4
                    if rolls:
                        size = size + 2

                    tangent, bitangent = tangent_basis(normal)
                    arm = point - root_position
                    for e in vd.static(range(DOF_CAP)):
                        if moves(dof_link, dof_end, e, link):
                            angular = vd.Vector(
                                [columns[e, 0], columns[e, 1], columns[e, 2]]
                            )
                            moving = vd.Vector(
                                [columns[e, 3], columns[e, 4], columns[e, 5]]
                            ) + vd.cross(angular, arm)
                            cone = cone.at[0, e].set(vd.dot(normal, moving))
                            cone = cone.at[1, e].set(vd.dot(tangent, moving))
                            cone = cone.at[2, e].set(vd.dot(bitangent, moving))
                            for a in vd.static(range(3, CONE_SIZE)):
                                axis = bitangent
                                if a < first_roll:
                                    axis = normal
                                elif a == first_roll:
                                    axis = tangent
                                cone = cone.at[a, e].set(vd.dot(axis, angular))
                    masses = vd.tensor.zeros(REAL, (3,))
                    for i in vd.static(range(DOF_CAP)):
                        if i < dofs:
                            product = vd.tensor.zeros(REAL, (3,))
                            for j in vd.static(range(i + 1)):
                                product = product + inverse[
                                    i * (i + 1) // 2 + j
                                ] * vd.Vector(
                                    [cone[0, j], cone[1, j], cone[2, j]]
                                )
                            masses = masses + product * product
                    # No dof moves the point along the normal (a hinge about it): the
                    # normal impulse would act on nothing and `R = s W` vanish.
                    if masses[0] <= CONE_DELASSUS_FLOOR:
                        active = False
                        size = 0
                    tangential = (
                        FRICTION_REGULARIZATION * 0.5 * (masses[1] + masses[2])
                    )
                    regularization = NEAR_RIGID_SCALE * masses[0]
                    dissipation = dissipation_rigid
                    rigid = True
                    if stiffness > 0.0:
                        compliant = 1.0 / (
                            h * stiffness * (h + compliance_time)
                        )
                        if compliant > regularization:
                            regularization = compliant
                            dissipation = compliance_time
                            rigid = False
                    stabilization = -distance / (h + dissipation)
                    # A rigid contact closing faster than the bounce speed leaves at the restitution's share of
                    # that speed; `R = s W` stops short of the target by s / (1 + s), which the target makes up.
                    approach = REAL(0.0)
                    for e in vd.static(range(DOF_CAP)):
                        if e < dofs:
                            approach = approach - cone[0, e] * free[e]
                    if (
                        rigid
                        and restitution > 0.0
                        and approach > BOUNCE_SPEED
                        and distance < h * approach
                    ):
                        target = (
                            1.0 + NEAR_RIGID_SCALE
                        ) * restitution * approach + NEAR_RIGID_SCALE * approach
                        stabilization = vd.max(stabilization, target)
                    fields = fields.at[0, 0].set(regularization)
                    fields = fields.at[0, 1].set(stabilization)
                    for a in vd.static(range(1, CONE_SIZE)):
                        share = tangential
                        if a >= 3 and a < size:
                            ratio = friction / rolling
                            if a < first_roll:
                                ratio = friction / torsional
                            share = tangential * ratio * ratio
                        fields = fields.at[a, 0].set(share)
                    frame = vd.Vector([normal, tangent, bitangent, point])
            added = 0
            if active:
                added = 1
            tallies[0, lane] = added
            tallies[1, lane] = size
            vd.workgroup_barrier()
            contacts_before = 0
            rows_before = 0
            chunk_contacts = 0
            chunk_rows = 0
            for other in vd.static(range(LANES)):
                if other < lane:
                    contacts_before = contacts_before + tallies[0, other]
                    rows_before = rows_before + tallies[1, other]
                chunk_contacts = chunk_contacts + tallies[0, other]
                chunk_rows = chunk_rows + tallies[1, other]
            if active:
                c = contact_total + contacts_before
                first = row_total + rows_before
                for a in vd.static(range(CONE_SIZE)):
                    if a < size:
                        for e in vd.static(range(DOF_CAP)):
                            jacobian[first + a, e] = cone[a, e]
                        row_fields[first + a, 0] = fields[a, 0]
                        row_fields[first + a, 1] = fields[a, 1]
                        row_fields[first + a, 2] = 1.0
                constraint_fields[c, 0] = CONE
                constraint_fields[c, 1] = first
                constraint_fields[c, 2] = size
                constraint_fields[c, 3] = link
                bounds[c] = friction
                for e in vd.static(range(12)):
                    frames[c, e] = frame[e]
            contact_total = vd.workgroup_uniform(contact_total + chunk_contacts)
            row_total = vd.workgroup_uniform(row_total + chunk_rows)
            vd.workgroup_barrier()

        # Loop closures, on lane 0: equality rows on the cut joint's relative motion, near-rigid.
        loop_total = 0
        for k in range(loops):
            loop_rows = 3
            if topology.loops[t, k, 0] == LOOP_REVOLUTE:
                loop_rows = 5
            elif topology.loops[t, k, 0] == WELD:
                loop_rows = 6
            loop_total = loop_total + loop_rows
        loop_total = vd.workgroup_uniform(loop_total)
        if lane == 0:
            zero3 = vd.tensor.zeros(REAL, (3,))
            eye = vd.tensor.eye(REAL, 3)
            r = row_total
            for k in range(loops):
                loop = topology.loops[t, k]
                loop_frames = topology.loop_frames[t, k]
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
                    dynamics, topology.joints[t, link_a, 4], w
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
                        dynamics, topology.joints[t, link_b, 4], w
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
                for q in vd.static(range(6)):
                    if q < loop_rows:
                        linear = zero3
                        angular = zero3
                        if q < 3:
                            linear = eye[q % 3]
                        else:
                            angular = column(rotation_a, q % 3)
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
                            row = row.at[e].set(value)
                            jacobian[r, e] = value
                        mass = REAL(0.0)
                        for i in vd.static(range(DOF_CAP)):
                            if i < dofs:
                                product = REAL(0.0)
                                for j in vd.static(range(i + 1)):
                                    product = (
                                        product
                                        + inverse[i * (i + 1) // 2 + j] * row[j]
                                    )
                                mass = mass + product * product
                        c = contact_total + r - row_total
                        row_fields[r, 0] = NEAR_RIGID_SCALE * vd.max(
                            mass, LOOP_DELASSUS_FLOOR
                        )
                        row_fields[r, 1] = -errors[q] / (h + dissipation_rigid)
                        row_fields[r, 2] = 1.0
                        constraint_fields[c, 0] = EQUALITY
                        constraint_fields[c, 1] = r
                        constraint_fields[c, 2] = 1
                        constraint_fields[c, 3] = -1
                        bounds[c] = 0.0
                        r = r + 1
        constraint_total = contact_total + loop_total
        row_total = row_total + loop_total
        dense_total = row_total

        # Joint stops on every finite side, and dry friction, a dof per lane, on its one coordinate each.
        added = 0
        if lane < dofs:
            parameter = parameters.dofs[w, lane]
            if parameter[DOF_LIMITED] > 0.5:
                added = 2
            if parameter[DOF_FRICTIONLOSS] > 0.0:
                added = added + 1
        tallies[0, lane] = added
        vd.workgroup_barrier()
        before = 0
        coordinate_total = 0
        for other in vd.static(range(LANES)):
            if other < lane:
                before = before + tallies[0, other]
            coordinate_total = coordinate_total + tallies[0, other]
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
                    w, topology.joints[t, topology.dof_links[t, lane], 3]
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
        for c in range(lane, contact_total, LANES):
            for e in vd.static(range(12)):
                rows.contacts[w, c, e] = frames[c, e]
        if lane == 0:
            rows.counts[w, 0] = constraint_total
            rows.counts[w, 1] = row_total
            rows.counts[w, 2] = contact_total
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
    # per constraint its G, a contact's whole and another's one entry; and the lanes' partial sums. A barrier
    # separates every pass that writes one of them from the next that reads it.
    hessian = vd.workgroup_storage(REAL, shape=(DOF_CAP * (DOF_CAP + 1) // 2,))
    vectors = vd.workgroup_storage(REAL, shape=(6, DOF_CAP))
    row_values = vd.workgroup_storage(REAL, shape=(6, ROWS + 1))
    cones = vd.workgroup_storage(
        REAL, shape=(CONTACTS + 1, CONE_SIZE * CONE_SIZE)
    )
    scalars = vd.workgroup_storage(REAL, shape=(CONSTRAINTS + 1,))
    partials = vd.workgroup_storage(REAL, shape=(3, LANES))
    # The constraints' fields and bounds, and the count of dense rows that are not contacts followed by their
    # constraints.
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
        t = tree_row(w)
        row_links, row_dofs, row_configs, unused_loops, unused_contacts = (
            row_sizes(topology, t)
        )
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        configs = vd.workgroup_uniform(row_configs)
        triangle = dofs * (dofs + 1) // 2
        h = settings[SET_STEP]
        # The lane's packed triangle entries `lane + slot * LANES`, by row and column.
        entry_rows = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        entry_columns = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        # The links whose contacts add to the entry, `low <= link < high`: a contact's rows are zero past its link's
        # path, so it adds only when both the entry's dofs move its link, which is in both their links' subtrees.
        entry_low = vd.tensor.zeros(
            vd.i32, ((DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1) // LANES,)
        )
        entry_high = vd.tensor.zeros(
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
                link_i = topology.dof_links[t, i]
                link_j = topology.dof_links[t, k - i * (i + 1) // 2]
                entry_low = entry_low.at[slot].set(vd.max(link_i, link_j))
                entry_high = entry_high.at[slot].set(
                    vd.min(
                        link_i + topology.spans[t, link_i],
                        link_j + topology.spans[t, link_j],
                    )
                )
        constraint_count = vd.workgroup_uniform(rows.counts[w, 0])
        contact_count = vd.workgroup_uniform(rows.counts[w, 2])
        row_count = rows.counts[w, 1]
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
            for c in range(contact_count, constraint_count):
                if info[c, 3] < 0:
                    dense[1 + dense_total] = c
                    dense_total = dense_total + 1
            dense[0] = dense_total
        # The dof lane's coordinate constraints (its stops and dry friction), with their rows' signs.
        coordinates = vd.tensor.zeros(vd.i32, (3,))
        coordinate_signs = vd.tensor.zeros(REAL, (3,))
        coordinate_count = 0
        if lane < dofs:
            for c in range(contact_count, constraint_count):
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
        # A coupled world's velocity, in `state.v` and so in V, is already solved, and its impulses are written.
        coupled = vd.workgroup_uniform(rows.coupled[w]) != 0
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
                if c < contact_count:
                    coordinate = -1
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
                    if c < contact_count:
                        for a in vd.static(range(CONE_SIZE)):
                            for b in vd.static(range(CONE_SIZE)):
                                cones[c, a * CONE_SIZE + b] = g[a, b]
                    else:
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
                    for c in range(contact_count):
                        # A separating contact's impulse is zero, as its G is.
                        if cones[c, 0] != 0.0:
                            first = info[c, 1]
                            size = info[c, 2]
                            for a in vd.static(range(CONE_SIZE)):
                                if a < size:
                                    generalized = (
                                        generalized
                                        + jacobian[first + a, lane]
                                        * row_values[IMPULSE, first + a]
                                    )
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

                # By the lane's packed entries: the Hessian `M + J^T G J`, a contact at a time so its G is read once.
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
                for c in range(contact_count):
                    # A contact off its cone's surface and inside its dual cone (separating) has G = 0, the only
                    # case with G[0, 0] = 0.
                    if cones[c, 0] != 0.0:
                        first = info[c, 1]
                        size = info[c, 2]
                        link = info[c, 3]
                        g = vd.tensor.zeros(REAL, (CONE_SIZE, CONE_SIZE))
                        for a in vd.static(range(CONE_SIZE)):
                            for b in vd.static(range(CONE_SIZE)):
                                g = g.at[a, b].set(cones[c, a * CONE_SIZE + b])
                        for slot in vd.static(
                            range(
                                (DOF_CAP * (DOF_CAP + 1) // 2 + LANES - 1)
                                // LANES
                            )
                        ):
                            if (
                                entry_low[slot] <= link
                                and link < entry_high[slot]
                            ):
                                column_i = vd.tensor.zeros(REAL, (CONE_SIZE,))
                                column_j = vd.tensor.zeros(REAL, (CONE_SIZE,))
                                for a in vd.static(range(CONE_SIZE)):
                                    if a < size:
                                        column_i = column_i.at[a].set(
                                            jacobian[
                                                first + a, entry_rows[slot]
                                            ]
                                        )
                                        column_j = column_j.at[a].set(
                                            jacobian[
                                                first + a, entry_columns[slot]
                                            ]
                                        )
                                values = values.at[slot].add(
                                    vd.dot(column_i, g @ column_j)
                                )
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
                    if c < contact_count:
                        coordinate = -1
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

            # The impulses at the solved velocity, for the contact force sensors.
            for c in range(lane, constraint_count, LANES):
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
                impulse, _ = constraint_terms(
                    info[c, 0],
                    size,
                    limits[c],
                    velocities,
                    regularizations,
                    stabilizations,
                )
                for a in vd.static(range(CONE_SIZE)):
                    if a < size:
                        row_values[IMPULSE, first + a] = impulse[a]
            vd.workgroup_barrier()
        elif not coupled:
            # V holds the warm start; with nothing to solve the step is the free velocity.
            if lane < dofs:
                vectors[V, lane] = vectors[FREE_VELOCITY, lane]
            vd.workgroup_barrier()

        # The constraints' rows are the first `counts[1]`. A link's lane integrates its joint's configuration entries,
        # which the topology picks, so they go through workgroup storage.
        if not coupled:
            for r in range(lane, row_count, LANES):
                rows.impulses[w, r] = row_values[IMPULSE, r]
            if lane < dofs:
                state.v[w, lane] = vectors[V, lane]
            if lane == 0:
                rows.counts[w, 3] = iterations
        if lane < links:
            joint = topology.joints[t, lane]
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
    terrain: Terrain,
    state: State,
    rows: Rows,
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
        t = tree_row(w)
        row_links, row_dofs, unused_configs, unused_loops, unused_contacts = (
            row_sizes(topology, t)
        )
        links = vd.workgroup_uniform(row_links)
        dofs = vd.workgroup_uniform(row_dofs)
        h = settings[SET_STEP]
        frame_step = settings[SET_FRAME_STEP]
        dof_link, dof_end = dof_paths(topology, t, dofs)
        if lane < links:
            joint = topology.joints[t, lane]
            rotation, origin = joint_transform(
                state, w, joint[1], joint[3], topology.frames[t, lane]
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
                if lane < j + topology.spans[t, j]:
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
                topology.frames[t, lane][6:10]
            )
            for r in vd.static(range(3)):
                for k in vd.static(range(3)):
                    poses[lane, 3 * r + k] = rotation[r, k]
                    rests[lane, 3 * r + k] = rest[r, k]
                poses[lane, 9 + r] = position[r]
        vd.workgroup_barrier()
        if lane < dofs:
            link = topology.dof_links[t, lane]
            joint = topology.joints[t, link]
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
                topology.frames[t, link][0:3],
            )
            for e in vd.static(range(6)):
                columns[lane, e] = s[e]
        vd.workgroup_barrier()

        # By link: its twist, pose, velocity and the contact force on it.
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
            root = topology.joints[t, lane, 4]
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
            force = vd.tensor.zeros(REAL, (3,))
            for c in range(rows.counts[w, 2]):
                if rows.constraints[w, c, 3] == lane:
                    first = rows.constraints[w, c, 1]
                    for e in vd.static(range(3)):
                        force = force + rows.impulses[w, first + e] * vd.Vector(
                            [
                                rows.contacts[w, c, 3 * e],
                                rows.contacts[w, c, 3 * e + 1],
                                rows.contacts[w, c, 3 * e + 2],
                            ]
                        )
            for k in vd.static(range(3)):
                vd.scatter(sensors.contact_forces, (w, lane, k), force[k] / h)
        vd.workgroup_barrier()

        gravity = parameters.gravity[w]
        for k in range(lane, IMUS, LANES):
            link = layout.imu_links[k]
            frame = layout.imu_frames[k]
            link_rotation = vd.Matrix(
                [
                    [poses[link, 0], poses[link, 1], poses[link, 2]],
                    [poses[link, 3], poses[link, 4], poses[link, 5]],
                    [poses[link, 6], poses[link, 7], poses[link, 8]],
                ]
            )
            root = topology.joints[t, link, 4]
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

        ground = parameters.ground[w]
        follow = layout.ray_link[0]
        yaw = vd.atan2(poses[follow, 3], poses[follow, 0])
        cosine = vd.cos(yaw)
        sine = vd.sin(yaw)
        follow_position = vd.Vector(
            [poses[follow, 9], poses[follow, 10], poses[follow, 11]]
        )
        for k in range(lane, RAYS, LANES):
            offset = layout.rays[k]
            origin = follow_position + vd.Vector(
                [
                    cosine * offset[0] - sine * offset[1],
                    sine * offset[0] + cosine * offset[1],
                    offset[2],
                ]
            )
            normal, plane = ground_plane(terrain, ground, origin)
            # Where the downward ray from the origin meets the plane under it.
            height = (
                plane - normal[0] * origin[0] - normal[1] * origin[1]
            ) / normal[2]
            vd.scatter(sensors.heights, (w, k), height)
