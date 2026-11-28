"""Contact constraints between the pools' free bodies, solved by island (architecture.md 7, design.md "Islands").

Every substep, after the narrowphase:

- `contact_rows` makes each manifold point a friction cone on the one or two bodies it touches, with the CPU
  engine's regularization, stabilization, restitution and material rules (`kernels.constrain`). A slot's point and
  its pair come from the slot (`narrowphase.ContactBuffer`), so a slot's constraint is fixed with no atomics.
- The islands are the connected components of the bodies the cones join, labeled by their smallest body row.
- Each island is one SAP problem (Castro et al. 2022) in its members' coordinates, a free body's six free joint
  dofs and a particle's three linear ones, solved by Newton's method with an exact line search as `kernels.solve`
  does. Small islands factor their dense Hessian, an invocation or a workgroup per island; larger ones solve each
  Newton step by conjugate gradients, a workgroup per island.

A cone's rows are about each body's origin, along world axes: a point row is `d . v` at the point, an angular row
`axis . w`, A's rows signed +1 and B's -1, so a cone's velocity is A's relative to B.

A scene's articulations join the islands as one member per row, solved with their rows' constraints in the
iterative class (`articulated.py`, design.md "Articulations in islands").
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd
from vernon_dsl import lib

from .articulated import (
    ARTICULATED,
    add_link_block,
    add_link_transpose,
    add_tree_block,
    add_tree_transpose,
    body_nodes,
    factor_tree_block,
    link_change,
    link_side,
    link_wrenches,
    moving_column,
    pose_links,
    tree_base,
    tree_block_solve,
    tree_change,
    tree_coordinate,
    tree_dofs,
    tree_fields,
    tree_mass_times,
)
from .bodies import (
    PARTICLE,
    BodyModel,
    BodyState,
    integrate_bodies,
    predict_bodies,
    symmetric_inverse,
)
from .broadphase import (
    HIERARCHY,
    IndexRefit,
    PairFinding,
    ShapeIndex,
    ShapeIndexing,
    ShapeRows,
    StaticTree,
)
from .elements import (
    TET_DAMPING,
    scaled_identity,
    tet_directional,
    tet_hessian_times,
    tet_terms,
)
from .kernels import (
    BOUNCE_SPEED,
    CONE,
    CONE_DELASSUS_FLOOR,
    CONE_SIZE,
    CONSTRAINTS,
    DENSE_ROWS,
    FRICTION_REGULARIZATION,
    INVERSE_PI,
    LINKS,
    NEAR_RIGID_SCALE,
    ROWS,
    SEARCH_MAX_STEP,
    SET_ABSOLUTE_TOLERANCE,
    SET_NEWTON_ITERATIONS,
    SET_RELATIVE_TOLERANCE,
    SET_SEARCH_ITERATIONS,
    SET_SEARCH_TOLERANCE,
    SET_SLEEP_SPEED,
    SET_SLEEP_SPIN,
    SET_SLEEP_TIME,
    SET_STEP,
    SETTINGS,
    SIZE_FIELDS,
    TRIANGLE,
    WORLDS,
    Control,
    Dynamics,
    Parameters,
    Rows,
    SensorLayout,
    Sensors,
    Topology,
    combined,
    constraint_terms,
    row_sizes,
    search_advance,
    sense,
    soft_row,
)
from .kernels import State as TreeState
from .kernels import constrain as constrain_trees
from .kernels import predict as predict_trees
from .kernels import solve as solve_trees
from .narrowphase import (
    MANIFOLD_POINTS,
    POINT_FIELDS,
    POINT_NORMAL,
    POINT_STIFFNESS,
    PRECISE,
    SDF_SLOTS,
    HullTable,
    NarrowPhase,
    SdfTable,
    SurfaceTriangles,
    lower_bound,
    slot_count,
)
from .queries import RAYS
from .sensing import (
    ContactReport,
    cast_rays,
    clear_report,
    link_contact_forces,
    report_contacts,
)
from .solids import SolidElements, element_corner, incident_elements
from .spatial import (
    BODY_DOFS,
    DOFS,
    REAL,
    block_solve,
    congruent,
    factor_block,
    inertia_times,
    quaternion_matrix,
    shifted_inertia,
    tangent_basis,
)
from .template import (
    MAT_DISSIPATION,
    MAT_FIELDS,
    MAT_FRICTION,
    MAT_FRICTION_COMBINE,
    MAT_HYDRO_DISSIPATION,
    MAT_PRIORITY,
    MAT_RESTITUTION,
    MAT_RESTITUTION_COMBINE,
    MAT_ROLLING,
    MAT_SOLREF,
    MAT_STIFFNESS,
    MAT_TORSIONAL,
)
from .tree_rows import RowLayout, placeholder

LANES = 64
SOLVE_LANES = 32
# The most dofs an island of each size class has, by default: classes solved by one invocation per island, then by
# one workgroup per island (architecture.md 7.1). On a GPU one invocation runs an island's Newton iteration and its
# factorization serially, so past a single body's 6 dofs a workgroup, a Hessian row per lane, finishes sooner.
DENSE_CLASSES = (6,)
GROUP_CLASSES = (12, 18, 48, 60)
# The widest workgroup class (a Hessian row per lane), and an iterative island's lanes by default.
GROUP_LANES = 64
# A workgroup class's storage bound in bytes, the portable minimum; in f64 it holds 60 dofs.
GROUP_STORAGE = 16384


def _group_storage(dofs: int, real) -> int:
    """`solve_island_groups`' workgroup storage at `dofs`: the packed Hessian and three vectors."""
    return (dofs * (dofs + 1) // 2 + 3 * dofs) * (8 if real == vd.f64 else 4)


# A pool member's dofs: a free body's `BODY_DOFS`, a particle's three (its linear ones). Its spatial columns
# (angular, then linear) from `6 - width` are its dofs, at its offset in the island's vectors.
PARTICLE_DOFS = 3
# The class of the islands past the bounded classes, solved by conjugate gradients, one past theirs, which also takes
# every island with an articulation and cones that no workgroup class admits; the class of the sleeping islands, which
# nothing solves; the class of an articulation with no cones, which its row's own solve takes; then the sort key past
# every island.
ITERATIVE_CLASS = 5
RESTING_CLASS = ITERATIVE_CLASS + 1
ROW_CLASS = RESTING_CLASS + 1
CLASSES = ROW_CLASS + 1
CLASS_BITS = 4
NO_CLASS = (1 << CLASS_BITS) - 1
# Normal, tangent, bitangent, the witness on A, the witness on B, then which sides turn: 1 for A plus 2 for B. A
# particle or a static side does not, and has no angular rows.
FRAME_TURNS = 15
FRAME_FIELDS = 16
CLASS_DOFS = vd.specialization("CLASS_DOFS", vd.i32)
# The lanes of an iterative island's workgroup (`solve_island_iterations`), which only stride its members and cones.
ISLAND_LANES = vd.specialization("ISLAND_LANES", vd.i32)

# Per step: the most islands a substep labeled, cones whose bodies the labels left apart (0 unless the labeling
# failed), the largest island's bodies, the islands the iterative class solved over the substeps, the most Newton
# iterations an island took, the most conjugate gradient iterations one Newton step took, the most islands that
# slept through a substep, and the conjugate gradient iterations of all islands over the substeps.
STAT_ISLANDS = 0
STAT_UNMERGED = 1
STAT_LARGEST = 2
STAT_ITERATIVE = 3
STAT_ITERATIONS = 4
STAT_CG_ITERATIONS = 5
STAT_RESTING = 6
STAT_CG_WORK = 7
STATS = 8
# The block preconditioner's packed lower triangle per member, its spatial columns' (a particle's uses the linear
# corner).
BLOCK = 21
# Per island: its first sorted member, its members, its cones' range in the sorted slots, its pool members' dofs, its
# articulations' dofs, and 1 when it holds a promoted solid's tet.
ISLAND_FIELDS = 7


@vd.params
class ContactRows:
    # Per slot, A's body row and B's, -1 for a static B; A's is -1 for an empty slot.
    bodies: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write]
    # Per slot its rows, 0 for an empty slot, and its friction coefficient.
    sizes: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    bounds: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    # Per slot its frame along world axes (normal from B toward A, tangent, bitangent, A's witness, B's witness).
    frames: vd.TensorView[REAL, (vd.dyn, FRAME_FIELDS), vd.read_write]
    # Per slot and row: R, then the stabilization velocity; padded to the cone size with 1 and 0.
    fields: vd.TensorView[REAL, (vd.dyn, CONE_SIZE, 2), vd.read_write]


# ---- contact rows ----------------------------------------------------------------------------------------------------


@vd.func
def member_width(link, body):
    """A pool member's dofs in its island's vectors; none for a link, whose articulation's are at its tree base."""
    width = BODY_DOFS
    if link[body, 0] == PARTICLE:
        width = PARTICLE_DOFS
    elif link[body, 0] >= 0:
        width = 0
    return width


@vd.func
def body_center(model, q, body):
    """A body's center of mass along world axes, its inverse rotational inertia about it, and its mass."""
    props = model.inertia[body]
    pose = q[body]
    rotation = quaternion_matrix(pose[0:4])
    local = vd.Matrix(
        [
            [props[4], props[7], props[8]],
            [props[7], props[5], props[9]],
            [props[8], props[9], props[6]],
        ]
    )
    return (
        pose[4:7] + rotation @ props[1:4],
        symmetric_inverse(congruent(rotation, local)),
        props[0],
    )


@vd.func
def point_delassus(center, inverse, mass, point, direction, turns):
    """`J A^-1 J^T` of the row `direction . v` at `point` on one free body, or on a particle when not `turns`."""
    value = vd.dot(direction, direction) / mass
    if turns:
        turn = vd.cross(point - center, direction)
        value = value + vd.dot(turn, inverse @ turn)
    return value


@vd.func
def point_velocity(v, body, origin, point):
    return v[body][3:6] + vd.cross(v[body][0:3], point - origin)


@vd.func
def body_side_terms(model, q, free, frame, side, body):
    point = frame[9:12]
    sign = REAL(1.0)
    if side == 1:
        point = frame[12:15]
        sign = REAL(-1.0)
    center, inverse, mass = body_center(model, q, body)
    turns = model.link[body, 0] != PARTICLE
    masses = vd.Vector(
        [
            point_delassus(center, inverse, mass, point, frame[0:3], turns),
            point_delassus(center, inverse, mass, point, frame[3:6], turns),
            point_delassus(center, inverse, mass, point, frame[6:9], turns),
        ]
    )
    return masses, -sign * vd.dot(
        frame[0:3], point_velocity(free, body, q[body][4:7], point)
    )


@vd.func
def side_terms(
    model, q, free, topology, dynamics, links, slot, side, body, frame, size
):
    """The Delassus diagonal of a cone side's point rows and its share of the free approach speed, nothing for a
    static side. A link side's rows through its tree go to `links` for the solve."""
    masses = vd.tensor.zeros(REAL, (3,))
    approach = REAL(0.0)
    if body >= 0:
        if ARTICULATED == 1:
            if model.link[body, 0] >= 0:
                masses, free_speed = link_side(
                    topology,
                    dynamics,
                    links,
                    slot,
                    model.link[body, 0],
                    model.link[body, 1],
                    frame,
                    side,
                    size,
                )
                approach = -free_speed
            else:
                masses, approach = body_side_terms(
                    model, q, free, frame, side, body
                )
        else:
            masses, approach = body_side_terms(
                model, q, free, frame, side, body
            )
    return masses, approach


@vd.func
def side_weight(model, topology, body):
    """A side's translational `body_invweight0`, the diagonal MuJoCo weighs a soft contact by in place of the point's
    Delassus diagonal: a link's at its tree's reference configuration (`Topology.weights`), a free body's or a
    particle's inverse mass, none for a static side."""
    weight = REAL(0.0)
    if body >= 0:
        mass = model.inertia[body, 0]
        if mass > 0.0:
            weight = 1.0 / mass
        if ARTICULATED == 1:
            if model.link[body, 0] >= 0:
                weight = topology.weights[
                    model.link[body, 0], model.link[body, 1], 0
                ]
    return weight


@vd.func
def relative_velocity(v, q, a_body, b_body, frame):
    """Side A's witness's velocity and angular velocity less side B's at the bodies' velocities `v`, a static side
    still: along the cone's axes, its rows' speeds (`side_rows`)."""
    linear = vd.tensor.zeros(REAL, (3,))
    angular = vd.tensor.zeros(REAL, (3,))
    if a_body >= 0:
        linear = linear + point_velocity(v, a_body, q[a_body][4:7], frame[9:12])
        angular = angular + v[a_body][0:3]
    if b_body >= 0:
        linear = linear - point_velocity(
            v, b_body, q[b_body][4:7], frame[12:15]
        )
        angular = angular - v[b_body][0:3]
    return linear, angular


@vd.params
class LiveSlots:
    """The step's live contact slots, the buffer's prefix of the written pairs' manifolds and the SDF pairs found
    (`ContactBuffer`). The slot kernels and sorts launch over these counts, so their cost follows the contacts, not the
    tier; a slot past them keeps whatever an earlier step left in it."""

    # The live slots, and the incidence entries, two per live slot.
    slots: vd.TensorView[vd.u32, (1,), vd.read_write]
    entries: vd.TensorView[vd.u32, (1,), vd.read_write]


@vd.kernel(workgroup_size=(1, 1, 1))
def count_live_slots(
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contact_found: vd.TensorView[vd.u32, (1,), vd.read],
    live: LiveSlots,
    slot_groups: vd.TensorView[vd.u32, (3,), vd.write],
    entry_groups: vd.TensorView[vd.u32, (3,), vd.write],
    pair_capacity: vd.u32,
    sdf_capacity: vd.u32,
) -> None:
    """The live slots, and the grids of a slot per lane and an entry per lane over them. Without SDF slots the
    narrowphase writes no `contact_found`."""
    slots = vd.min(pair_counts[0], pair_capacity) * MANIFOLD_POINTS
    if sdf_capacity > 0:
        slots = slots + vd.min(contact_found[0], sdf_capacity) * SDF_SLOTS
    live.slots[0] = slots
    live.entries[0] = 2 * slots
    slot_groups[0] = (slots + LANES - 1) // LANES
    entry_groups[0] = (2 * slots + LANES - 1) // LANES
    for axis in vd.static(range(1, 3)):
        slot_groups[axis] = vd.u32(1)
        entry_groups[axis] = vd.u32(1)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def contact_rows(
    shapes: ShapeRows,
    owners: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    model: BodyModel,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    free: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    materials: vd.TensorView[REAL, (vd.dyn, MAT_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    contact_points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.read],
    rows: ContactRows,
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.write],
    topology: Topology,
    dynamics: Dynamics,
    links: vd.TensorView[REAL, (vd.dyn, 2, CONE_SIZE, 6), vd.read_write],
    live: LiveSlots,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Live slot `c`'s cone, of the contact point the slot holds, or an empty slot; its impulse is zero until the
    solve. A side on a link takes its rows through the tree, which go to `links` (`articulated.py`)."""
    c = gid[0]
    if c < live.slots[0]:
        slot = vd.i32(c)
        pair = contact_slots[slot]
        a_body = -1
        b_body = -1
        size = 0
        friction = REAL(0.0)
        frame = vd.tensor.zeros(REAL, (FRAME_FIELDS,))
        fields = vd.tensor.zeros(REAL, (CONE_SIZE, 2))
        for e in vd.static(range(CONE_SIZE)):
            fields = fields.at[e, 0].set(1.0)
        normal_mass = REAL(1.0)
        vacant = False
        # A stale slot names a pair past the written ones (`ContactBuffer`).
        if pair < vd.i32(pair_counts[0]):
            if pair >= 0:
                h = settings[SET_STEP]
                a = pairs[pair, 0]
                b = pairs[pair, 1]
                if b < -1:
                    b = owners[-2 - b]
                a_body = shapes.body[a]
                b_body = shapes.body[b]
                record = contact_points[slot]
                on_a = record[0:3]
                on_b = record[3:6]
                distance = record[6]
                normal = record[POINT_NORMAL : POINT_NORMAL + 3]
                tangent, bitangent = tangent_basis(normal)
                material_a = materials[shapes.material[a]]
                material_b = materials[shapes.material[b]]
                friction_mode_a = material_a[MAT_FRICTION_COMBINE]
                friction_mode_b = material_b[MAT_FRICTION_COMBINE]
                priority_a = material_a[MAT_PRIORITY]
                priority_b = material_b[MAT_PRIORITY]
                friction = combined(
                    material_a[MAT_FRICTION],
                    material_b[MAT_FRICTION],
                    friction_mode_a,
                    friction_mode_b,
                    priority_a,
                    priority_b,
                )
                torsional = combined(
                    material_a[MAT_TORSIONAL],
                    material_b[MAT_TORSIONAL],
                    friction_mode_a,
                    friction_mode_b,
                    priority_a,
                    priority_b,
                )
                rolling = combined(
                    material_a[MAT_ROLLING],
                    material_b[MAT_ROLLING],
                    friction_mode_a,
                    friction_mode_b,
                    priority_a,
                    priority_b,
                )
                restitution = combined(
                    material_a[MAT_RESTITUTION],
                    material_b[MAT_RESTITUTION],
                    material_a[MAT_RESTITUTION_COMBINE],
                    material_b[MAT_RESTITUTION_COMBINE],
                    priority_a,
                    priority_b,
                )
                ka = material_a[MAT_STIFFNESS]
                kb = material_b[MAT_STIFFNESS]
                stiffness = vd.max(ka, kb)
                if ka > 0.0 and kb > 0.0:
                    stiffness = ka * kb / (ka + kb)
                compliance_time = (
                    material_a[MAT_DISSIPATION] + material_b[MAT_DISSIPATION]
                )
                # The soft constraint (solref, solimp, impratio) is a side's own, or of two the higher priority's,
                # else mixed as MuJoCo mixes two geoms of equal `solmix`: solimp and standard solrefs averaged,
                # direct solrefs the smaller of each entry.
                soft_a = material_a[MAT_SOLREF] != 0.0
                soft_b = material_b[MAT_SOLREF] != 0.0
                averaged = (
                    material_a[MAT_SOLREF] > 0.0
                    and material_b[MAT_SOLREF] > 0.0
                )
                soft = vd.tensor.zeros(REAL, (8,))
                for e in vd.static(range(8)):
                    value_a = material_a[MAT_SOLREF + e]
                    value_b = material_b[MAT_SOLREF + e]
                    value = value_a
                    if soft_b:
                        if not soft_a or priority_b > priority_a:
                            value = value_b
                        elif priority_a == priority_b:
                            value = vd.min(value_a, value_b)
                            if e >= 2 or averaged:
                                value = 0.5 * (value_a + value_b)
                    soft = soft.at[e].set(value)
                softened = soft_a or soft_b
                if record[POINT_STIFFNESS] > 0.0:
                    softened = False
                    stiffness = record[POINT_STIFFNESS]
                    compliance_time = (
                        material_a[MAT_HYDRO_DISSIPATION]
                        + material_b[MAT_HYDRO_DISSIPATION]
                    )
                turns = 0
                if a_body >= 0 and model.link[a_body, 0] != PARTICLE:
                    turns = 1
                if b_body >= 0 and model.link[b_body, 0] != PARTICLE:
                    turns = turns + 2
                turning = friction > 0.0 and turns != 0
                spins = (
                    turning
                    and torsional > 0.0
                    and (CONE_SIZE == 4 or CONE_SIZE == 6)
                )
                rolls = turning and rolling > 0.0 and CONE_SIZE >= 5
                size = 3
                first_roll = 3
                if spins:
                    size = 4
                    first_roll = 4
                if rolls:
                    size = size + 2

                # The Delassus diagonal of the point rows, summed over both sides, and the free approach speed.
                frame = vd.Vector(
                    [normal, tangent, bitangent, on_a, on_b, REAL(turns)]
                )
                masses, approach = side_terms(
                    model,
                    q,
                    free,
                    topology,
                    dynamics,
                    links,
                    slot,
                    0,
                    a_body,
                    frame,
                    size,
                )
                masses_b, approach_b = side_terms(
                    model,
                    q,
                    free,
                    topology,
                    dynamics,
                    links,
                    slot,
                    1,
                    b_body,
                    frame,
                    size,
                )
                masses = masses + masses_b
                normal_mass = masses[0]
                approach = approach + approach_b
                tangential = (
                    FRICTION_REGULARIZATION * 0.5 * (masses[1] + masses[2])
                )
                regularization = NEAR_RIGID_SCALE * masses[0]
                dissipation = h * INVERSE_PI
                rigid = True
                if stiffness > 0.0:
                    compliant = 1.0 / (h * stiffness * (h + compliance_time))
                    if compliant > regularization:
                        regularization = compliant
                        dissipation = compliance_time
                        rigid = False
                stabilization = -distance / (h + dissipation)
                # A side's stiffness is the contact's spring over a soft constraint. Short of touching a soft
                # constraint's slot stays empty, as MuJoCo makes no constraint there, so the step that closes the
                # gap ends inside it rather than stopping at the surface.
                # A soft cone's rows hold back their speeds at the step's start by the factor `1 - h B` (`soft_row`).
                kept = REAL(0.0)
                linear = vd.tensor.zeros(REAL, (3,))
                angular = vd.tensor.zeros(REAL, (3,))
                if stiffness == 0.0 and softened:
                    if distance < 0.0:
                        linear, angular = relative_velocity(
                            v, q, a_body, b_body, frame
                        )
                        regularization, stabilization, kept = soft_row(
                            soft,
                            distance,
                            vd.abs(distance),
                            vd.dot(normal, linear),
                            side_weight(model, topology, a_body)
                            + side_weight(model, topology, b_body),
                            h,
                        )
                        tangential = regularization / soft[7]
                        rigid = False
                    else:
                        vacant = True
                # A rigid contact closing faster than the bounce speed leaves at the restitution's share of that
                # speed; `R = s W` stops short of the target by s / (1 + s), which the target makes up.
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
                for row in vd.static(range(1, CONE_SIZE)):
                    if row < size:
                        share = tangential
                        speed = vd.dot(tangent, linear)
                        if row == 2:
                            speed = vd.dot(bitangent, linear)
                        if row >= 3:
                            ratio = friction / rolling
                            axis = bitangent
                            if row < first_roll:
                                ratio = friction / torsional
                                axis = normal
                            elif row == first_roll:
                                axis = tangent
                            share = tangential * ratio * ratio
                            speed = vd.dot(axis, angular)
                        fields = fields.at[row, 0].set(share)
                        fields = fields.at[row, 1].set(kept * speed)
        # No dof moves the point along the normal (a link its joints hold there, as a hinge about the normal): the
        # cone's normal impulse would act on nothing and its regularization vanish, so the slot stays empty.
        if normal_mass <= CONE_DELASSUS_FLOOR or vacant:
            a_body = -1
            b_body = -1
            size = 0
            friction = REAL(0.0)
            for e in vd.static(range(CONE_SIZE)):
                fields = fields.at[e, 0].set(1.0)
                fields = fields.at[e, 1].set(0.0)
        rows.bodies[c, 0] = a_body
        rows.bodies[c, 1] = b_body
        rows.sizes[c] = size
        rows.bounds[c] = friction
        rows.frames[c] = frame
        for row in vd.static(range(CONE_SIZE)):
            rows.fields[c, row, 0] = fields[row, 0]
            rows.fields[c, row, 1] = fields[row, 1]
            impulses[c, row] = 0.0


# ---- islands ---------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def reset_labels(
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        labels[i] = vd.i32(i)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def copy_labels(
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    hooks: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        hooks[i] = labels[i]


@vd.kernel(workgroup_size=(LANES, 1, 1))
def hook_edges(
    bodies: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    hooks: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    live: LiveSlots,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Hooks the larger of a cone's two nodes' trees onto the smaller's root. Every label names a root after
    `compress_labels`, and the hooks go to a copy, so the roots read here do not move while the hooks land."""
    c = gid[0]
    if c < live.slots[0]:
        a = bodies[c, 0]
        b = bodies[c, 1]
        if a >= 0 and b >= 0:
            root_a = labels[nodes[a]]
            root_b = labels[nodes[b]]
            if root_a != root_b:
                vd.atomic_min(
                    hooks, vd.max(root_a, root_b), vd.min(root_a, root_b)
                )


@vd.kernel(workgroup_size=(LANES, 1, 1))
def hook_elements(
    solids: SolidElements,
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    hooks: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Hooks each tet's corners' trees with its first corner's, as `hook_edges` a cone's two."""
    e = vd.i32(gid[0])
    if e < solids.indices[0]:
        root = labels[nodes[element_corner(solids, e, 0)]]
        for k in vd.static(range(1, 4)):
            other = labels[nodes[element_corner(solids, e, k)]]
            if other != root:
                vd.atomic_min(hooks, vd.max(root, other), vd.min(root, other))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def compress_labels(
    hooks: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Points each body at its new root: a hook only goes to a smaller root, so the chase ends."""
    i = gid[0]
    if i < count:
        root = labels[i]
        while hooks[root] != root:
            root = hooks[root]
        labels[i] = root


@vd.kernel(workgroup_size=(LANES, 1, 1))
def count_unmerged(
    bodies: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    live: LiveSlots,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    c = gid[0]
    if c < live.slots[0]:
        a = bodies[c, 0]
        b = bodies[c, 1]
        if a >= 0 and b >= 0:
            if labels[nodes[a]] != labels[nodes[b]]:
                vd.atomic_add(stats, STAT_UNMERGED, vd.i32(1))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def body_keys(
    active: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    count: vd.u32,
    sentinel: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A member's island key: its label for a live node, past every island otherwise, so an articulation's links
    other than the one naming its node are no members."""
    i = gid[0]
    if i < count:
        key = sentinel
        if active[i] != 0 and nodes[i] == vd.i32(i):
            key = vd.u32(labels[i])
        keys[i] = key
        values[i] = i


@vd.kernel(workgroup_size=(LANES, 1, 1))
def slot_keys(
    bodies: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    labels: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    live: LiveSlots,
    sentinel: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    c = gid[0]
    if c < live.slots[0]:
        key = sentinel
        a = bodies[c, 0]
        if a >= 0:
            key = vd.u32(labels[nodes[a]])
        keys[c] = key
        values[c] = c


@vd.kernel(workgroup_size=(LANES, 1, 1))
def island_heads(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    flags: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Flags the first body of each island in the sorted order; a label is a body row, so below the capacity."""
    p = gid[0]
    if p < capacity:
        key = sorted_keys[p]
        head = key < capacity
        if p > 0:
            head = head and sorted_keys[p - 1] != key
        flag = vd.u32(0)
        if head:
            flag = vd.u32(1)
        flags[p] = flag


@vd.kernel(workgroup_size=(LANES, 1, 1))
def island_table(
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    island_count: vd.TensorView[vd.u32, (1,), vd.read],
    sorted_slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    islands: vd.TensorView[vd.i32, (vd.dyn, ISLAND_FIELDS), vd.write],
    local: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    island_of: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    class_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    class_values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    live: LiveSlots,
    topology: Topology,
    solids: SolidElements,
    capacity: vd.u32,
    class_dofs: vd.Tensor[vd.i32, (ITERATIVE_CLASS,)],
    group_class: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Island `j`'s row of `islands` and its class: with an articulation `ROW_CLASS` without cones, else the
    first workgroup class (from `group_class`) whose most dofs admit its pool and articulation dofs, else the
    iterative class; without one the resting class when all its bodies sleep, else the first size class whose most
    dofs `class_dofs` admits it, else the iterative class; and the iterative class whenever it holds a tet, unless it
    rests. Each member's dof offset in its island, and its island. A sleeping body that touches an awake one is in an
    awake island, which wakes it; an articulation never sleeps."""
    j = gid[0]
    if j < capacity:
        size_class = vd.u32(NO_CLASS)
        islands_found = island_count[0]
        if j == 0:
            vd.atomic_max(stats, STAT_ISLANDS, vd.i32(islands_found))
        if j < islands_found:
            start = vd.i32(starts[j])
            key = sorted_keys[start]
            end = start + 1
            while end < vd.i32(capacity) and sorted_keys[end] == key:
                end += 1
            count = end - start
            first = lower_bound(sorted_slots, vd.i32(live.slots[0]), key)
            last = lower_bound(sorted_slots, vd.i32(live.slots[0]), key + 1)
            # A body is in one island, so each body's offset has one writer.
            resting = True
            articulated = False
            elastic = 0
            dofs = 0
            tree_part = 0
            for p in range(start, end):
                member = vd.i32(members[p])
                vd.scatter(local, (member,), dofs)
                vd.scatter(island_of, (member,), vd.i32(j))
                if asleep[member] == 0:
                    resting = False
                begin, finish = incident_elements(solids, member)
                if finish > begin:
                    elastic = 1
                if link[member, 0] >= 0:
                    articulated = True
                    if ARTICULATED == 1:
                        tree_part = tree_part + tree_dofs(
                            topology, link[member, 0]
                        )
                dofs = dofs + member_width(link, member)
            islands[j, 0] = start
            islands[j, 1] = count
            islands[j, 2] = first
            islands[j, 3] = last
            islands[j, 4] = dofs
            islands[j, 5] = tree_part
            islands[j, 6] = elastic
            size_class = vd.u32(ITERATIVE_CLASS)
            for bound in vd.static(range(ITERATIVE_CLASS - 1, -1, -1)):
                if dofs <= class_dofs[bound]:
                    size_class = vd.u32(bound)
            if resting:
                size_class = vd.u32(RESTING_CLASS)
            if articulated:
                size_class = vd.u32(ITERATIVE_CLASS)
                for bound in vd.static(range(ITERATIVE_CLASS - 1, -1, -1)):
                    if (
                        bound >= group_class
                        and dofs + tree_part <= class_dofs[bound]
                    ):
                        size_class = vd.u32(bound)
                if last == first:
                    size_class = vd.u32(ROW_CLASS)
            if elastic != 0 and size_class != vd.u32(RESTING_CLASS):
                size_class = vd.u32(ITERATIVE_CLASS)
            vd.atomic_max(stats, STAT_LARGEST, count)
        class_keys[j] = size_class
        class_values[j] = j


@vd.kernel(workgroup_size=(LANES, 1, 1))
def class_ranges(
    sorted_classes: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Per size class the first of its islands in the class order, and how many."""
    size_class = gid[0]
    if size_class < CLASSES:
        first = lower_bound(sorted_classes, vd.i32(capacity), size_class)
        last = lower_bound(sorted_classes, vd.i32(capacity), size_class + 1)
        ranges[size_class, 0] = first
        ranges[size_class, 1] = last - first


@vd.kernel(workgroup_size=(1, 1, 1))
def class_grid(
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.read],
    groups: vd.TensorView[vd.u32, (3,), vd.write],
    size_class: vd.i32,
    lanes: vd.u32,
    limit: vd.u32,
) -> None:
    count = vd.u32(ranges[size_class, 1])
    groups[0] = vd.min((count + lanes - 1) // lanes, limit)
    groups[1] = vd.u32(1)
    groups[2] = vd.u32(1)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def settle_islands(
    model: BodyModel,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    rest: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    members: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    islands: vd.TensorView[vd.i32, (vd.dyn, ISLAND_FIELDS), vd.read],
    island_count: vd.TensorView[vd.u32, (1,), vd.read],
    class_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """After the solve, island `j`'s sleep: a sleeping island keeps still. In an awake one each body's rest time grows
    by the substep while its center and spin are slow and restarts otherwise, and the island sleeps, still, once its
    least rested body has rested for the sleep time."""
    j = gid[0]
    if j == 0:
        vd.atomic_max(stats, STAT_RESTING, ranges[RESTING_CLASS, 1])
    if j < capacity:
        if j < island_count[0]:
            start = islands[j, 0]
            end = start + islands[j, 1]
            sleeping = class_keys[j] == vd.u32(RESTING_CLASS)
            if not sleeping:
                h = settings[SET_STEP]
                sleep_time = settings[SET_SLEEP_TIME]
                speed = settings[SET_SLEEP_SPEED]
                spin = settings[SET_SLEEP_SPIN]
                least = REAL(0.0)
                for p in range(start, end):
                    body = vd.i32(members[p])
                    v = velocity[body]
                    center = (
                        quaternion_matrix(q[body][0:4])
                        @ model.inertia[body][1:4]
                    )
                    moving = v[3:6] + vd.cross(v[0:3], center)
                    rested = REAL(0.0)
                    if (
                        model.link[body, 0] < 0
                        and vd.norm(moving) < speed
                        and vd.norm(v[0:3]) < spin
                    ):
                        rested = rest[body] + h
                    vd.scatter(rest, (body,), rested)
                    if p == start or rested < least:
                        least = rested
                sleeping = sleep_time > 0.0 and least >= sleep_time
            flag = 0
            if sleeping:
                flag = 1
            for p in range(start, end):
                body = vd.i32(members[p])
                vd.scatter(asleep, (body,), flag)
                if sleeping:
                    for e in vd.static(range(6)):
                        vd.scatter(velocity, (body, e), REAL(0.0))


@vd.kernel(workgroup_size=(LANES, 1, 1))
def resting_impulses(
    rows: ContactRows,
    nodes: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    island_of: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    class_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.write],
    live: LiveSlots,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A sleeping island's cones carry the impulses its rest takes, those at zero velocity, so its contact forces still
    hold its weight."""
    c = gid[0]
    if c < live.slots[0]:
        a = rows.bodies[c, 0]
        if a >= 0:
            if class_keys[island_of[nodes[a]]] == vd.u32(RESTING_CLASS):
                impulse, _ = cone_impulse(
                    rows, vd.i32(c), vd.tensor.zeros(REAL, (CONE_SIZE,))
                )
                impulses[c] = impulse


@vd.kernel(workgroup_size=(LANES, 1, 1))
def incidence_keys(
    bodies: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    live: LiveSlots,
    sentinel: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Entry `2 slot + side` of each live slot keyed by the side's body row, or past every row for a static side or
    an empty slot; sorted stably, each body's cones are a run in slot order."""
    entry = gid[0]
    if entry < live.entries[0]:
        slot = entry // 2
        key = sentinel
        body = bodies[slot, entry % 2]
        if bodies[slot, 0] >= 0 and body >= 0:
            key = vd.u32(body)
        keys[entry] = key
        values[entry] = entry


# ---- dense island solve ----------------------------------------------------------------------------------------------


@vd.func
def side_rows(rows, q, slot, side, size):
    """Slot `slot`'s cone rows on one side (0 for A, 1 for B), each (angular, linear) about the body's origin and
    signed; zero for a static side and past `size`."""
    body = rows.bodies[slot, side]
    frame = rows.frames[slot]
    normal = frame[0:3]
    tangent = frame[3:6]
    bitangent = frame[6:9]
    point = frame[9:12]
    sign = REAL(1.0)
    turn_bit = 1
    if side == 1:
        point = frame[12:15]
        sign = REAL(-1.0)
        turn_bit = 2
    turns = (vd.i32(frame[FRAME_TURNS]) & turn_bit) != 0
    jacobian = vd.tensor.zeros(REAL, (CONE_SIZE, 6))
    if body >= 0:
        arm = point - q[body][4:7]
        for k in vd.static(range(3)):
            direction = frame[3 * k : 3 * k + 3]
            moment = vd.cross(arm, direction)
            for e in vd.static(range(3)):
                if turns:
                    jacobian = jacobian.at[k, e].set(sign * moment[e])
                jacobian = jacobian.at[k, 3 + e].set(sign * direction[e])
        first_roll = 3
        if size == 4 or size == 6:
            first_roll = 4
        for k in vd.static(range(3, CONE_SIZE)):
            if k < size and turns:
                axis = bitangent
                if k < first_roll:
                    axis = normal
                elif k == first_roll:
                    axis = tangent
                for e in vd.static(range(3)):
                    jacobian = jacobian.at[k, e].set(sign * axis[e])
    return jacobian


@vd.func
def side_width(rows, slot, side):
    """A cone side's member width: a free body turns, a particle does not."""
    bit = 1
    if side == 1:
        bit = 2
    width = PARTICLE_DOFS
    if (vd.i32(rows.frames[slot, FRAME_TURNS]) & bit) != 0:
        width = BODY_DOFS
    return width


@vd.func
def side_velocity(jacobian, x, offset, width):
    """The rows' velocities from the island's velocity `x` for a member of `width` at `offset`, or none for a static
    side (offset -1)."""
    velocities = vd.tensor.zeros(REAL, (CONE_SIZE,))
    if offset >= 0:
        lead = BODY_DOFS - width
        for k in vd.static(range(CONE_SIZE)):
            value = REAL(0.0)
            for e in vd.static(range(BODY_DOFS)):
                if e >= lead:
                    value = value + jacobian[k, e] * x[offset + e - lead]
            velocities = velocities.at[k].set(value)
    return velocities


@vd.func
def cone_fields(rows, slot):
    regularizations = vd.tensor.zeros(REAL, (CONE_SIZE,))
    stabilizations = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for k in vd.static(range(CONE_SIZE)):
        regularizations = regularizations.at[k].set(rows.fields[slot, k, 0])
        stabilizations = stabilizations.at[k].set(rows.fields[slot, k, 1])
    return regularizations, stabilizations


@vd.func
def cone_places(rows, local, slot):
    """A cone's members' dof offsets in their island and widths, offset -1 for a static B."""
    offset_b = -1
    if rows.bodies[slot, 1] >= 0:
        offset_b = local[rows.bodies[slot, 1]]
    return (
        local[rows.bodies[slot, 0]],
        side_width(rows, slot, 0),
        offset_b,
        side_width(rows, slot, 1),
    )


@vd.func
def cone_motion(rows, q, local, slot, x, direction):
    """A cone's velocity at the island's velocity `x` and its change along `direction`."""
    size = rows.sizes[slot]
    offset_a, width_a, offset_b, width_b = cone_places(rows, local, slot)
    jacobian_a = side_rows(rows, q, slot, 0, size)
    jacobian_b = side_rows(rows, q, slot, 1, size)
    velocities = side_velocity(
        jacobian_a, x, offset_a, width_a
    ) + side_velocity(jacobian_b, x, offset_b, width_b)
    changes = side_velocity(
        jacobian_a, direction, offset_a, width_a
    ) + side_velocity(jacobian_b, direction, offset_b, width_b)
    return velocities, changes


@vd.func
def cone_impulse(rows, slot, velocities):
    """A cone's impulse and G at its rows' `velocities`."""
    regularizations, stabilizations = cone_fields(rows, slot)
    return constraint_terms(
        CONE,
        rows.sizes[slot],
        rows.bounds[slot],
        velocities,
        regularizations,
        stabilizations,
    )


@vd.func
def body_inertia(model, q, body):
    """A body's mass, its moment `m c` and its rotational inertia about its origin, along world axes."""
    props = model.inertia[body]
    rotation = quaternion_matrix(q[body][0:4])
    mass = props[0]
    center = rotation @ props[1:4]
    about_center = congruent(
        rotation,
        vd.Matrix(
            [
                [props[4], props[7], props[8]],
                [props[7], props[5], props[9]],
                [props[8], props[9], props[6]],
            ]
        ),
    )
    return mass, mass * center, shifted_inertia(mass, center, about_center)


@vd.func
def member_block(vector, offset, width):
    """A member's entries of an island vector as its six spatial ones, zero past its dofs."""
    values = vd.tensor.zeros(REAL, (BODY_DOFS,))
    lead = BODY_DOFS - width
    for e in vd.static(range(BODY_DOFS)):
        if e >= lead:
            values = values.at[e].set(vector[offset + e - lead])
    return values


@vd.func
def with_block(vector, offset, width, values):
    """`vector` with a member's dofs set from its six spatial `values`."""
    lead = BODY_DOFS - width
    for e in vd.static(range(BODY_DOFS)):
        if e >= lead:
            vector = vector.at[offset + e - lead].set(values[e])
    return vector


@vd.func
def store_block(vector, offset, width, values):
    """Writes a member's dofs of the device vector `vector` from its six spatial `values`."""
    lead = BODY_DOFS - width
    for e in vd.static(range(BODY_DOFS)):
        if e >= lead:
            vd.scatter(vector, offset + e - lead, values[e])


@vd.func
def write_velocity(velocity, body, width, values):
    """A body's solved velocity from its six spatial `values`; a particle's angular velocity stays zero."""
    lead = BODY_DOFS - width
    for e in vd.static(range(BODY_DOFS)):
        value = REAL(0.0)
        if e >= lead:
            value = values[e]
        vd.scatter(velocity, (body, e), value)


@vd.func
def mass_row(mass, moment, rotational, p):
    """Row `p` of a body's mass block about its origin, which is symmetric, so its column `p`."""
    unit = vd.tensor.zeros(REAL, (6,)).at[p].set(1.0)
    return inertia_times(mass, moment, rotational, unit[0:3], unit[3:6])


@vd.func
def mass_times(model, q, members, local, start, count, x):
    """The island's block diagonal mass matrix times `x`, a member's spatial inertia about its origin per block; a
    particle's origin is its center, so its block is `m` on its linear dofs."""
    product = vd.tensor.zeros(REAL, (CLASS_DOFS,))
    for b in range(count):
        body = vd.i32(members[start + b])
        width = member_width(model.link, body)
        mass, moment, rotational = body_inertia(model, q, body)
        values = member_block(x, local[body], width)
        block = inertia_times(
            mass, moment, rotational, values[0:3], values[3:6]
        )
        product = with_block(product, local[body], width, block)
    return product


@vd.func
def packed_index(i, j):
    index = i * (i + 1) // 2 + j
    if j > i:
        index = j * (j + 1) // 2 + i
    return index


@vd.func
def block_entry(jacobian_i, weighted_j, p, r):
    value = REAL(0.0)
    for k in vd.static(range(CONE_SIZE)):
        value = value + jacobian_i[k, p] * weighted_j[k, r]
    return value


@vd.func
def add_entry(system, index, value):
    vd.scatter(system, index, system[index] + value)


@vd.func
def add_diagonal_block(system, base, jacobian, weighted, offset, width):
    """Adds the lower triangle of `J^T (G J)` at a member's diagonal block."""
    lead = BODY_DOFS - width
    for p in vd.static(range(BODY_DOFS)):
        for r in vd.static(range(p + 1)):
            if r >= lead:
                index = packed_index(offset + p - lead, offset + r - lead)
                add_entry(
                    system, base + index, block_entry(jacobian, weighted, p, r)
                )


@vd.func
def add_coupling_block(
    system, base, jacobian_a, weighted_b, offset_a, width_a, offset_b, width_b
):
    """Adds `J_a^T (G J_b)` at the block coupling two members, which the packed triangle holds once."""
    lead_a = BODY_DOFS - width_a
    lead_b = BODY_DOFS - width_b
    for p in vd.static(range(BODY_DOFS)):
        for r in vd.static(range(BODY_DOFS)):
            if p >= lead_a and r >= lead_b:
                index = packed_index(
                    offset_a + p - lead_a, offset_b + r - lead_b
                )
                add_entry(
                    system,
                    base + index,
                    block_entry(jacobian_a, weighted_b, p, r),
                )


@vd.func
def write_mass_matrix(
    system, base, model, q, members, local, start, count, dofs
):
    """The packed lower triangle of the island's mass matrix at `base`: per member its rows of `mass_row`."""
    for e in range(dofs * (dofs + 1) // 2):
        vd.scatter(system, base + e, REAL(0.0))
    for b in range(count):
        body = vd.i32(members[start + b])
        offset = local[body]
        lead = BODY_DOFS - member_width(model.link, body)
        mass, moment, rotational = body_inertia(model, q, body)
        for p in vd.static(range(BODY_DOFS)):
            if p >= lead:
                column = mass_row(mass, moment, rotational, p)
                for r in vd.static(range(p + 1)):
                    if r >= lead:
                        vd.scatter(
                            system,
                            base
                            + packed_index(
                                offset + p - lead, offset + r - lead
                            ),
                            column[r],
                        )


@vd.func
def newton_step(
    model,
    rows,
    q,
    members,
    local,
    start,
    count,
    sorted_slots,
    first,
    last,
    x,
    target,
    gradient,
    system,
    base,
    dofs,
    search_iterations,
    search_tolerance,
):
    """`x` moved along `-H^-1 gradient` by the exact line search, as `kernels.solve`, `H` packed in `system` at
    `base`; the island's first `dofs` entries are its own, past them the padding's direction is zero."""
    # `H = L D L^T` in place: column `col` keeps `D[col] L[i, col]` and the diagonal keeps `D`. Runtime loops: unrolled
    # over the class's dofs the elimination is too large a kernel to compile quickly.
    solved = -gradient
    for col in range(dofs):
        inverse = 1.0 / system[base + col * (col + 3) // 2]
        for j in range(col + 1, dofs):
            factor = system[base + j * (j + 1) // 2 + col] * inverse
            for i in range(j, dofs):
                entry = base + i * (i + 1) // 2 + j
                vd.scatter(
                    system,
                    entry,
                    system[entry]
                    - system[base + i * (i + 1) // 2 + col] * factor,
                )
            solved = solved.at[j].add(-factor * solved[col])
    direction = vd.tensor.zeros(REAL, (CLASS_DOFS,))
    for back in range(dofs):
        k = dofs - 1 - back
        value = solved[k] / system[base + k * (k + 3) // 2]
        direction = direction.at[k].set(value)
        for i in range(k):
            solved = solved.at[i].add(
                -system[base + k * (k + 1) // 2 + i] * value
            )

    # A safeguarded Newton search for the root of the cost's derivative along the direction, which grows along the
    # line since the cost is convex.
    pushed = mass_times(model, q, members, local, start, count, direction)
    curvature = REAL(0.0)
    offset = REAL(0.0)
    slope = REAL(0.0)
    for e in vd.static(range(CLASS_DOFS)):
        curvature = curvature + direction[e] * pushed[e]
        offset = offset + (x[e] - target[e]) * pushed[e]
        slope = slope + gradient[e] * direction[e]
    step = REAL(1.0)
    low = REAL(0.0)
    high = REAL(SEARCH_MAX_STEP)
    trial = REAL(SEARCH_MAX_STEP)
    attempt = 0
    searching = True
    while searching and attempt <= search_iterations:
        first_derivative = offset + trial * curvature
        second_derivative = curvature
        for i in range(first, last):
            slot = vd.i32(sorted_slots[i])
            velocities, changes = cone_motion(
                rows, q, local, slot, x, direction
            )
            impulse, g = cone_impulse(rows, slot, velocities + trial * changes)
            first_derivative = first_derivative - vd.dot(impulse, changes)
            second_derivative = second_derivative + vd.dot(changes, g @ changes)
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
        attempt = attempt + 1
    return x + step * direction


@vd.kernel(workgroup_size=(SOLVE_LANES, 1, 1))
def solve_islands(
    model: BodyModel,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    free: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    rows: ContactRows,
    members: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    local: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    islands: vd.TensorView[vd.i32, (vd.dyn, ISLAND_FIELDS), vd.read],
    by_class: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.read],
    sorted_slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.write],
    system: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    size_class: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """An island of class `size_class`, at most CLASS_DOFS dofs, per invocation.
    Entries past the island's dofs stay zero."""
    # The Hessian's packed triangle lives in `system`, a slice per invocation, rather than in private memory: each
    # functional update of a private array copies it, and at 24 dofs D3D12 keeps the copies, a few hundred kilobytes
    # per lane, under which the device hangs.
    t = vd.i32(gid[0])
    if t < ranges[size_class, 1]:
        island = vd.i32(by_class[ranges[size_class, 0] + t])
        start = islands[island, 0]
        count = islands[island, 1]
        first = islands[island, 2]
        last = islands[island, 3]
        dofs = islands[island, 4]
        x = vd.tensor.zeros(REAL, (CLASS_DOFS,))
        target = vd.tensor.zeros(REAL, (CLASS_DOFS,))
        # D = 1 / diag(M), for the convergence norms.
        scales = vd.tensor.zeros(REAL, (CLASS_DOFS,))
        for b in range(count):
            body = vd.i32(members[start + b])
            offset = local[body]
            width = member_width(model.link, body)
            mass, unused_moment, rotational = body_inertia(model, q, body)
            x = with_block(x, offset, width, v[body])
            target = with_block(target, offset, width, free[body])
            inverse_mass = 1.0 / mass
            diagonal = vd.Vector(
                [
                    1.0 / rotational[0, 0],
                    1.0 / rotational[1, 1],
                    1.0 / rotational[2, 2],
                    inverse_mass,
                    inverse_mass,
                    inverse_mass,
                ]
            )
            scales = with_block(scales, offset, width, diagonal)
        iterations = 0
        if last > first:
            relative_tolerance = settings[SET_RELATIVE_TOLERANCE]
            absolute_tolerance = settings[SET_ABSOLUTE_TOLERANCE]
            newton_iterations = vd.i32(settings[SET_NEWTON_ITERATIONS] + 0.5)
            search_iterations = vd.i32(settings[SET_SEARCH_ITERATIONS] + 0.5)
            search_tolerance = settings[SET_SEARCH_TOLERANCE]
            base = t * (CLASS_DOFS * (CLASS_DOFS + 1) // 2)
            converged = False
            while not converged and iterations < newton_iterations:
                # The gradient `M (v - v*) - J^T impulses` and the Hessian `M + J^T G J`.
                momenta = mass_times(model, q, members, local, start, count, x)
                generalized = vd.tensor.zeros(REAL, (CLASS_DOFS,))
                write_mass_matrix(
                    system, base, model, q, members, local, start, count, dofs
                )
                for i in range(first, last):
                    slot = vd.i32(sorted_slots[i])
                    size = rows.sizes[slot]
                    offset_a, width_a, offset_b, width_b = cone_places(
                        rows, local, slot
                    )
                    jacobian_a = side_rows(rows, q, slot, 0, size)
                    jacobian_b = side_rows(rows, q, slot, 1, size)
                    velocities = side_velocity(
                        jacobian_a, x, offset_a, width_a
                    ) + side_velocity(jacobian_b, x, offset_b, width_b)
                    impulse, g = cone_impulse(rows, slot, velocities)
                    generalized = with_block(
                        generalized,
                        offset_a,
                        width_a,
                        member_block(generalized, offset_a, width_a)
                        + rows_transposed(jacobian_a, impulse),
                    )
                    if offset_b >= 0:
                        generalized = with_block(
                            generalized,
                            offset_b,
                            width_b,
                            member_block(generalized, offset_b, width_b)
                            + rows_transposed(jacobian_b, impulse),
                        )
                    # A separating cone has G = 0, the only case with G[0, 0] = 0.
                    if g[0, 0] != 0.0:
                        add_diagonal_block(
                            system,
                            base,
                            jacobian_a,
                            g @ jacobian_a,
                            offset_a,
                            width_a,
                        )
                        if offset_b >= 0:
                            weighted_b = g @ jacobian_b
                            add_diagonal_block(
                                system,
                                base,
                                jacobian_b,
                                weighted_b,
                                offset_b,
                                width_b,
                            )
                            add_coupling_block(
                                system,
                                base,
                                jacobian_a,
                                weighted_b,
                                offset_a,
                                width_a,
                                offset_b,
                                width_b,
                            )
                gradient = (
                    momenta
                    - mass_times(model, q, members, local, start, count, target)
                    - generalized
                )
                momentum = REAL(0.0)
                residual = REAL(0.0)
                impulse_norm = REAL(0.0)
                for e in vd.static(range(CLASS_DOFS)):
                    momentum = momentum + scales[e] * momenta[e] * momenta[e]
                    residual = residual + scales[e] * gradient[e] * gradient[e]
                    impulse_norm = (
                        impulse_norm
                        + scales[e] * generalized[e] * generalized[e]
                    )
                converged = vd.sqrt(
                    residual
                ) <= absolute_tolerance + relative_tolerance * vd.sqrt(
                    vd.max(momentum, impulse_norm)
                )
                if not converged:
                    iterations = iterations + 1
                    x = newton_step(
                        model,
                        rows,
                        q,
                        members,
                        local,
                        start,
                        count,
                        sorted_slots,
                        first,
                        last,
                        x,
                        target,
                        gradient,
                        system,
                        base,
                        dofs,
                        search_iterations,
                        search_tolerance,
                    )

            # The impulses at the solved velocity, for the contact forces.
            for i in range(first, last):
                slot = vd.i32(sorted_slots[i])
                velocities, unused = cone_motion(rows, q, local, slot, x, x)
                impulse, unused_g = cone_impulse(rows, slot, velocities)
                for k in vd.static(range(CONE_SIZE)):
                    vd.scatter(impulses, (slot, k), impulse[k])
        else:
            # With nothing to solve the step is the free velocity.
            x = target
        vd.atomic_max(stats, STAT_ITERATIONS, iterations)
        for b in range(count):
            body = vd.i32(members[start + b])
            width = member_width(model.link, body)
            write_velocity(
                velocity, body, width, member_block(x, local[body], width)
            )


# ---- workgroup island solve ------------------------------------------------------------------------------------------


@vd.func
def island_tree_offset(model, topology, members, start, count, pool, w):
    """Articulation row `w`'s first row in a workgroup island's system: past the pool members' `pool` dofs, the
    island's articulations' dofs in member order."""
    offset = pool
    found = pool
    for b in range(count):
        tree = member_tree(model, vd.i32(members[start + b]))
        if tree >= 0:
            if tree == w:
                found = offset
            offset = offset + tree_dofs(topology, tree)
    return found


@vd.func
def island_side_motion(
    model,
    rows,
    q,
    local,
    links,
    columns,
    topology,
    members,
    start,
    count,
    pool,
    slot,
    side,
    x,
):
    """A cone side's rows times a workgroup island's vector `x`: through a pool member's dofs at its offset, or a
    link's articulation at its rows (`island_tree_offset`); nothing for a static side."""
    body = rows.bodies[slot, side]
    motion = vd.tensor.zeros(REAL, (CONE_SIZE,))
    if body >= 0:
        tree = member_tree(model, body)
        if tree >= 0:
            offset = island_tree_offset(
                model, topology, members, start, count, pool, tree
            )
            link = model.link[body, 1]
            motion = link_change(
                links,
                topology,
                columns,
                slot,
                side,
                tree,
                link,
                x,
                offset,
                tree_dofs(topology, tree),
            )
        else:
            jacobian = side_rows(rows, q, slot, side, rows.sizes[slot])
            motion = side_velocity(
                jacobian, x, local[body], side_width(rows, slot, side)
            )
    return motion


@vd.func
def island_cone_motion(
    model,
    rows,
    q,
    local,
    links,
    columns,
    topology,
    members,
    start,
    count,
    pool,
    slot,
    x,
):
    """A cone's rows times a workgroup island's vector `x`."""
    return island_side_motion(
        model,
        rows,
        q,
        local,
        links,
        columns,
        topology,
        members,
        start,
        count,
        pool,
        slot,
        0,
        x,
    ) + island_side_motion(
        model,
        rows,
        q,
        local,
        links,
        columns,
        topology,
        members,
        start,
        count,
        pool,
        slot,
        1,
        x,
    )


@vd.func
def side_on_row(model, rows, slot, side, row_body, row_tree):
    """Whether a cone side is on a workgroup island row's member: pool member `row_body`, or articulation row
    `row_tree` through any of its links."""
    body = rows.bodies[slot, side]
    on = False
    if body >= 0:
        tree = member_tree(model, body)
        if tree >= 0:
            on = tree == row_tree
        else:
            on = body == row_body
    return on


@vd.func
def island_side_column(
    model,
    rows,
    q,
    links,
    columns,
    topology,
    slot,
    side,
    row_body,
    row_tree,
    p,
    e,
):
    """A cone side's rows on a workgroup island's row: pool member `row_body`'s spatial column `p`, or articulation
    row `row_tree`'s dof `e`; zero for a side on another member."""
    column = vd.tensor.zeros(REAL, (CONE_SIZE,))
    if side_on_row(model, rows, slot, side, row_body, row_tree):
        body = rows.bodies[slot, side]
        if row_tree >= 0:
            pulled = moving_column(
                topology,
                columns,
                row_tree,
                e,
                model.link[body, 1],
            )
            wrenches = link_wrenches(links, slot, side)
            for k in vd.static(range(CONE_SIZE)):
                value = REAL(0.0)
                for a in vd.static(range(6)):
                    value = value + wrenches[k, a] * pulled[a]
                column = column.at[k].set(value)
        else:
            jacobian = side_rows(rows, q, slot, side, rows.sizes[slot])
            for k in vd.static(range(CONE_SIZE)):
                column = column.at[k].set(jacobian[k, p])
    return column


@vd.func
def add_island_side(
    hessian,
    row,
    weights,
    model,
    rows,
    q,
    local,
    links,
    columns,
    topology,
    members,
    start,
    count,
    pool,
    slot,
    side,
):
    """Adds `weights^T J` of a cone side's rows at its member's entries of the Hessian's row `row`, within its packed
    lower triangle: a pool member's block, or a link's articulation's rows."""
    body = rows.bodies[slot, side]
    if body >= 0:
        base = row * (row + 1) // 2
        tree = member_tree(model, body)
        if tree >= 0:
            offset = island_tree_offset(
                model, topology, members, start, count, pool, tree
            )
            wrenches = link_wrenches(links, slot, side)
            pulled = vd.tensor.zeros(REAL, (6,))
            for a in vd.static(range(6)):
                value = REAL(0.0)
                for k in vd.static(range(CONE_SIZE)):
                    value = value + weights[k] * wrenches[k, a]
                pulled = pulled.at[a].set(value)
            link = model.link[body, 1]
            for e in range(tree_dofs(topology, tree)):
                column = offset + e
                if column <= row:
                    hessian[base + column] = hessian[base + column] + vd.dot(
                        pulled,
                        moving_column(topology, columns, tree, e, link),
                    )
        else:
            jacobian = side_rows(rows, q, slot, side, rows.sizes[slot])
            width = side_width(rows, slot, side)
            lead = BODY_DOFS - width
            for c in vd.static(range(BODY_DOFS)):
                column = local[body] + c - lead
                if c >= lead and column <= row:
                    value = REAL(0.0)
                    for k in vd.static(range(CONE_SIZE)):
                        value = value + weights[k] * jacobian[k, c]
                    hessian[base + column] = hessian[base + column] + value


@vd.func
def tree_row_column(tree_rows, w, c, e):
    """Cooked constraint `c`'s rows on dof `e`, padded to the cone size."""
    first = tree_rows.constraints[w, c, 1]
    size = tree_rows.constraints[w, c, 2]
    coordinate = tree_coordinate(tree_rows, w, c)
    column = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for a in vd.static(range(CONE_SIZE)):
        if a < size:
            value = REAL(0.0)
            if coordinate >= 0:
                if coordinate == e:
                    value = tree_rows.rows[w, first + a, 2]
            else:
                value = tree_rows.jacobian[w, first + a, e]
            column = column.at[a].set(value)
    return column


@vd.func
def add_tree_row(hessian, row, weights, tree_rows, w, c, offset, dofs):
    """Adds `weights^T J` of row constraint `c`'s rows at its articulation's entries of the Hessian's row `row`,
    within its packed lower triangle."""
    base = row * (row + 1) // 2
    for e in range(dofs):
        column = offset + e
        if column <= row:
            hessian[base + column] = hessian[base + column] + vd.dot(
                weights, tree_row_column(tree_rows, w, c, e)
            )


@vd.func
def lane_total(partials):
    """The sum of the shares the workgroup's lanes wrote to `partials`."""
    total = REAL(0.0)
    for other in range(CLASS_DOFS):
        total = total + partials[other]
    return total


@vd.kernel(workgroup_size=(CLASS_DOFS, 1, 1))
def solve_island_groups(
    model: BodyModel,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    free: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    rows: ContactRows,
    members: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    local: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    islands: vd.TensorView[vd.i32, (vd.dyn, ISLAND_FIELDS), vd.read],
    by_class: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.read],
    sorted_slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.write],
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    tree_mass: vd.TensorView[REAL, (WORLDS, TRIANGLE), vd.read],
    tree_free: vd.TensorView[REAL, (WORLDS, DOFS), vd.read],
    tree_columns: vd.TensorView[REAL, (WORLDS, DOFS, 6), vd.read],
    tree_rows: Rows,
    tree_v: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read_write],
    links: vd.TensorView[REAL, (vd.dyn, 2, CONE_SIZE, 6), vd.read],
    topology: Topology,
    cone_velocities: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write],
    cone_changes: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write],
    size_class: vd.i32,
    lid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    """An island of class `size_class`, at most CLASS_DOFS dofs, per workgroup of CLASS_DOFS lanes: the dense class's
    Newton iteration with lane `r` owning row `r` of the Hessian and of every vector, and the cones' sums spread over
    the lanes.

    The rows are the pool members' dofs at their offsets, then each articulation member's (`island_tree_offset`). An
    articulation's row has `A`'s row for its mass row, and its row's constraints and its links' cones besides; its velocity
    goes to its row, whose own solve then only integrates it, as from the iterative class."""
    # Lane r assembles its row from the cones on its member, forming a cone's rows and G in each lane its members own:
    # staged one cone at a time in workgroup storage, every lane would walk every cone of the island in lockstep, which
    # costs more in a large island than it saves. Each Newton step, cone `c`'s keeper, lane `c % CLASS_DOFS`, keeps
    # its velocity at the iterate in `cone_velocities` and its change along the direction in `cone_changes`, so the
    # assembly and the line search's attempts do not form its rows again; a lane reads another's only past a storage
    # barrier. Updating the velocity by the step instead drifts from `J v` by round-off and changes Newton counts. The
    # factorization reads other lanes' rows only between barriers, at entries no lane writes in that column step.
    # Storage stays within the portable 16 KiB (`IslandSolve`), so the substitutions leave the direction in `solved`
    # and the lane sums go one at a time through `partials`.
    hessian = vd.workgroup_storage(
        REAL, shape=(CLASS_DOFS * (CLASS_DOFS + 1) // 2,)
    )
    xs = vd.workgroup_storage(REAL, shape=(CLASS_DOFS,))
    solved = vd.workgroup_storage(REAL, shape=(CLASS_DOFS,))
    partials = vd.workgroup_storage(REAL, shape=(CLASS_DOFS,))
    lane = vd.i32(lid[0])
    t = vd.i32(group[0])
    if t < vd.workgroup_uniform(ranges[size_class, 1]):
        island = vd.workgroup_uniform(
            vd.i32(by_class[ranges[size_class, 0] + t])
        )
        start = vd.workgroup_uniform(islands[island, 0])
        count = vd.workgroup_uniform(islands[island, 1])
        first = vd.workgroup_uniform(islands[island, 2])
        last = vd.workgroup_uniform(islands[island, 3])
        pool = vd.workgroup_uniform(islands[island, 4])
        dofs = vd.workgroup_uniform(pool + islands[island, 5])
        row = lane
        owner = row < dofs
        pool_row = row < pool
        # A pool row's member is the last pool member whose offset is at most the row: offsets ascend in member
        # order, and an articulation's offset is the next member's.
        body = 0
        first_dof = 0
        width = BODY_DOFS
        mass = REAL(1.0)
        moment = vd.tensor.zeros(REAL, (3,))
        rotational = vd.tensor.eye(REAL, 3)
        target = vd.tensor.zeros(REAL, (6,))
        # A tree row's articulation `w`, its first row and its dof `e`; -1 on a pool row.
        w = -1
        tree_offset = pool
        tree_width = 0
        e = 0
        tree_target = REAL(0.0)
        if pool_row:
            for b in range(count):
                candidate = vd.i32(members[start + b])
                if member_tree(model, candidate) < 0:
                    if local[candidate] <= row:
                        body = candidate
                        first_dof = local[candidate]
            width = member_width(model.link, body)
        elif owner:
            for b in range(count):
                candidate = member_tree(model, vd.i32(members[start + b]))
                if candidate >= 0:
                    if tree_offset + tree_dofs(topology, candidate) <= row:
                        tree_offset = tree_offset + tree_dofs(
                            topology, candidate
                        )
                    elif w < 0:
                        w = candidate
            tree_width = tree_dofs(topology, w)
            e = row - tree_offset
        lead = BODY_DOFS - width
        # The row's spatial column on its member.
        p = 0
        if pool_row:
            p = row - first_dof + lead
            mass, moment, rotational = body_inertia(model, q, body)
            for k in vd.static(range(6)):
                target = target.at[k].set(free[body, k])
            xs[row] = v[body, p]
        elif owner:
            for j in range(tree_width):
                tree_target = (
                    tree_target
                    + tree_mass[w, packed_index(e, j)] * tree_free[w, j]
                )
            xs[row] = tree_v[w, e]
        mass_terms = mass_row(mass, moment, rotational, p)
        # D = 1 / diag(M), for the convergence norms.
        scale = 1.0 / mass
        if p < 3:
            scale = 1.0 / rotational[p, p]
        target_momentum = vd.dot(mass_terms, target)
        own_target = target[p]
        row_body = body
        if w >= 0:
            scale = 1.0 / tree_mass[w, packed_index(e, e)]
            target_momentum = tree_target
            own_target = tree_free[w, e]
            row_body = -1
        iterations = 0
        if last > first:
            relative_tolerance = vd.workgroup_uniform(
                settings[SET_RELATIVE_TOLERANCE]
            )
            absolute_tolerance = vd.workgroup_uniform(
                settings[SET_ABSOLUTE_TOLERANCE]
            )
            newton_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_NEWTON_ITERATIONS] + 0.5)
            )
            search_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_SEARCH_ITERATIONS] + 0.5)
            )
            search_tolerance = vd.workgroup_uniform(
                settings[SET_SEARCH_TOLERANCE]
            )
            base = row * (row + 1) // 2
            converged = False
            while not converged and iterations < newton_iterations:
                vd.workgroup_barrier()
                for c in range(lane, last - first, CLASS_DOFS):
                    slot = vd.i32(sorted_slots[first + c])
                    velocities = island_cone_motion(
                        model,
                        rows,
                        q,
                        local,
                        links,
                        tree_columns,
                        topology,
                        members,
                        start,
                        count,
                        pool,
                        slot,
                        xs,
                    )
                    for k in vd.static(range(CONE_SIZE)):
                        vd.scatter(cone_velocities, (slot, k), velocities[k])
                # The gradient `M (v - v*) - J^T impulses` and the Hessian `M + J^T G J`, row by row.
                vd.storage_barrier()
                momentum = REAL(0.0)
                generalized = REAL(0.0)
                if owner:
                    for c in range(row + 1):
                        hessian[base + c] = REAL(0.0)
                if pool_row:
                    for c in vd.static(range(BODY_DOFS)):
                        if c >= lead:
                            momentum = (
                                momentum
                                + mass_terms[c] * xs[first_dof + c - lead]
                            )
                    for c in vd.static(range(BODY_DOFS)):
                        if c >= lead and first_dof + c - lead <= row:
                            hessian[base + first_dof + c - lead] = mass_terms[c]
                elif owner:
                    for j in range(tree_width):
                        entry = tree_mass[w, packed_index(e, j)]
                        momentum = momentum + entry * xs[tree_offset + j]
                        if tree_offset + j <= row:
                            hessian[base + tree_offset + j] = entry
                    for c in range(tree_rows.counts[w, 0]):
                        impulse, g = tree_terms(
                            tree_rows,
                            w,
                            c,
                            tree_change(
                                tree_rows,
                                w,
                                c,
                                xs,
                                tree_offset,
                                tree_width,
                            ),
                        )
                        column = tree_row_column(tree_rows, w, c, e)
                        generalized = generalized + vd.dot(column, impulse)
                        if g[0, 0] != 0.0:
                            add_tree_row(
                                hessian,
                                row,
                                g @ column,
                                tree_rows,
                                w,
                                c,
                                tree_offset,
                                tree_width,
                            )
                if owner:
                    for i in range(first, last):
                        slot = vd.i32(sorted_slots[i])
                        if side_on_row(
                            model, rows, slot, 0, row_body, w
                        ) or side_on_row(model, rows, slot, 1, row_body, w):
                            impulse, g = cone_impulse(
                                rows, slot, cone_velocities[slot]
                            )
                            column = island_side_column(
                                model,
                                rows,
                                q,
                                links,
                                tree_columns,
                                topology,
                                slot,
                                0,
                                row_body,
                                w,
                                p,
                                e,
                            ) + island_side_column(
                                model,
                                rows,
                                q,
                                links,
                                tree_columns,
                                topology,
                                slot,
                                1,
                                row_body,
                                w,
                                p,
                                e,
                            )
                            generalized = generalized + vd.dot(column, impulse)
                            # A separating cone has G = 0, the only case with G[0, 0] = 0.
                            if g[0, 0] != 0.0:
                                weights = g @ column
                                for side in vd.static(range(2)):
                                    add_island_side(
                                        hessian,
                                        row,
                                        weights,
                                        model,
                                        rows,
                                        q,
                                        local,
                                        links,
                                        tree_columns,
                                        topology,
                                        members,
                                        start,
                                        count,
                                        pool,
                                        slot,
                                        side,
                                    )
                gradient = momentum - target_momentum - generalized
                vd.workgroup_barrier()
                partials[lane] = scale * gradient * gradient
                vd.workgroup_barrier()
                residual = vd.workgroup_uniform(lane_total(partials))
                vd.workgroup_barrier()
                partials[lane] = scale * momentum * momentum
                vd.workgroup_barrier()
                momentum_norm = lane_total(partials)
                vd.workgroup_barrier()
                partials[lane] = scale * generalized * generalized
                vd.workgroup_barrier()
                largest = vd.workgroup_uniform(
                    vd.max(momentum_norm, lane_total(partials))
                )
                converged = vd.sqrt(
                    residual
                ) <= absolute_tolerance + relative_tolerance * vd.sqrt(largest)
                if not converged:
                    iterations = iterations + 1
                    # `H = L D L^T` in place as the dense class, a column step per barrier: row r's step reads
                    # column `col` of the rows above it, which no lane writes in that step.
                    if owner:
                        solved[row] = -gradient
                    for col in range(dofs):
                        vd.workgroup_barrier()
                        if owner and row > col:
                            factor = (
                                hessian[base + col]
                                / hessian[col * (col + 3) // 2]
                            )
                            for j in range(col + 1, row + 1):
                                hessian[base + j] = (
                                    hessian[base + j]
                                    - factor * hessian[j * (j + 1) // 2 + col]
                                )
                            solved[row] = solved[row] - factor * solved[col]
                    # Back substitution leaves the direction in `solved`: entry k is final once lane k divides it.
                    for back in range(dofs):
                        k = dofs - 1 - back
                        vd.workgroup_barrier()
                        if row == k:
                            solved[row] = solved[row] / hessian[base + row]
                        vd.workgroup_barrier()
                        if row < k:
                            solved[row] = (
                                solved[row]
                                - hessian[k * (k + 1) // 2 + row] * solved[k]
                            )
                    vd.workgroup_barrier()
                    for c in range(lane, last - first, CLASS_DOFS):
                        slot = vd.i32(sorted_slots[first + c])
                        changes = island_cone_motion(
                            model,
                            rows,
                            q,
                            local,
                            links,
                            tree_columns,
                            topology,
                            members,
                            start,
                            count,
                            pool,
                            slot,
                            solved,
                        )
                        for k in vd.static(range(CONE_SIZE)):
                            vd.scatter(cone_changes, (slot, k), changes[k])
                    vd.storage_barrier()
                    own_direction = REAL(0.0)
                    own_offset = REAL(0.0)
                    pushed = REAL(0.0)
                    if owner:
                        own_direction = solved[row]
                        own_offset = xs[row] - own_target
                    if pool_row:
                        for c in vd.static(range(BODY_DOFS)):
                            if c >= lead:
                                pushed = (
                                    pushed
                                    + mass_terms[c]
                                    * solved[first_dof + c - lead]
                                )
                    elif owner:
                        for j in range(tree_width):
                            pushed = (
                                pushed
                                + tree_mass[w, packed_index(e, j)]
                                * solved[tree_offset + j]
                            )
                    partials[lane] = own_direction * pushed
                    vd.workgroup_barrier()
                    curvature = vd.workgroup_uniform(lane_total(partials))
                    vd.workgroup_barrier()
                    partials[lane] = own_offset * pushed
                    vd.workgroup_barrier()
                    offset = vd.workgroup_uniform(lane_total(partials))
                    vd.workgroup_barrier()
                    partials[lane] = gradient * own_direction
                    vd.workgroup_barrier()
                    slope = vd.workgroup_uniform(lane_total(partials))
                    step = REAL(1.0)
                    low = REAL(0.0)
                    high = REAL(SEARCH_MAX_STEP)
                    trial = REAL(SEARCH_MAX_STEP)
                    attempt = 0
                    searching = True
                    while searching and attempt <= search_iterations:
                        first_part = REAL(0.0)
                        second_part = REAL(0.0)
                        for c in range(lane, last - first, CLASS_DOFS):
                            slot = vd.i32(sorted_slots[first + c])
                            velocities = cone_velocities[slot]
                            changes = cone_changes[slot]
                            impulse, g = cone_impulse(
                                rows, slot, velocities + trial * changes
                            )
                            first_part = first_part - vd.dot(impulse, changes)
                            second_part = second_part + vd.dot(
                                changes, g @ changes
                            )
                        for b in range(count):
                            member = member_tree(
                                model, vd.i32(members[start + b])
                            )
                            if member >= 0:
                                member_offset = island_tree_offset(
                                    model,
                                    topology,
                                    members,
                                    start,
                                    count,
                                    pool,
                                    member,
                                )
                                span = tree_dofs(topology, member)
                                for c in range(
                                    lane,
                                    tree_rows.counts[member, 0],
                                    CLASS_DOFS,
                                ):
                                    velocities = tree_change(
                                        tree_rows,
                                        member,
                                        c,
                                        xs,
                                        member_offset,
                                        span,
                                    )
                                    changes = tree_change(
                                        tree_rows,
                                        member,
                                        c,
                                        solved,
                                        member_offset,
                                        span,
                                    )
                                    impulse, g = tree_terms(
                                        tree_rows,
                                        member,
                                        c,
                                        velocities + trial * changes,
                                    )
                                    first_part = first_part - vd.dot(
                                        impulse, changes
                                    )
                                    second_part = second_part + vd.dot(
                                        changes, g @ changes
                                    )
                        vd.workgroup_barrier()
                        partials[lane] = first_part
                        vd.workgroup_barrier()
                        first_sum = vd.workgroup_uniform(lane_total(partials))
                        vd.workgroup_barrier()
                        partials[lane] = second_part
                        vd.workgroup_barrier()
                        second_sum = vd.workgroup_uniform(lane_total(partials))
                        trial, step, low, high, searching = search_advance(
                            attempt,
                            offset + trial * curvature + first_sum,
                            curvature + second_sum,
                            slope,
                            search_tolerance,
                            trial,
                            step,
                            low,
                            high,
                        )
                        attempt = attempt + 1
                    vd.workgroup_barrier()
                    if owner:
                        xs[row] = xs[row] + step * solved[row]

            # The impulses at the solved velocity, for the contact forces.
            vd.workgroup_barrier()
            for c in range(lane, last - first, CLASS_DOFS):
                slot = vd.i32(sorted_slots[first + c])
                impulse, unused_g = cone_impulse(
                    rows,
                    slot,
                    island_cone_motion(
                        model,
                        rows,
                        q,
                        local,
                        links,
                        tree_columns,
                        topology,
                        members,
                        start,
                        count,
                        pool,
                        slot,
                        xs,
                    ),
                )
                for k in vd.static(range(CONE_SIZE)):
                    vd.scatter(impulses, (slot, k), impulse[k])
        elif owner:
            # With nothing to solve the step is the free velocity.
            xs[row] = own_target
        if lane == 0:
            vd.atomic_max(stats, STAT_ITERATIONS, iterations)
        if w >= 0:
            vd.scatter(tree_v, (w, e), xs[row])
            if e == 0:
                vd.scatter(tree_rows.counts, (w, 2), iterations)
                vd.scatter(tree_rows.coupled, (w,), 1)
        if pool_row:
            vd.scatter(velocity, (body, p), xs[row])
            # A particle's angular velocity, which no row holds, stays zero.
            if row == first_dof and lead > 0:
                for e in vd.static(range(BODY_DOFS - PARTICLE_DOFS)):
                    vd.scatter(velocity, (body, e), REAL(0.0))


# ---- iterative island solve ------------------------------------------------------------------------------------------


@vd.params
class IslandScratch:
    """The iterative class's device scratch. Vectors hold an island's pool members' dofs from six entries per member
    position before it (`member_index`; an island's members are contiguous), then an articulation's dofs per world at
    `articulated.tree_base`; slot rows belong to the cone in that slot."""

    velocity: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    target: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    gradient: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    direction: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    residual: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    search: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    # An articulation's preconditioned residual, between the CG step that computes it and the next search.
    preconditioned: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    # Per member the `L D L^T` of its preconditioner block, as `newton_step` keeps it.
    blocks: vd.TensorView[REAL, (vd.dyn, BLOCK), vd.read_write]
    # Per slot the cone's impulse and G at the Newton iterate, and G times its rows' change along the search direction.
    forces: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write]
    hessians: vd.TensorView[REAL, (vd.dyn, CONE_SIZE, CONE_SIZE), vd.read_write]
    weighted: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write]
    # Per world its articulation's packed preconditioner block, factored, its row constraints' impulses (by row) and their
    # G (by constraint, a cone's whole), at the Newton iterate.
    tree_blocks: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    tree_forces: vd.TensorView[REAL, (vd.dyn,), vd.read_write]
    tree_hessians: vd.TensorView[REAL, (vd.dyn,), vd.read_write]


@vd.func
def rows_transposed(jacobian, values):
    """`J^T values` for one side's rows."""
    result = vd.tensor.zeros(REAL, (6,))
    for e in vd.static(range(6)):
        total = REAL(0.0)
        for k in vd.static(range(CONE_SIZE)):
            total = total + jacobian[k, e] * values[k]
        result = result.at[e].set(total)
    return result


@vd.func
def slot_rows(view, slot):
    values = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for k in vd.static(range(CONE_SIZE)):
        values = values.at[k].set(view[slot, k])
    return values


@vd.func
def incident_range(incidence_keys, entries, body):
    """The run of a body's cone sides in the sorted incidence."""
    return lower_bound(incidence_keys, entries, vd.u32(body)), lower_bound(
        incidence_keys, entries, vd.u32(body + 1)
    )


@vd.func
def incident_side(rows, q, incidence, entry):
    """The slot of a body's incident cone entry and that side's signed rows."""
    code = vd.i32(incidence[entry])
    slot = code // 2
    return slot, side_rows(rows, q, slot, code % 2, rows.sizes[slot])


@vd.func
def member_index(start, local, body):
    """A pool member's first dof in the scratch vectors: its island's from six per member position before it, which
    no island's dofs reach past."""
    return 6 * start + local[body]


@vd.func
def member_tree(model, body):
    """The world of a member's articulation, -1 for a body."""
    tree = -1
    if ARTICULATED == 1:
        tree = model.link[body, 0]
    return tree


@vd.func
def particle_part(vector, start, local, body):
    """A particle member's three dofs of an island vector."""
    index = member_index(start, local, body)
    return vd.Vector([vector[index], vector[index + 1], vector[index + 2]])


@vd.func
def element_points(solids, q, vector, h, start, local, e):
    """A tet's corners at the end of the substep, `x + h v`, with the island vector `vector` as `v`; its corners
    are in the island, which the tet joined (`hook_elements`)."""
    b0 = element_corner(solids, e, 0)
    b1 = element_corner(solids, e, 1)
    b2 = element_corner(solids, e, 2)
    b3 = element_corner(solids, e, 3)
    return (
        q[b0][4:7] + h * particle_part(vector, start, local, b0),
        q[b1][4:7] + h * particle_part(vector, start, local, b1),
        q[b2][4:7] + h * particle_part(vector, start, local, b2),
        q[b3][4:7] + h * particle_part(vector, start, local, b3),
    )


@vd.func
def element_moves(solids, vector, start, local, e):
    return (
        particle_part(vector, start, local, element_corner(solids, e, 0)),
        particle_part(vector, start, local, element_corner(solids, e, 1)),
        particle_part(vector, start, local, element_corner(solids, e, 2)),
        particle_part(vector, start, local, element_corner(solids, e, 3)),
    )


@vd.func
def elastic_weight(record, h):
    """Damping weights a tet's energy by `1 + kd / h`, as block descent does (`vbd.py`); the damping potential's
    linear term is in the inertial target (`damping_shift`)."""
    return 1.0 + record[TET_DAMPING] / h


@vd.func
def damping_shift(solids, q, mass, body):
    """The damping potential's linear term `-(kd / h) dE(x).x'` over a particle's tets, at the substep's start `x`,
    as a shift of its inertial target, `kd dE(x) / m`: with it the damping force vanishes at zero velocity."""
    shift = vd.tensor.zeros(REAL, (3,))
    begin, end = incident_elements(solids, body)
    for n in range(begin, end):
        code = solids.indices[n]
        e = code // 4
        record = solids.records[e]
        if record[TET_DAMPING] > 0.0:
            unused_energy, gradient, unused_block = tet_terms(
                q[element_corner(solids, e, 0)][4:7],
                q[element_corner(solids, e, 1)][4:7],
                q[element_corner(solids, e, 2)][4:7],
                q[element_corner(solids, e, 3)][4:7],
                record,
                code % 4,
            )
            shift = shift + record[TET_DAMPING] * gradient
    return shift / mass


@vd.func
def elastic_terms(solids, q, velocity, h, start, local, body):
    """A particle's elastic impulse `h w dE` over its tets at the island velocity `velocity`, and its 3x3 block
    `h^2 w H` of the Hessian."""
    impulse = vd.tensor.zeros(REAL, (3,))
    block = scaled_identity(REAL(0.0))
    begin, end = incident_elements(solids, body)
    for n in range(begin, end):
        code = solids.indices[n]
        e = code // 4
        record = solids.records[e]
        x0, x1, x2, x3 = element_points(solids, q, velocity, h, start, local, e)
        unused_energy, gradient, hessian = tet_terms(
            x0, x1, x2, x3, record, code % 4
        )
        weight = h * elastic_weight(record, h)
        impulse = impulse + weight * gradient
        block = block + (h * weight) * hessian
    return impulse, block


@vd.func
def elastic_product(solids, q, velocity, search, h, start, local, body):
    """A particle's rows of the tets' Hessian `h^2 w H` times the island vector `search`."""
    product = vd.tensor.zeros(REAL, (3,))
    begin, end = incident_elements(solids, body)
    for n in range(begin, end):
        code = solids.indices[n]
        e = code // 4
        record = solids.records[e]
        x0, x1, x2, x3 = element_points(solids, q, velocity, h, start, local, e)
        d0, d1, d2, d3 = element_moves(solids, search, start, local, e)
        product = product + (
            h * h * elastic_weight(record, h)
        ) * tet_hessian_times(x0, x1, x2, x3, d0, d1, d2, d3, record, code % 4)
    return product


@vd.func
def elastic_line(solids, q, velocity, direction, h, trial, start, local, body):
    """The line search's shares of the tets whose first corner is `body`, each tet once: the cost's derivative at
    `trial` along `direction` and its Gauss-Newton curvature there."""
    slope = REAL(0.0)
    curvature = REAL(0.0)
    begin, end = incident_elements(solids, body)
    for n in range(begin, end):
        code = solids.indices[n]
        if code % 4 == 0:
            e = code // 4
            record = solids.records[e]
            x0, x1, x2, x3 = element_points(
                solids, q, velocity, h, start, local, e
            )
            d0, d1, d2, d3 = element_moves(solids, direction, start, local, e)
            move = h * trial
            along, bend = tet_directional(
                x0 + move * d0,
                x1 + move * d1,
                x2 + move * d2,
                x3 + move * d3,
                d0,
                d1,
                d2,
                d3,
                record,
            )
            weight = elastic_weight(record, h)
            slope = slope + h * weight * along
            curvature = curvature + h * h * weight * bend
    return slope, curvature


@vd.func
def iterate_side(
    rows,
    q,
    link,
    local,
    links,
    columns,
    topology,
    slot,
    side,
    size,
    start,
    capacity,
    vector,
):
    """A cone side's rows times the island vector `vector`, through a body's dofs from `member_index` or a link's
    articulation; nothing for a static side."""
    body = rows.bodies[slot, side]
    change = vd.tensor.zeros(REAL, (CONE_SIZE,))
    if body >= 0:
        index = member_index(start, local, body)
        width = side_width(rows, slot, side)
        if ARTICULATED == 1:
            if link[body, 0] >= 0:
                w = link[body, 0]
                change = link_change(
                    links,
                    topology,
                    columns,
                    slot,
                    side,
                    w,
                    link[body, 1],
                    vector,
                    tree_base(capacity, w),
                    tree_dofs(topology, w),
                )
            else:
                change = side_velocity(
                    side_rows(rows, q, slot, side, size), vector, index, width
                )
        else:
            change = side_velocity(
                side_rows(rows, q, slot, side, size), vector, index, width
            )
    return change


@vd.func
def iterate_cone(
    rows,
    q,
    link,
    local,
    links,
    columns,
    topology,
    slot,
    start,
    capacity,
    vector,
):
    size = rows.sizes[slot]
    return iterate_side(
        rows,
        q,
        link,
        local,
        links,
        columns,
        topology,
        slot,
        0,
        size,
        start,
        capacity,
        vector,
    ) + iterate_side(
        rows,
        q,
        link,
        local,
        links,
        columns,
        topology,
        slot,
        1,
        size,
        start,
        capacity,
        vector,
    )


@vd.func
def cone_hessian(scratch, slot):
    g = vd.tensor.zeros(REAL, (CONE_SIZE, CONE_SIZE))
    for k in vd.static(range(CONE_SIZE)):
        for r in vd.static(range(CONE_SIZE)):
            g = g.at[k, r].set(scratch.hessians[slot, k, r])
    return g


@vd.func
def tree_terms(tree_rows, w, c, velocities):
    """Cooked constraint `c`'s impulse and G at its rows' `velocities`."""
    regularizations, stabilizations = tree_fields(tree_rows, w, c)
    return constraint_terms(
        tree_rows.constraints[w, c, 0],
        tree_rows.constraints[w, c, 2],
        tree_rows.bounds[w, c],
        velocities,
        regularizations,
        stabilizations,
    )


@vd.func
def tree_hessian(scratch, w, c):
    base = (w * CONSTRAINTS + c) * CONE_SIZE * CONE_SIZE
    g = vd.tensor.zeros(REAL, (CONE_SIZE, CONE_SIZE))
    for a in vd.static(range(CONE_SIZE)):
        for b in vd.static(range(CONE_SIZE)):
            g = g.at[a, b].set(scratch.tree_hessians[base + a * CONE_SIZE + b])
    return g


@vd.func
def tree_impulse(scratch, tree_rows, w, c):
    first = tree_rows.constraints[w, c, 1]
    size = tree_rows.constraints[w, c, 2]
    impulse = vd.tensor.zeros(REAL, (CONE_SIZE,))
    for a in vd.static(range(CONE_SIZE)):
        if a < size:
            impulse = impulse.at[a].set(
                scratch.tree_forces[w * ROWS + first + a]
            )
    return impulse


@vd.func
def tree_gradient(
    scratch,
    mass,
    tree_rows,
    links,
    columns,
    link_rows,
    incidence_keys,
    incidence,
    entries,
    topology,
    w,
    base,
):
    """At the iterate, an articulation's row constraints' impulses and G; its gradient `A (v - v*) - J^T impulses` over
    them and its links' cones, into `gradient`; its preconditioner block `A + J^T G J`, factored; and its shares of
    the convergence norms."""
    row_links, dofs, unused_configs, unused_loops = row_sizes(topology, w)
    block_base = w * TRIANGLE
    for e in range(dofs * (dofs + 1) // 2):
        vd.scatter(scratch.tree_blocks, block_base + e, mass[w, e])
    for e in range(dofs):
        vd.scatter(scratch.gradient, base + e, REAL(0.0))
    for c in range(tree_rows.counts[w, 0]):
        velocities = tree_change(tree_rows, w, c, scratch.velocity, base, dofs)
        impulse, g = tree_terms(tree_rows, w, c, velocities)
        first = tree_rows.constraints[w, c, 1]
        size = tree_rows.constraints[w, c, 2]
        hessian_base = (w * CONSTRAINTS + c) * CONE_SIZE * CONE_SIZE
        for a in vd.static(range(CONE_SIZE)):
            if a < size:
                vd.scatter(
                    scratch.tree_forces, w * ROWS + first + a, impulse[a]
                )
            for b in vd.static(range(CONE_SIZE)):
                vd.scatter(
                    scratch.tree_hessians,
                    hessian_base + a * CONE_SIZE + b,
                    g[a, b],
                )
        add_tree_transpose(
            tree_rows,
            w,
            c,
            impulse,
            scratch.gradient,
            base,
            REAL(-1.0),
            dofs,
        )
        # A separating contact or a slack stop has G = 0, the only case with G[0, 0] = 0.
        if g[0, 0] != 0.0:
            add_tree_block(
                tree_rows,
                w,
                c,
                g,
                scratch.tree_blocks,
                block_base,
                dofs,
            )
    for link in range(row_links):
        begin, end = incident_range(incidence_keys, entries, link_rows[w, link])
        for e in range(begin, end):
            code = vd.i32(incidence[e])
            slot = code // 2
            side = code % 2
            add_link_transpose(
                links,
                topology,
                columns,
                slot,
                side,
                w,
                link,
                slot_rows(scratch.forces, slot),
                scratch.gradient,
                base,
                REAL(-1.0),
                dofs,
            )
            if scratch.hessians[slot, 0, 0] != 0.0:
                add_link_block(
                    links,
                    topology,
                    columns,
                    slot,
                    side,
                    w,
                    link,
                    cone_hessian(scratch, slot),
                    scratch.tree_blocks,
                    block_base,
                    dofs,
                )
    factor_tree_block(scratch.tree_blocks, block_base, dofs)
    norms = vd.tensor.zeros(REAL, (3,))
    for i in range(dofs):
        generalized = -scratch.gradient[base + i]
        momentum = tree_mass_times(mass, w, scratch.velocity, base, i, dofs)
        gradient = (
            momentum
            - tree_mass_times(mass, w, scratch.target, base, i, dofs)
            - generalized
        )
        vd.scatter(scratch.gradient, base + i, gradient)
        # D = 1 / diag(A), as the row's own solve's norms.
        scale = 1.0 / mass[w, i * (i + 3) // 2]
        norms = norms + scale * vd.Vector(
            [
                gradient * gradient,
                momentum * momentum,
                generalized * generalized,
            ]
        )
    return norms


@vd.func
def tree_hessian_times(
    scratch,
    mass,
    tree_rows,
    links,
    columns,
    link_rows,
    incidence_keys,
    incidence,
    entries,
    topology,
    w,
    base,
):
    """An articulation's `H p` into `gradient`, from its row constraints' G and its links' cones' `G J p`, and its share
    of `p^T H p`."""
    row_links, dofs, unused_configs, unused_loops = row_sizes(topology, w)
    for i in range(dofs):
        vd.scatter(
            scratch.gradient,
            base + i,
            tree_mass_times(mass, w, scratch.search, base, i, dofs),
        )
    for c in range(tree_rows.counts[w, 0]):
        g = tree_hessian(scratch, w, c)
        if g[0, 0] != 0.0:
            change = tree_change(tree_rows, w, c, scratch.search, base, dofs)
            add_tree_transpose(
                tree_rows,
                w,
                c,
                g @ change,
                scratch.gradient,
                base,
                REAL(1.0),
                dofs,
            )
    for link in range(row_links):
        begin, end = incident_range(incidence_keys, entries, link_rows[w, link])
        for e in range(begin, end):
            code = vd.i32(incidence[e])
            add_link_transpose(
                links,
                topology,
                columns,
                code // 2,
                code % 2,
                w,
                link,
                slot_rows(scratch.weighted, code // 2),
                scratch.gradient,
                base,
                REAL(1.0),
                dofs,
            )
    curvature = REAL(0.0)
    for i in range(dofs):
        curvature = (
            curvature + scratch.search[base + i] * scratch.gradient[base + i]
        )
    return curvature


@vd.func
def tree_line_terms(
    scratch,
    mass,
    tree_rows,
    links,
    columns,
    link_rows,
    incidence_keys,
    incidence,
    entries,
    topology,
    w,
    base,
):
    """An articulation's shares of the line search's `d^T A d`, `(v - v*)^T A d` and slope `g . d`, the gradient's
    impulses those of the iterate."""
    row_links, dofs, unused_configs, unused_loops = row_sizes(topology, w)
    curvature = REAL(0.0)
    offset = REAL(0.0)
    slope = REAL(0.0)
    for i in range(dofs):
        pushed = tree_mass_times(mass, w, scratch.direction, base, i, dofs)
        along = scratch.direction[base + i]
        curvature = curvature + along * pushed
        offset = (
            offset
            + (scratch.velocity[base + i] - scratch.target[base + i]) * pushed
        )
    slope = offset
    for c in range(tree_rows.counts[w, 0]):
        change = tree_change(tree_rows, w, c, scratch.direction, base, dofs)
        slope = slope - vd.dot(tree_impulse(scratch, tree_rows, w, c), change)
    for link in range(row_links):
        begin, end = incident_range(incidence_keys, entries, link_rows[w, link])
        for e in range(begin, end):
            code = vd.i32(incidence[e])
            change = link_change(
                links,
                topology,
                columns,
                code // 2,
                code % 2,
                w,
                link,
                scratch.direction,
                base,
                dofs,
            )
            slope = slope - vd.dot(slot_rows(scratch.forces, code // 2), change)
    return curvature, offset, slope


@vd.func
def tree_trial(scratch, tree_rows, topology, w, base, trial):
    """An articulation's row constraints' shares of the cost's first and second derivatives at `trial` along the
    direction."""
    dofs = tree_dofs(topology, w)
    first_part = REAL(0.0)
    second_part = REAL(0.0)
    for c in range(tree_rows.counts[w, 0]):
        velocities = tree_change(tree_rows, w, c, scratch.velocity, base, dofs)
        changes = tree_change(tree_rows, w, c, scratch.direction, base, dofs)
        impulse, g = tree_terms(tree_rows, w, c, velocities + trial * changes)
        first_part = first_part - vd.dot(impulse, changes)
        second_part = second_part + vd.dot(changes, g @ changes)
    return first_part, second_part


@vd.func
def write_tree(scratch, tree_rows, tree_v, topology, w, base, iterations):
    """An articulation's solved velocity, and its row marked coupled, so its row's own solve only integrates it."""
    dofs = tree_dofs(topology, w)
    for e in range(dofs):
        vd.scatter(tree_v, (w, e), scratch.velocity[base + e])
    vd.scatter(tree_rows.counts, (w, 2), iterations)
    vd.scatter(tree_rows.coupled, (w,), 1)


@vd.func
def lane_sums(partials):
    """The three sums of the shares the workgroup's lanes wrote to `partials`."""
    totals = vd.tensor.zeros(REAL, (3,))
    for other in range(ISLAND_LANES):
        for k in vd.static(range(3)):
            totals = totals.at[k].add(partials[other, k])
    return totals


# The iterative solve takes only the fields it reads of `BodyModel` and `Topology`, which pass every field: with
# both whole, its CUDA parameters passed the 4352 bytes a PTX module below sm_70 accepts.
@vd.params
class MemberBodies:
    inertia: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]


@vd.params
class TreeDofs:
    sizes: vd.TensorView[vd.i32, (vd.dyn, SIZE_FIELDS), vd.read]
    spans: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read]
    dof_links: vd.TensorView[vd.i32, (vd.dyn, DOFS), vd.read]


@vd.kernel(workgroup_size=(ISLAND_LANES, 1, 1))
def solve_island_iterations(
    model: MemberBodies,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    free: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    rows: ContactRows,
    members: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    local: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    islands: vd.TensorView[vd.i32, (vd.dyn, ISLAND_FIELDS), vd.read],
    by_class: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    ranges: vd.TensorView[vd.i32, (CLASSES, 2), vd.read],
    sorted_slots: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    incidence_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    incidence: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.write],
    scratch: IslandScratch,
    stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
    tree_mass: vd.TensorView[REAL, (WORLDS, TRIANGLE), vd.read],
    tree_free: vd.TensorView[REAL, (WORLDS, DOFS), vd.read],
    tree_columns: vd.TensorView[REAL, (WORLDS, DOFS, 6), vd.read],
    tree_rows: Rows,
    tree_v: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read_write],
    link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
    links: vd.TensorView[REAL, (vd.dyn, 2, CONE_SIZE, 6), vd.read],
    topology: TreeDofs,
    live_entries: vd.TensorView[vd.u32, (1,), vd.read],
    solids: SolidElements,
    capacity: vd.i32,
    tolerance: REAL,
    lid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
) -> None:
    """An island of the iterative class per workgroup: the dense classes' Newton iteration and line search, each step
    solved by conjugate gradients preconditioned by each member's block of the Hessian.

    A lane owns the members `start + lane + k ISLAND_LANES` and the cones at the same strides of the island's sorted
    slots. The Hessian is never assembled: its product with the search direction is `M p` per member plus each cone's
    `J^T G J p`, the cones writing `G J p` and each member gathering its cones' shares from the sorted incidence, in
    slot order, so the sums need no atomics. CG stops at a residual of `tolerance` times the gradient's, or after the
    island's dofs. A phase reading what other lanes wrote to device scratch starts with a `storage_barrier()`, which
    synchronizes the workgroup and makes those writes visible. So does every phase after scratch writes, even one
    reading only its own lane's: a scattered element's writer is unproven, so validation takes any read of it across a
    workgroup barrier for a cross-lane one.

    An articulation member (`articulated.py`) has `A` for its mass block and its row's constraints besides its links'
    cones, which its lane takes in each phase; its block is `A + J^T G J` over both. Its velocity goes to its row,
    whose own solve then only integrates it.

    A promoted solid's tets (`solids.py`) add `E(x + h v)` to the cost: each particle gathers its tets' gradient,
    3x3 block and Hessian product from the incidence as it gathers its cones', and the line search takes each tet's
    share at its first corner's lane. Their Hessian is Gauss-Newton (`elements.tet_directional`), so it is PSD while
    the cost stays the true energy, and the exact line search keeps every step a descent."""
    partials = vd.workgroup_storage(REAL, shape=(ISLAND_LANES, 3))
    lane = vd.i32(lid[0])
    t = vd.i32(group[0])
    entries = vd.i32(live_entries[0])
    h = vd.workgroup_uniform(settings[SET_STEP])
    if t < vd.workgroup_uniform(ranges[ITERATIVE_CLASS, 1]):
        island = vd.workgroup_uniform(
            vd.i32(by_class[ranges[ITERATIVE_CLASS, 0] + t])
        )
        start = vd.workgroup_uniform(islands[island, 0])
        count = vd.workgroup_uniform(islands[island, 1])
        first = vd.workgroup_uniform(islands[island, 2])
        last = vd.workgroup_uniform(islands[island, 3])
        tree_part = 0
        for b in range(lane, count, ISLAND_LANES):
            body = vd.i32(members[start + b])
            if member_tree(model, body) >= 0:
                w = member_tree(model, body)
                base = tree_base(capacity, w)
                tree_width = tree_dofs(topology, w)
                for e in range(tree_width):
                    vd.scatter(scratch.velocity, base + e, tree_v[w, e])
                    vd.scatter(scratch.target, base + e, tree_free[w, e])
                tree_part = tree_part + tree_width
            else:
                width = member_width(model.link, body)
                store_block(
                    scratch.velocity,
                    member_index(start, local, body),
                    width,
                    v[body],
                )
                goal = free[body]
                shift = damping_shift(solids, q, model.inertia[body, 0], body)
                store_block(
                    scratch.target,
                    member_index(start, local, body),
                    width,
                    vd.Vector([goal[0:3], goal[3:6] + shift]),
                )
        partials[lane, 0] = REAL(tree_part)
        vd.storage_barrier()
        dofs = vd.workgroup_uniform(
            islands[island, 4] + vd.i32(lane_sums(partials)[0] + 0.5)
        )
        iterations = 0
        most_steps = 0
        all_steps = 0
        elastic = vd.workgroup_uniform(islands[island, 6])
        if last > first or elastic != 0:
            relative_tolerance = vd.workgroup_uniform(
                settings[SET_RELATIVE_TOLERANCE]
            )
            absolute_tolerance = vd.workgroup_uniform(
                settings[SET_ABSOLUTE_TOLERANCE]
            )
            newton_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_NEWTON_ITERATIONS] + 0.5)
            )
            search_iterations = vd.workgroup_uniform(
                vd.i32(settings[SET_SEARCH_ITERATIONS] + 0.5)
            )
            search_tolerance = vd.workgroup_uniform(
                settings[SET_SEARCH_TOLERANCE]
            )
            converged = False
            while not converged and iterations < newton_iterations:
                # The cones' impulses and G at the iterate.
                vd.storage_barrier()
                for c in range(first + lane, last, ISLAND_LANES):
                    slot = vd.i32(sorted_slots[c])
                    velocities = iterate_cone(
                        rows,
                        q,
                        model.link,
                        local,
                        links,
                        tree_columns,
                        topology,
                        slot,
                        start,
                        capacity,
                        scratch.velocity,
                    )
                    impulse, g = cone_impulse(rows, slot, velocities)
                    for k in vd.static(range(CONE_SIZE)):
                        vd.scatter(scratch.forces, (slot, k), impulse[k])
                        for r in vd.static(range(CONE_SIZE)):
                            vd.scatter(scratch.hessians, (slot, k, r), g[k, r])
                # Per member the gradient `M (v - v*) - J^T impulses`, its preconditioner block `M + J^T G J` and
                # the norms of the convergence test.
                vd.storage_barrier()
                residual_part = REAL(0.0)
                momentum_part = REAL(0.0)
                impulse_part = REAL(0.0)
                for b in range(lane, count, ISLAND_LANES):
                    m = start + b
                    body = vd.i32(members[m])
                    w = member_tree(model, body)
                    if w >= 0:
                        norms = tree_gradient(
                            scratch,
                            tree_mass,
                            tree_rows,
                            links,
                            tree_columns,
                            link_rows,
                            incidence_keys,
                            incidence,
                            entries,
                            topology,
                            w,
                            tree_base(capacity, w),
                        )
                        residual_part = residual_part + norms[0]
                        momentum_part = momentum_part + norms[1]
                        impulse_part = impulse_part + norms[2]
                        continue
                    width = member_width(model.link, body)
                    index = member_index(start, local, body)
                    mass, moment, rotational = body_inertia(model, q, body)
                    own = member_block(scratch.velocity, index, width)
                    goal = member_block(scratch.target, index, width)
                    momenta = inertia_times(
                        mass, moment, rotational, own[0:3], own[3:6]
                    )
                    targets = inertia_times(
                        mass, moment, rotational, goal[0:3], goal[3:6]
                    )
                    for p in vd.static(range(6)):
                        column = mass_row(mass, moment, rotational, p)
                        for r in vd.static(range(p + 1)):
                            vd.scatter(
                                scratch.blocks,
                                (m, p * (p + 1) // 2 + r),
                                column[r],
                            )
                    generalized = vd.tensor.zeros(REAL, (6,))
                    begin, end = incident_range(incidence_keys, entries, body)
                    for e in range(begin, end):
                        slot, jacobian = incident_side(rows, q, incidence, e)
                        generalized = generalized + rows_transposed(
                            jacobian, slot_rows(scratch.forces, slot)
                        )
                        if scratch.hessians[slot, 0, 0] != 0.0:
                            weighted = vd.tensor.zeros(REAL, (CONE_SIZE, 6))
                            for k in vd.static(range(CONE_SIZE)):
                                for c in vd.static(range(6)):
                                    value = REAL(0.0)
                                    for r in vd.static(range(CONE_SIZE)):
                                        value = (
                                            value
                                            + scratch.hessians[slot, k, r]
                                            * jacobian[r, c]
                                        )
                                    weighted = weighted.at[k, c].set(value)
                            for p in vd.static(range(6)):
                                for r in vd.static(range(p + 1)):
                                    entry = p * (p + 1) // 2 + r
                                    vd.scatter(
                                        scratch.blocks,
                                        (m, entry),
                                        scratch.blocks[m, entry]
                                        + block_entry(jacobian, weighted, p, r),
                                    )
                    impulse, stiffness = elastic_terms(
                        solids, q, scratch.velocity, h, start, local, body
                    )
                    for p in vd.static(range(3)):
                        generalized = generalized.at[3 + p].add(-impulse[p])
                        for r in vd.static(range(p + 1)):
                            entry = (p + 3) * (p + 4) // 2 + r + 3
                            vd.scatter(
                                scratch.blocks,
                                (m, entry),
                                scratch.blocks[m, entry] + stiffness[p, r],
                            )
                    factor_block(scratch.blocks, m, width)
                    gradient = momenta - targets - generalized
                    store_block(scratch.gradient, index, width, gradient)
                    # D = 1 / diag(M), for the convergence norms.
                    scales = vd.Vector(
                        [
                            1.0 / rotational[0, 0],
                            1.0 / rotational[1, 1],
                            1.0 / rotational[2, 2],
                            1.0 / mass,
                            1.0 / mass,
                            1.0 / mass,
                        ]
                    )
                    for e in vd.static(range(BODY_DOFS)):
                        if e >= BODY_DOFS - width:
                            scale = scales[e]
                            residual_part = (
                                residual_part
                                + scale * gradient[e] * gradient[e]
                            )
                            momentum_part = (
                                momentum_part + scale * momenta[e] * momenta[e]
                            )
                            impulse_part = (
                                impulse_part
                                + scale * generalized[e] * generalized[e]
                            )
                vd.storage_barrier()
                partials[lane, 0] = residual_part
                partials[lane, 1] = momentum_part
                partials[lane, 2] = impulse_part
                vd.workgroup_barrier()
                norms = lane_sums(partials)
                residual = vd.workgroup_uniform(norms[0])
                largest = vd.workgroup_uniform(vd.max(norms[1], norms[2]))
                converged = vd.sqrt(
                    residual
                ) <= absolute_tolerance + relative_tolerance * vd.sqrt(largest)
                if not converged:
                    iterations = iterations + 1
                    # CG for `H d = -g` from d = 0: the residual starts at -g and the search at its preconditioned
                    # value.
                    rz_part = REAL(0.0)
                    gg_part = REAL(0.0)
                    for b in range(lane, count, ISLAND_LANES):
                        m = start + b
                        body = vd.i32(members[m])
                        w = member_tree(model, body)
                        if w >= 0:
                            base = tree_base(capacity, w)
                            tree_width = tree_dofs(topology, w)
                            for e in range(tree_width):
                                vd.scatter(
                                    scratch.residual,
                                    base + e,
                                    -scratch.gradient[base + e],
                                )
                                vd.scatter(
                                    scratch.direction, base + e, REAL(0.0)
                                )
                            tree_block_solve(
                                scratch.tree_blocks,
                                w * TRIANGLE,
                                scratch.residual,
                                scratch.search,
                                base,
                                tree_width,
                            )
                            for e in range(tree_width):
                                rz_part = (
                                    rz_part
                                    + scratch.residual[base + e]
                                    * scratch.search[base + e]
                                )
                                gg_part = (
                                    gg_part
                                    + scratch.gradient[base + e]
                                    * scratch.gradient[base + e]
                                )
                            continue
                        width = member_width(model.link, body)
                        index = member_index(start, local, body)
                        gradient = member_block(scratch.gradient, index, width)
                        preconditioned = block_solve(
                            scratch.blocks, m, -gradient, width
                        )
                        store_block(scratch.residual, index, width, -gradient)
                        store_block(
                            scratch.search, index, width, preconditioned
                        )
                        store_block(
                            scratch.direction,
                            index,
                            width,
                            vd.tensor.zeros(REAL, (BODY_DOFS,)),
                        )
                        rz_part = rz_part - vd.dot(gradient, preconditioned)
                        gg_part = gg_part + vd.dot(gradient, gradient)
                    vd.storage_barrier()
                    partials[lane, 0] = rz_part
                    partials[lane, 1] = gg_part
                    partials[lane, 2] = REAL(0.0)
                    vd.workgroup_barrier()
                    starting = lane_sums(partials)
                    rz = vd.workgroup_uniform(starting[0])
                    remaining = vd.workgroup_uniform(starting[1])
                    limit = tolerance * tolerance * remaining
                    steps = 0
                    while remaining > limit and steps < dofs:
                        # The cones' `G J p`.
                        vd.storage_barrier()
                        for c in range(first + lane, last, ISLAND_LANES):
                            slot = vd.i32(sorted_slots[c])
                            change = iterate_cone(
                                rows,
                                q,
                                model.link,
                                local,
                                links,
                                tree_columns,
                                topology,
                                slot,
                                start,
                                capacity,
                                scratch.search,
                            )
                            for k in vd.static(range(CONE_SIZE)):
                                value = REAL(0.0)
                                for r in vd.static(range(CONE_SIZE)):
                                    value = (
                                        value
                                        + scratch.hessians[slot, k, r]
                                        * change[r]
                                    )
                                vd.scatter(scratch.weighted, (slot, k), value)
                        # Per member `H p`, the step along p, and the new residual and its preconditioned value.
                        vd.storage_barrier()
                        curvature_part = REAL(0.0)
                        for b in range(lane, count, ISLAND_LANES):
                            m = start + b
                            body = vd.i32(members[m])
                            w = member_tree(model, body)
                            if w >= 0:
                                curvature_part = (
                                    curvature_part
                                    + tree_hessian_times(
                                        scratch,
                                        tree_mass,
                                        tree_rows,
                                        links,
                                        tree_columns,
                                        link_rows,
                                        incidence_keys,
                                        incidence,
                                        entries,
                                        topology,
                                        w,
                                        tree_base(capacity, w),
                                    )
                                )
                                continue
                            width = member_width(model.link, body)
                            index = member_index(start, local, body)
                            mass, moment, rotational = body_inertia(
                                model, q, body
                            )
                            search = member_block(scratch.search, index, width)
                            product = inertia_times(
                                mass,
                                moment,
                                rotational,
                                search[0:3],
                                search[3:6],
                            )
                            begin, end = incident_range(
                                incidence_keys, entries, body
                            )
                            for e in range(begin, end):
                                slot, jacobian = incident_side(
                                    rows, q, incidence, e
                                )
                                product = product + rows_transposed(
                                    jacobian, slot_rows(scratch.weighted, slot)
                                )
                            stiff = elastic_product(
                                solids,
                                q,
                                scratch.velocity,
                                scratch.search,
                                h,
                                start,
                                local,
                                body,
                            )
                            for p in vd.static(range(3)):
                                product = product.at[3 + p].add(stiff[p])
                            # The product goes in `gradient`, which CG no longer reads.
                            store_block(scratch.gradient, index, width, product)
                            curvature_part = curvature_part + vd.dot(
                                search, product
                            )
                        vd.storage_barrier()
                        partials[lane, 0] = curvature_part
                        partials[lane, 1] = REAL(0.0)
                        partials[lane, 2] = REAL(0.0)
                        vd.workgroup_barrier()
                        curvature = vd.workgroup_uniform(lane_sums(partials)[0])
                        alpha = REAL(0.0)
                        if curvature > 0.0:
                            alpha = rz / curvature
                        rz_part = REAL(0.0)
                        rr_part = REAL(0.0)
                        for b in range(lane, count, ISLAND_LANES):
                            m = start + b
                            body = vd.i32(members[m])
                            w = member_tree(model, body)
                            if w >= 0:
                                base = tree_base(capacity, w)
                                tree_width = tree_dofs(topology, w)
                                for e in range(tree_width):
                                    entry = base + e
                                    vd.scatter(
                                        scratch.direction,
                                        entry,
                                        scratch.direction[entry]
                                        + alpha * scratch.search[entry],
                                    )
                                    vd.scatter(
                                        scratch.residual,
                                        entry,
                                        scratch.residual[entry]
                                        - alpha * scratch.gradient[entry],
                                    )
                                tree_block_solve(
                                    scratch.tree_blocks,
                                    w * TRIANGLE,
                                    scratch.residual,
                                    scratch.preconditioned,
                                    base,
                                    tree_width,
                                )
                                for e in range(tree_width):
                                    moved_entry = scratch.residual[base + e]
                                    rz_part = (
                                        rz_part
                                        + moved_entry
                                        * scratch.preconditioned[base + e]
                                    )
                                    rr_part = (
                                        rr_part + moved_entry * moved_entry
                                    )
                                continue
                            width = member_width(model.link, body)
                            index = member_index(start, local, body)
                            search = member_block(scratch.search, index, width)
                            store_block(
                                scratch.direction,
                                index,
                                width,
                                member_block(scratch.direction, index, width)
                                + alpha * search,
                            )
                            moved = member_block(
                                scratch.residual, index, width
                            ) - alpha * member_block(
                                scratch.gradient, index, width
                            )
                            store_block(scratch.residual, index, width, moved)
                            rz_part = rz_part + vd.dot(
                                moved,
                                block_solve(scratch.blocks, m, moved, width),
                            )
                            rr_part = rr_part + vd.dot(moved, moved)
                        vd.storage_barrier()
                        partials[lane, 0] = rz_part
                        partials[lane, 1] = rr_part
                        partials[lane, 2] = REAL(0.0)
                        vd.workgroup_barrier()
                        moved_sums = lane_sums(partials)
                        rz_next = vd.workgroup_uniform(moved_sums[0])
                        remaining = vd.workgroup_uniform(moved_sums[1])
                        if curvature <= 0.0:
                            remaining = REAL(0.0)
                        beta = REAL(0.0)
                        if rz > 0.0:
                            beta = rz_next / rz
                        rz = rz_next
                        for b in range(lane, count, ISLAND_LANES):
                            m = start + b
                            body = vd.i32(members[m])
                            w = member_tree(model, body)
                            if w >= 0:
                                base = tree_base(capacity, w)
                                for e in range(tree_dofs(topology, w)):
                                    entry = base + e
                                    vd.scatter(
                                        scratch.search,
                                        entry,
                                        scratch.preconditioned[entry]
                                        + beta * scratch.search[entry],
                                    )
                                continue
                            width = member_width(model.link, body)
                            index = member_index(start, local, body)
                            preconditioned = block_solve(
                                scratch.blocks,
                                m,
                                member_block(scratch.residual, index, width),
                                width,
                            )
                            store_block(
                                scratch.search,
                                index,
                                width,
                                preconditioned
                                + beta
                                * member_block(scratch.search, index, width),
                            )
                        steps = steps + 1
                    most_steps = vd.max(most_steps, steps)
                    all_steps = all_steps + steps

                    # The line search's terms along d from the members, then its cone sums per trial. The gradient
                    # was overwritten by CG, so the slope `g . d` comes from `M (v - v*) - J^T impulses` again.
                    curvature_part = REAL(0.0)
                    offset_part = REAL(0.0)
                    slope_part = REAL(0.0)
                    for b in range(lane, count, ISLAND_LANES):
                        m = start + b
                        body = vd.i32(members[m])
                        w = member_tree(model, body)
                        if w >= 0:
                            tree_curvature, tree_offset, tree_slope = (
                                tree_line_terms(
                                    scratch,
                                    tree_mass,
                                    tree_rows,
                                    links,
                                    tree_columns,
                                    link_rows,
                                    incidence_keys,
                                    incidence,
                                    entries,
                                    topology,
                                    w,
                                    tree_base(capacity, w),
                                )
                            )
                            curvature_part = curvature_part + tree_curvature
                            offset_part = offset_part + tree_offset
                            slope_part = slope_part + tree_slope
                            continue
                        width = member_width(model.link, body)
                        index = member_index(start, local, body)
                        mass, moment, rotational = body_inertia(model, q, body)
                        direction = member_block(
                            scratch.direction, index, width
                        )
                        pushed = inertia_times(
                            mass,
                            moment,
                            rotational,
                            direction[0:3],
                            direction[3:6],
                        )
                        lag = member_block(
                            scratch.velocity, index, width
                        ) - member_block(scratch.target, index, width)
                        generalized = vd.tensor.zeros(REAL, (6,))
                        begin, end = incident_range(
                            incidence_keys, entries, body
                        )
                        for e in range(begin, end):
                            slot, jacobian = incident_side(
                                rows, q, incidence, e
                            )
                            generalized = generalized + rows_transposed(
                                jacobian, slot_rows(scratch.forces, slot)
                            )
                        curvature_part = curvature_part + vd.dot(
                            direction, pushed
                        )
                        offset_part = offset_part + vd.dot(lag, pushed)
                        elastic_slope, unused_bend = elastic_line(
                            solids,
                            q,
                            scratch.velocity,
                            scratch.direction,
                            h,
                            REAL(0.0),
                            start,
                            local,
                            body,
                        )
                        slope_part = (
                            slope_part
                            + vd.dot(
                                inertia_times(
                                    mass, moment, rotational, lag[0:3], lag[3:6]
                                )
                                - generalized,
                                direction,
                            )
                            + elastic_slope
                        )
                    vd.storage_barrier()
                    partials[lane, 0] = curvature_part
                    partials[lane, 1] = offset_part
                    partials[lane, 2] = slope_part
                    vd.workgroup_barrier()
                    terms = lane_sums(partials)
                    curvature = vd.workgroup_uniform(terms[0])
                    offset = vd.workgroup_uniform(terms[1])
                    slope = vd.workgroup_uniform(terms[2])
                    vd.storage_barrier()
                    step = REAL(1.0)
                    low = REAL(0.0)
                    high = REAL(SEARCH_MAX_STEP)
                    trial = REAL(SEARCH_MAX_STEP)
                    attempt = 0
                    searching = True
                    while searching and attempt <= search_iterations:
                        first_part = REAL(0.0)
                        second_part = REAL(0.0)
                        for c in range(first + lane, last, ISLAND_LANES):
                            slot = vd.i32(sorted_slots[c])
                            velocities = iterate_cone(
                                rows,
                                q,
                                model.link,
                                local,
                                links,
                                tree_columns,
                                topology,
                                slot,
                                start,
                                capacity,
                                scratch.velocity,
                            )
                            changes = iterate_cone(
                                rows,
                                q,
                                model.link,
                                local,
                                links,
                                tree_columns,
                                topology,
                                slot,
                                start,
                                capacity,
                                scratch.direction,
                            )
                            impulse, g = cone_impulse(
                                rows, slot, velocities + trial * changes
                            )
                            first_part = first_part - vd.dot(impulse, changes)
                            second_part = second_part + vd.dot(
                                changes, g @ changes
                            )
                        for b in range(lane, count, ISLAND_LANES):
                            body = vd.i32(members[start + b])
                            w = member_tree(model, body)
                            if w >= 0:
                                tree_first, tree_second = tree_trial(
                                    scratch,
                                    tree_rows,
                                    topology,
                                    w,
                                    tree_base(capacity, w),
                                    trial,
                                )
                                first_part = first_part + tree_first
                                second_part = second_part + tree_second
                            else:
                                elastic_first, elastic_second = elastic_line(
                                    solids,
                                    q,
                                    scratch.velocity,
                                    scratch.direction,
                                    h,
                                    trial,
                                    start,
                                    local,
                                    body,
                                )
                                first_part = first_part + elastic_first
                                second_part = second_part + elastic_second
                        vd.storage_barrier()
                        partials[lane, 0] = first_part
                        partials[lane, 1] = second_part
                        partials[lane, 2] = REAL(0.0)
                        vd.workgroup_barrier()
                        sums = lane_sums(partials)
                        first_sum = vd.workgroup_uniform(sums[0])
                        second_sum = vd.workgroup_uniform(sums[1])
                        trial, step, low, high, searching = search_advance(
                            attempt,
                            offset + trial * curvature + first_sum,
                            curvature + second_sum,
                            slope,
                            search_tolerance,
                            trial,
                            step,
                            low,
                            high,
                        )
                        attempt = attempt + 1
                    vd.storage_barrier()
                    for b in range(lane, count, ISLAND_LANES):
                        body = vd.i32(members[start + b])
                        w = member_tree(model, body)
                        if w >= 0:
                            base = tree_base(capacity, w)
                            for e in range(tree_dofs(topology, w)):
                                entry = base + e
                                vd.scatter(
                                    scratch.velocity,
                                    entry,
                                    scratch.velocity[entry]
                                    + step * scratch.direction[entry],
                                )
                            continue
                        width = member_width(model.link, body)
                        index = member_index(start, local, body)
                        moved = member_block(
                            scratch.velocity, index, width
                        ) + step * member_block(scratch.direction, index, width)
                        store_block(scratch.velocity, index, width, moved)

            # The impulses at the solved velocity, for the contact forces.
            vd.storage_barrier()
            for c in range(first + lane, last, ISLAND_LANES):
                slot = vd.i32(sorted_slots[c])
                velocities = iterate_cone(
                    rows,
                    q,
                    model.link,
                    local,
                    links,
                    tree_columns,
                    topology,
                    slot,
                    start,
                    capacity,
                    scratch.velocity,
                )
                impulse, unused_g = cone_impulse(rows, slot, velocities)
                for k in vd.static(range(CONE_SIZE)):
                    vd.scatter(impulses, (slot, k), impulse[k])
        else:
            # With nothing to solve the step is the free velocity.
            for b in range(lane, count, ISLAND_LANES):
                body = vd.i32(members[start + b])
                if member_tree(model, body) < 0:
                    width = member_width(model.link, body)
                    index = member_index(start, local, body)
                    store_block(
                        scratch.velocity,
                        index,
                        width,
                        member_block(scratch.target, index, width),
                    )
        if lane == 0:
            vd.atomic_add(stats, STAT_ITERATIVE, vd.i32(1))
            vd.atomic_max(stats, STAT_ITERATIONS, iterations)
            vd.atomic_max(stats, STAT_CG_ITERATIONS, most_steps)
            vd.atomic_add(stats, STAT_CG_WORK, all_steps)
        for b in range(lane, count, ISLAND_LANES):
            body = vd.i32(members[start + b])
            w = member_tree(model, body)
            if w >= 0:
                write_tree(
                    scratch,
                    tree_rows,
                    tree_v,
                    topology,
                    w,
                    tree_base(capacity, w),
                    iterations,
                )
            else:
                width = member_width(model.link, body)
                write_velocity(
                    velocity,
                    body,
                    width,
                    member_block(
                        scratch.velocity,
                        member_index(start, local, body),
                        width,
                    ),
                )


@vd.kernel(workgroup_size=(1, 1, 1))
def clear_stats(stats: vd.TensorView[vd.i32, (STATS,), vd.write]) -> None:
    for e in vd.static(range(STATS)):
        stats[e] = 0


def _groups(count: int, lanes: int = LANES) -> tuple[int, int, int]:
    return (max(-(-count // lanes), 1), 1, 1)


class IslandSolve(vd.Module):
    """The substep's solved velocity of every active body from the cones in `rows`, by island.

    `classes` is the most dofs of each class solved by one invocation per island, then of each solved by one
    workgroup per island, ascending; together they are `ITERATIVE_CLASS` classes, and larger islands are solved by
    conjugate gradients. `articulations` is the layout of the scene's articulation rows, None without them. The
    cones are the slots of a contact buffer of `pair_capacity` pairs and `sdf_capacity` SDF pairs, of which the
    solve takes the live ones (`LiveSlots`). A `serial` solve, for the CPU, solves the workgroup classes' islands as
    dense ones, gives an iterative island's workgroup one lane and sorts in one invocation."""

    def __init__(
        self,
        real,
        body_capacity: int,
        pair_capacity: int,
        sdf_capacity: int,
        cone_size: int,
        classes: tuple[tuple[int, ...], tuple[int, ...]] = (
            DENSE_CLASSES,
            GROUP_CLASSES,
        ),
        articulations: RowLayout | None = None,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.island_lanes = 1 if serial else GROUP_LANES
        self.articulated = articulations is not None
        trees = articulations if self.articulated else placeholder(real).layout
        # A kernel takes only the specializations it reaches: `contact_rows` the tree's topology and dynamics, the
        # iterative solve its rows too.
        self.link_specializations = {
            **{
                name: trees.specializations[name]
                for name in (
                    REAL,
                    LINKS,
                    DOFS,
                    WORLDS,
                    TRIANGLE,
                )
            },
            CONE_SIZE: int(cone_size),
            ARTICULATED: int(self.articulated),
        }
        self.table_specializations = {
            name: self.link_specializations[name]
            for name in (REAL, LINKS, DOFS)
        } | {ARTICULATED: int(self.articulated)}
        self.tree_specializations = {
            **self.link_specializations,
            **{
                name: trees.specializations[name]
                for name in (CONSTRAINTS, ROWS, DENSE_ROWS)
            },
        }
        self.iterative_specializations = {
            **self.tree_specializations,
            ISLAND_LANES: self.island_lanes,
        }
        self.tree_worlds = trees.worlds
        self.tree_sizes = trees.sizes
        dense, grouped = (tuple(int(dofs) for dofs in kind) for kind in classes)
        if serial:
            # A workgroup class's Newton iteration barriers at every column of its factorization and substitutions,
            # which on the CPU resumes each of its lanes, so there one invocation solves the island instead.
            dense, grouped = dense + grouped, ()
        dofs_by_class = dense + grouped
        if (
            len(dofs_by_class) != ITERATIVE_CLASS
            or not dense
            or dofs_by_class[0] < PARTICLE_DOFS
            or any(
                a >= b
                for a, b in zip(dofs_by_class, dofs_by_class[1:], strict=False)
            )
        ):
            raise ValueError(
                f"island classes are {ITERATIVE_CLASS} ascending dof counts from {PARTICLE_DOFS}, dense ones first"
            )
        if grouped and grouped[-1] > GROUP_LANES:
            raise ValueError(
                f"a workgroup class holds at most {GROUP_LANES} dofs, a Hessian row per lane"
            )
        if grouped and _group_storage(grouped[-1], real) > GROUP_STORAGE:
            raise ValueError(
                f"a workgroup class's storage at {grouped[-1]} dofs passes {GROUP_STORAGE} bytes"
            )
        self.real = real
        self.cone_size = int(cone_size)
        self.capacity = int(body_capacity)
        self.pair_capacity = int(pair_capacity)
        self.sdf_capacity = int(sdf_capacity)
        self.slots = slot_count(pair_capacity, sdf_capacity)
        self.class_dofs = dofs_by_class
        bits = max(self.capacity.bit_length(), 1)
        # Past every body row, so an inactive body or an empty slot sorts after every island.
        self.sentinel = (1 << bits) - 1
        # Every tree with a cone to another merges with one each round, so the trees of a component halve.
        self.rounds = tuple(range(bits + 1))
        self.classes = tuple(enumerate(dense))
        self.first_group_class = len(dense)
        # An island with an articulation, one per world at most, is in the first workgroup class that admits it or
        # else the iterative class, whatever its pool members' dofs.
        trees_per_class = self.tree_worlds if self.articulated else 0
        # Per workgroup class its index, dofs, and the most islands it can have, each past the class below's dofs.
        self.group_classes = tuple(
            (
                size_class,
                dofs_by_class[size_class],
                self._most_islands(dofs_by_class[size_class - 1])
                + trees_per_class,
            )
            for size_class in range(len(dense), ITERATIVE_CLASS)
        )
        self.group_specializations = {
            size_class: {**self.tree_specializations, CLASS_DOFS: dofs}
            for size_class, dofs, _ in self.group_classes
        }
        # Every island holding a tet is iterative whatever its dofs, and has at least a tet's four particles.
        self.iterative_limit = max(
            self._most_islands(dofs_by_class[-1]), self.capacity // 4
        )
        if self.articulated:
            self.iterative_limit += self.tree_worlds
        # The relative CG residual each Newton step solves to. Stopped anywhere, CG from zero is a descent direction and
        # the Newton test decides convergence, so this trades CG steps against Newton steps: tight in f64, where the
        # iterative class follows the dense ones (`test_islands.py`); loose in f32, where stiff stacks keep CG from
        # tighter residuals within its cap and its capped directions cost more Newton steps than loose ones.
        self.cg_tolerance = 1e-12 if real == vd.f64 else 1e-1
        self.solve_lanes = SOLVE_LANES
        self.class_limit = _groups(self.capacity, SOLVE_LANES)[0]
        self.body_grid = _groups(self.capacity)
        self.entries = 2 * self.slots
        self.by_island = lib.RadixSort(self.capacity, bits, serial=serial)
        self.slots_by_island = lib.CountedRadixSort(
            self.slots, bits, serial=serial
        )
        self.by_body = lib.CountedRadixSort(self.entries, bits, serial=serial)
        self.heads = lib.Compact(self.capacity)
        self.by_class = lib.RadixSort(self.capacity, CLASS_BITS, serial=serial)
        self.system_size = 1
        below = 0
        for dofs in dense:
            self.system_size = max(
                self.system_size,
                self._most_islands(below) * (dofs * (dofs + 1) // 2),
            )
            below = dofs

    def _most_islands(self, below: int) -> int:
        """The most islands of more than `below` dofs: each has more pool members than `below` free bodies' dofs fill,
        the widest pool members."""
        return max(self.capacity // (below // BODY_DOFS + 1), 1)

    def forward(
        self,
        model: BodyModel,
        q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
        v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        free: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        rows: ContactRows,
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        velocity: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write],
        stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
        rest: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
        asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        dynamics: Dynamics,
        tree_rows: Rows,
        tree_v: vd.TensorView[REAL, (vd.dyn, DOFS), vd.read_write],
        link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
        links: vd.TensorView[REAL, (vd.dyn, 2, CONE_SIZE, 6), vd.read],
        topology: Topology,
        live: LiveSlots,
        slot_groups: vd.TensorView[vd.u32, (3,), vd.read],
        entry_groups: vd.TensorView[vd.u32, (3,), vd.read],
        incidence_order: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
        incidence: vd.TensorView[vd.u32, (vd.dyn,), vd.read_write],
        count: vd.u32,
        solids: SolidElements,
        tet_groups: vd.u32,
    ) -> None:
        """Solves the substep's islands; `incidence_order` and `incidence` (`entries` each) end as the live cone
        sides sorted by body (`incidence_keys`), for `incident_range`."""
        capacity = self.capacity
        nodes = vd.storage.zeros(dtype=vd.i32, shape=(capacity,))
        body_nodes(model.link, link_rows, nodes, count, grid=self.body_grid)
        labels = vd.storage.zeros(dtype=vd.i32, shape=(capacity,))
        hooks = vd.storage.zeros(dtype=vd.i32, shape=(capacity,))
        keys = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        values = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        sorted_keys = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        members = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        slot_keys_ = vd.storage.zeros(dtype=vd.u32, shape=(self.slots,))
        slot_values = vd.storage.zeros(dtype=vd.u32, shape=(self.slots,))
        sorted_slot_keys = vd.storage.zeros(dtype=vd.u32, shape=(self.slots,))
        sorted_slots = vd.storage.zeros(dtype=vd.u32, shape=(self.slots,))
        flags = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        starts = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        islands = vd.storage.zeros(
            dtype=vd.i32, shape=(capacity, ISLAND_FIELDS)
        )
        local = vd.storage.zeros(dtype=vd.i32, shape=(capacity,))
        island_of = vd.storage.zeros(dtype=vd.i32, shape=(capacity,))
        class_keys = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        class_values = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        sorted_classes = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        by_class = vd.storage.zeros(dtype=vd.u32, shape=(capacity,))
        ranges = vd.storage.zeros(dtype=vd.i32, shape=(CLASSES, 2))
        system = vd.storage.zeros(dtype=self.real, shape=(self.system_size,))
        reset_labels(labels, count, grid=self.body_grid)
        for _ in self.rounds:
            copy_labels(labels, hooks, count, grid=self.body_grid)
            hook_edges(
                rows.bodies,
                nodes,
                labels,
                hooks,
                live,
                grid=slot_groups,
            )
            hook_elements(
                solids,
                nodes,
                labels,
                hooks,
                grid=(tet_groups, 1, 1),
                specializations={REAL: self.real},
            )
            compress_labels(hooks, labels, count, grid=self.body_grid)
        count_unmerged(
            rows.bodies,
            nodes,
            labels,
            stats,
            live,
            grid=slot_groups,
        )
        body_keys(
            model.active,
            nodes,
            labels,
            keys,
            values,
            count,
            self.sentinel,
            grid=self.body_grid,
        )
        self.by_island(keys, values, sorted_keys, members, count)
        slot_keys(
            rows.bodies,
            nodes,
            labels,
            slot_keys_,
            slot_values,
            live,
            self.sentinel,
            grid=slot_groups,
        )
        self.slots_by_island(
            slot_keys_, slot_values, sorted_slot_keys, sorted_slots, live.slots
        )
        island_heads(sorted_keys, flags, capacity, grid=self.body_grid)
        island_count = self.heads(flags, starts)
        island_table(
            sorted_keys,
            members,
            starts,
            island_count,
            sorted_slot_keys,
            asleep,
            model.link,
            islands,
            local,
            island_of,
            class_keys,
            class_values,
            stats,
            live,
            topology,
            solids,
            capacity,
            self.class_dofs,
            self.first_group_class,
            grid=self.body_grid,
            specializations=self.table_specializations,
        )
        self.by_class(
            class_keys, class_values, sorted_classes, by_class, capacity
        )
        class_ranges(sorted_classes, ranges, capacity, grid=(1, 1, 1))
        for size_class, dofs in self.classes:
            groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
            class_grid(
                ranges,
                groups,
                size_class,
                self.solve_lanes,
                self.class_limit,
                grid=(1, 1, 1),
            )
            solve_islands(
                model,
                q,
                v,
                free,
                rows,
                members,
                local,
                islands,
                by_class,
                ranges,
                sorted_slots,
                settings,
                velocity,
                impulses,
                system,
                stats,
                size_class,
                grid=groups,
                specializations={
                    REAL: self.real,
                    CONE_SIZE: self.cone_size,
                    CLASS_DOFS: dofs,
                },
            )
        cone_velocities = vd.storage.zeros(
            dtype=self.real, shape=(self.slots, self.cone_size)
        )
        cone_changes = vd.storage.zeros(
            dtype=self.real, shape=(self.slots, self.cone_size)
        )
        for size_class, _, limit in self.group_classes:
            groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
            class_grid(ranges, groups, size_class, 1, limit, grid=(1, 1, 1))
            solve_island_groups(
                model,
                q,
                v,
                free,
                rows,
                members,
                local,
                islands,
                by_class,
                ranges,
                sorted_slots,
                settings,
                velocity,
                impulses,
                stats,
                dynamics.mass,
                dynamics.free,
                dynamics.columns,
                tree_rows,
                tree_v,
                links,
                topology,
                cone_velocities,
                cone_changes,
                size_class,
                grid=groups,
                specializations=self.group_specializations[size_class],
            )
        entry_keys = vd.storage.zeros(dtype=vd.u32, shape=(self.entries,))
        entry_values = vd.storage.zeros(dtype=vd.u32, shape=(self.entries,))
        incidence_keys(
            rows.bodies,
            entry_keys,
            entry_values,
            live,
            self.sentinel,
            grid=entry_groups,
        )
        self.by_body(
            entry_keys, entry_values, incidence_order, incidence, live.entries
        )
        sizes = self.tree_sizes
        trees = self.tree_worlds
        flat = (6 * capacity + sizes["dofs"] * trees,)
        # Uncleared: an iterative island writes its members', cones' and tree's entries before it reads them, and
        # reads no other island's.
        scratch = IslandScratch(
            velocity=vd.storage.empty(dtype=self.real, shape=flat),
            target=vd.storage.empty(dtype=self.real, shape=flat),
            gradient=vd.storage.empty(dtype=self.real, shape=flat),
            direction=vd.storage.empty(dtype=self.real, shape=flat),
            residual=vd.storage.empty(dtype=self.real, shape=flat),
            search=vd.storage.empty(dtype=self.real, shape=flat),
            preconditioned=vd.storage.empty(dtype=self.real, shape=flat),
            blocks=vd.storage.empty(dtype=self.real, shape=(capacity, BLOCK)),
            forces=vd.storage.empty(
                dtype=self.real, shape=(self.slots, self.cone_size)
            ),
            hessians=vd.storage.empty(
                dtype=self.real,
                shape=(self.slots, self.cone_size, self.cone_size),
            ),
            weighted=vd.storage.empty(
                dtype=self.real, shape=(self.slots, self.cone_size)
            ),
            tree_blocks=vd.storage.empty(
                dtype=self.real,
                shape=(trees * sizes["dofs"] * (sizes["dofs"] + 1) // 2,),
            ),
            tree_forces=vd.storage.empty(
                dtype=self.real, shape=(trees * sizes["rows"],)
            ),
            tree_hessians=vd.storage.empty(
                dtype=self.real,
                shape=(
                    trees
                    * sizes["constraints"]
                    * self.cone_size
                    * self.cone_size,
                ),
            ),
        )
        groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
        class_grid(
            ranges,
            groups,
            ITERATIVE_CLASS,
            1,
            self.iterative_limit,
            grid=(1, 1, 1),
        )
        solve_island_iterations(
            MemberBodies(inertia=model.inertia, link=model.link),
            q,
            v,
            free,
            rows,
            members,
            local,
            islands,
            by_class,
            ranges,
            sorted_slots,
            incidence_order,
            incidence,
            settings,
            velocity,
            impulses,
            scratch,
            stats,
            dynamics.mass,
            dynamics.free,
            dynamics.columns,
            tree_rows,
            tree_v,
            link_rows,
            links,
            TreeDofs(
                sizes=topology.sizes,
                spans=topology.spans,
                dof_links=topology.dof_links,
            ),
            live.entries,
            solids,
            self.capacity,
            self.cg_tolerance,
            grid=groups,
            specializations=self.iterative_specializations,
        )
        settle_islands(
            model,
            q,
            velocity,
            rest,
            asleep,
            members,
            islands,
            island_count,
            class_keys,
            ranges,
            settings,
            stats,
            capacity,
            grid=self.body_grid,
            specializations={REAL: self.real},
        )
        resting_impulses(
            rows,
            nodes,
            island_of,
            class_keys,
            impulses,
            live,
            grid=slot_groups,
            specializations={REAL: self.real, CONE_SIZE: self.cone_size},
        )


class ContactStep(vd.Module):
    """`substeps` substeps of a scene's free bodies and articulations with contact: per substep the articulations'
    predict and constraints and their links' proxies posed, the broadphase once over the step at the first substep's
    poses, the free bodies' free motion, the narrowphase at the substep's poses, the cones, the islands' solve, the
    articulations' own solve and the integration; then the articulations' sensors (`sensing.py`). The
    articulations' kernels launch once per row class. A `serial`
    step, for the CPU, solves the workgroup classes' islands as dense ones, gives the workgroups that only stride their
    work (an iterative island's, a world's refit) one lane and sorts in one invocation."""

    def __init__(
        self,
        real,
        substeps: int,
        body_capacity: int,
        shape_capacity: int,
        pair_capacity: int,
        worlds: int,
        cone_size: int,
        *,
        sdf_capacity: int = 0,
        hierarchy: bool = False,
        island_classes: tuple[tuple[int, ...], tuple[int, ...]] = (
            DENSE_CLASSES,
            GROUP_CLASSES,
        ),
        articulations: RowLayout | None = None,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.real = real
        self.substeps = tuple(range(int(substeps)))
        self.body_capacity = int(body_capacity)
        self.cone_size = int(cone_size)
        self.pair_capacity = int(pair_capacity)
        self.sdf_capacity = int(sdf_capacity)
        self.shape_capacity = int(shape_capacity)
        self.worlds = int(worlds)
        self.index = ShapeIndexing(
            real, shape_capacity, worlds, hierarchy=hierarchy, serial=serial
        )
        self.find_pairs = PairFinding(
            real, shape_capacity, pair_capacity, worlds, hierarchy=hierarchy
        )
        self.refit = IndexRefit(
            real, shape_capacity, worlds, hierarchy=hierarchy, serial=serial
        )
        self.narrowphase = NarrowPhase(
            real, pair_capacity, sdf_capacity, serial=serial
        )
        self.islands = IslandSolve(
            real,
            body_capacity,
            pair_capacity,
            sdf_capacity,
            cone_size,
            island_classes,
            articulations,
            serial,
        )
        self.articulated = articulations is not None
        trees = articulations if self.articulated else placeholder(real).layout
        self.launches = trees.launches()
        self.pose_specializations = {
            name: trees.specializations[name]
            for name in (
                REAL,
                LINKS,
                DOFS,
                WORLDS,
                TRIANGLE,
            )
        }
        self.tree_links = trees.worlds * trees.sizes["links"]
        self.link_grid = _groups(self.tree_links)
        self.ray_grid = (trees.worlds, 1, 1)
        self.tree_count = trees.worlds
        self.ray_specializations = {
            REAL: real,
            LINKS: trees.sizes["links"],
            PRECISE: int(real == vd.f64),
            HIERARCHY: int(bool(hierarchy)),
            RAYS: 1,
        }
        self.force_specializations = {
            REAL: real,
            LINKS: trees.sizes["links"],
            CONE_SIZE: self.cone_size,
        }

    @staticmethod
    def for_scene(
        scene,
        substeps: int,
        hierarchy: bool | None = None,
        island_classes: tuple[tuple[int, ...], tuple[int, ...]] = (
            DENSE_CLASSES,
            GROUP_CLASSES,
        ),
        serial: bool = False,
    ) -> ContactStep:
        """A step for the scene's current capacities and materials; build it again after they change."""
        broadphase = scene.broadphase(hierarchy)
        articulations = scene.articulations
        return ContactStep(
            scene.real,
            substeps,
            scene.bodies.capacity,
            scene.shapes.capacity,
            scene.pair_capacity,
            scene.worlds,
            scene.cone_size,
            sdf_capacity=scene.sdf_pair_capacity,
            hierarchy=broadphase.hierarchy,
            island_classes=island_classes,
            articulations=None
            if articulations is None
            else articulations.layout,
            serial=serial,
        )

    def forward(
        self,
        shapes: ShapeRows,
        surfaces: SurfaceTriangles,
        hulls: HullTable,
        sdfs: SdfTable,
        tree: StaticTree,
        state: BodyState,
        model: BodyModel,
        free: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
        gravity: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
        materials: vd.TensorView[REAL, (vd.dyn, MAT_FIELDS), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write],
        pair_counts: vd.TensorView[vd.u32, (2,), vd.read_write],
        contact_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        contact_points: vd.TensorView[
            REAL, (vd.dyn, POINT_FIELDS), vd.read_write
        ],
        contact_found: vd.TensorView[vd.u32, (1,), vd.read_write],
        rows: ContactRows,
        impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read_write],
        stats: vd.TensorView[vd.i32, (STATS,), vd.read_write],
        topology: Topology,
        parameters: Parameters,
        tree_state: TreeState,
        control: Control,
        dynamics: Dynamics,
        tree_rows: Rows,
        link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
        links: vd.TensorView[REAL, (vd.dyn, 2, CONE_SIZE, 6), vd.read_write],
        sensor_layout: SensorLayout,
        sensors: Sensors,
        report: ContactReport,
        body_rows: vd.u32,
        shape_rows: vd.u32,
        body_groups: vd.u32,
        solids: SolidElements,
        tet_groups: vd.u32,
    ) -> None:
        velocity = vd.storage.zeros(
            dtype=self.real, shape=(self.body_capacity, 6)
        )
        clear_stats(stats, grid=(1, 1, 1))
        index = ShapeIndex(
            keys=vd.storage.zeros(dtype=vd.u32, shape=(self.shape_capacity,)),
            order=vd.storage.zeros(dtype=vd.u32, shape=(self.shape_capacity,)),
            ranges=vd.storage.zeros(dtype=vd.i32, shape=(self.worlds, 2)),
            bounds=vd.storage.zeros(
                dtype=self.real, shape=(self.shape_capacity, 6)
            ),
            children=vd.storage.zeros(
                dtype=vd.i32, shape=(self.shape_capacity, 2)
            ),
            spans=vd.storage.zeros(
                dtype=vd.i32, shape=(self.shape_capacity, 2)
            ),
            nodes=vd.storage.zeros(
                dtype=self.real, shape=(self.shape_capacity, 6)
            ),
        )
        for substep in self.substeps:
            if self.articulated:
                for start, count, specialized in self.launches:
                    predict_trees(
                        topology,
                        parameters,
                        tree_state,
                        control,
                        dynamics,
                        settings,
                        count,
                        start,
                        grid=(count, 1, 1),
                        specializations=specialized,
                    )
                    constrain_trees(
                        topology,
                        parameters,
                        tree_state,
                        dynamics,
                        tree_rows,
                        settings,
                        count,
                        start,
                        grid=(count, 1, 1),
                        specializations=specialized,
                    )
                pose_links(
                    topology,
                    dynamics,
                    tree_state.v,
                    link_rows,
                    state,
                    self.tree_links,
                    grid=self.link_grid,
                    specializations=self.pose_specializations,
                )
            if substep == 0:
                self.index(
                    shapes, state.q, state.v, settings, index, shape_rows
                )
                self.find_pairs(
                    shapes,
                    model.link,
                    index,
                    tree,
                    pairs,
                    pair_counts,
                    shape_rows,
                )
            predict_bodies(
                state,
                model,
                free,
                gravity,
                settings,
                body_rows,
                grid=(body_groups, 1, 1),
                specializations={REAL: self.real},
            )
            self.narrowphase(
                shapes,
                surfaces,
                hulls,
                sdfs,
                tree,
                materials,
                state.q,
                state.v,
                settings,
                pairs,
                pair_counts,
                contact_counts,
                contact_slots,
                contact_points,
                contact_found,
            )
            live = LiveSlots(
                slots=vd.storage.zeros(dtype=vd.u32, shape=(1,)),
                entries=vd.storage.zeros(dtype=vd.u32, shape=(1,)),
            )
            slot_groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
            entry_groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
            count_live_slots(
                pair_counts,
                contact_found,
                live,
                slot_groups,
                entry_groups,
                self.pair_capacity,
                self.sdf_capacity,
                grid=(1, 1, 1),
            )
            incidence_order = vd.storage.zeros(
                dtype=vd.u32, shape=(self.islands.entries,)
            )
            incidence = vd.storage.zeros(
                dtype=vd.u32, shape=(self.islands.entries,)
            )
            contact_rows(
                shapes,
                tree.owners,
                model,
                state.q,
                state.v,
                free,
                materials,
                settings,
                pairs,
                pair_counts,
                contact_slots,
                contact_points,
                rows,
                impulses,
                topology,
                dynamics,
                links,
                live,
                grid=slot_groups,
                specializations=self.islands.link_specializations,
            )
            self.islands(
                model,
                state.q,
                state.v,
                free,
                rows,
                settings,
                velocity,
                impulses,
                stats,
                state.rest,
                state.asleep,
                dynamics,
                tree_rows,
                tree_state.v,
                link_rows,
                links,
                topology,
                live,
                slot_groups,
                entry_groups,
                incidence_order,
                incidence,
                body_rows,
                solids,
                tet_groups,
            )
            if self.articulated:
                for start, count, specialized in self.launches:
                    solve_trees(
                        topology,
                        tree_state,
                        dynamics,
                        tree_rows,
                        settings,
                        count,
                        start,
                        grid=(count, 1, 1),
                        specializations=specialized,
                    )
            integrate_bodies(
                state,
                model,
                velocity,
                settings,
                body_rows,
                grid=(body_groups, 1, 1),
                specializations={REAL: self.real},
            )
        clear_report(report, grid=(1, 1, 1), specializations={REAL: self.real})
        report_contacts(
            shapes,
            tree.owners,
            pairs,
            pair_counts,
            contact_slots,
            contact_points,
            rows.frames,
            impulses,
            live.slots,
            settings,
            report,
            grid=slot_groups,
            specializations={REAL: self.real, CONE_SIZE: self.cone_size},
        )
        if self.articulated:
            # The rays read the link poses `sense` writes, and the forces the last substep's cones and incidence.
            for start, count, specialized in self.launches:
                sense(
                    topology,
                    parameters,
                    tree_state,
                    sensor_layout,
                    sensors,
                    settings,
                    count,
                    start,
                    grid=(count, 1, 1),
                    specializations=specialized,
                )
            link_contact_forces(
                link_rows,
                rows.frames,
                impulses,
                incidence_order,
                incidence,
                live.entries,
                settings,
                sensors,
                self.tree_links,
                grid=self.link_grid,
                specializations=self.force_specializations,
            )
            # The scan keeps the step's sort, valid since no shape changes world or activity within a step, and refits
            # its boxes at the end poses over the swept ones, which no pair search reads after the first substep.
            self.refit(shapes, state.q, state.v, settings, index, shape_rows)
            cast_rays(
                sensor_layout,
                sensors,
                model.world,
                model.link,
                link_rows,
                shapes,
                state.q,
                surfaces,
                hulls,
                sdfs,
                tree,
                index,
                self.tree_count,
                grid=self.ray_grid,
                specializations=self.ray_specializations,
            )
