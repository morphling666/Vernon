"""Staggered coupling of deformables with rigid bodies and articulations (architecture.md 7.4): the pools'
(`PoolCoupling`) and a cooked model's links (`ModelCoupling`). The deformables are either family, mesh deformables
(`MeshDeformables`, VBD) or continuum material (`Continuum`, MLS-MPM); both take colliders and return their
impulses the same way.

A step moves the rigid side first; then the deformables, each coupled shape a collider moving from its pose at the
step's start toward its pose at the step's end. Every coupled body responds to its colliders' reactions within the
deformables' step, substep by substep. A free body takes the pose and the change of velocity it ends with. The
continuum's contact solve takes each articulation's change of generalized velocity as unknowns, on the inertia
and motion columns the rigid step factored (`kernels.Dynamics`), so its joints share the reactions exactly and its
velocities take the change; VBD's links respond with their own inertia, the least their trees give them, and take
the momentum that took as their wrench over the next step. A body whose response came a step late would gain
energy on a deformable stiff against its mass: a link holding to its motion pressed sand under a foot without
bound. Everything runs on the device; the host only refreshes the pools' row tables when the pools compact.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Annotated, ClassVar, Sequence, Union

import numpy as np
import vernon_dsl as vd

from .bodies import PARTICLE, Scene, symmetric_inverse
from .continuum_cook import CookedContinuum
from .deformable_contact import (
    BODY_CENTER,
    BODY_FIELDS,
    BODY_INVERSE_INERTIA,
    BODY_INVERSE_MASS,
    BODY_PUSHED,
    BODY_TURNED,
    POSE_FIELDS,
    Attachment,
    ColliderMesh,
    box_collider,
    convex_collider,
    sphere_collider,
)
from .deformable_cook import CookedDeformables
from .islands import ContactStep
from .kernels import (
    BALL,
    CONFIGS,
    CONTACTS,
    DOF_CAP,
    EXACT,
    FREE,
    LINKS,
    LOOPS,
    PRISMATIC,
    REVOLUTE,
    SET_FRAME_STEP,
    SETTINGS,
    TRIANGLE,
    WORLDS,
    Dynamics,
    SensorLayout,
    Sensors,
    Topology,
    dof_paths,
    moves,
    row_sizes,
    sense,
    tree_row,
)
from .kernels import State as TreeState
from .model import Model, Step, numpy_dtype
from .mpm import ContinuumOptions, ContinuumWorld
from .pools import Handle
from .reference import forward_kinematics
from .reference import matrix_quaternion as matrix_to_quaternion
from .spatial import (
    DOFS,
    REAL,
    congruent,
    matrix_quaternion,
    quaternion_matrix,
    quaternion_product,
)
from .template import ShapeKind, WorldTemplate
from .vbd import DeformableWorld, VbdOptions

COUPLING_LANES = 64
# A collider's body pose at the step's start: rotation (w, x, y, z), then origin.
START_FIELDS = 7
# Segments around a cylinder's and points over a capsule's collider hull.
ROUND_SEGMENTS = 32
ROUND_POINTS = 200
# The rigid step's specializations `take_articulations` and `load_articulations` read; a kernel takes only those it
# reaches.
TAKE_SPECIALIZATIONS = (REAL, LINKS, DOFS, CONFIGS, LOOPS, CONTACTS, EXACT)
LOAD_SPECIALIZATIONS = (*TAKE_SPECIALIZATIONS, TRIANGLE, WORLDS, DOF_CAP)


def tree_specializations(cooked: dict, keys: tuple) -> dict:
    return {key: cooked[key] for key in keys}


def _rounded_points(radius: float, half: float, cylinder: bool) -> np.ndarray:
    if cylinder:
        angle = 2.0 * np.pi * np.arange(ROUND_SEGMENTS) / ROUND_SEGMENTS
        ring = np.stack(
            [
                radius * np.cos(angle),
                radius * np.sin(angle),
                np.zeros(ROUND_SEGMENTS),
            ],
            axis=1,
        )
        return np.concatenate(
            [ring + [0.0, 0.0, half], ring - [0.0, 0.0, half]]
        )
    points = sphere_collider(radius, ROUND_POINTS).vertices
    return points + np.where(points[:, 2:3] >= 0.0, half, -half) * np.array(
        [0.0, 0.0, 1.0]
    )


def _collider(
    kind: ShapeKind, size: np.ndarray, hull_points=None
) -> ColliderMesh:
    if kind == ShapeKind.BOX:
        return box_collider(size)
    if kind == ShapeKind.SPHERE:
        return sphere_collider(size[0], ROUND_POINTS)
    if kind in (ShapeKind.CAPSULE, ShapeKind.CYLINDER):
        return convex_collider(
            _rounded_points(size[0], size[1], kind == ShapeKind.CYLINDER)
        )
    if kind == ShapeKind.HULL and hull_points is not None:
        return convex_collider(hull_points)
    raise ValueError(
        f"a {kind.name} shape does not couple; the ground is the deformables' own (their options' ground)"
    )


@dataclass(frozen=True)
class MeshDeformables:
    """Cooked mesh deformables on VBD (`vbd.DeformableWorld`). Their friction is the options' against every
    collider; `attachments` name colliders by their index among the coupled shapes. VBD's local solves take no
    articulation as an unknown, so a link responds with its own inertia and takes the momentum that took as its
    wrench over the next step."""

    cooked: CookedDeformables
    options: VbdOptions = VbdOptions()
    attachments: Sequence[Attachment] = ()
    solves_articulations: ClassVar[bool] = False

    def world(
        self, real, colliders, friction, bodies, articulations, dofs
    ) -> DeformableWorld:
        options = replace(self.options, reactions=True)
        return DeformableWorld(
            self.cooked, real, options, colliders, self.attachments, bodies
        )


@dataclass(frozen=True)
class Continuum:
    """Cooked continuum material on MLS-MPM (`mpm.ContinuumWorld`) of at most `blocks` active grid blocks. Its
    friction against a collider is the coupled shape's material's; its contact solve takes each articulation's
    change of velocity as unknowns."""

    cooked: CookedContinuum
    options: ContinuumOptions = ContinuumOptions()
    blocks: int | None = None
    solves_articulations: ClassVar[bool] = True

    def world(
        self, real, colliders, friction, bodies, articulations, dofs
    ) -> ContinuumWorld:
        return ContinuumWorld(
            self.cooked,
            real,
            self.options,
            colliders,
            friction,
            bodies,
            articulations,
            dofs,
            blocks=self.blocks,
        )


Deformables = Union[MeshDeformables, Continuum]


def shape_collider(scene: Scene, shape: Handle) -> ColliderMesh:
    """The collider mesh of a pools shape in the shape's frame: a box, a sphere's, a capsule's or a cylinder's
    hull, or a hull shape's points' hull."""
    row = scene.shapes.row(shape)
    kind = ShapeKind(int(scene.shapes.storages["kind"].to_numpy()[row]))
    size = (
        scene.shapes.storages["geometry"]
        .to_numpy()[row, 0:3]
        .astype(np.float64)
    )
    hull = None
    if kind == ShapeKind.HULL:
        hull = scene.hull(
            int(scene.shapes.storages["hull"].to_numpy()[row])
        ).points
    return _collider(kind, size, hull)


def template_collider(template: WorldTemplate, index: int) -> ColliderMesh:
    """The collider mesh of a template's shape `index` in the shape's frame, as `shape_collider`."""
    shape = template.shapes[index]
    return _collider(shape.kind, np.asarray(shape.size, dtype=np.float64))


@vd.func
def link_pose(pose):
    """A sensed link pose (origin, w, x, y, z) as a body pose (w, x, y, z, origin)."""
    return vd.Vector(
        [pose[3], pose[4], pose[5], pose[6], pose[0], pose[1], pose[2]]
    )


@vd.func
def body_pose(q, link, link_poses, b):
    """Body `b`'s pose: a link proxy's its link's as sensed (`kernels.sense`), since a proxy holds its link's pose
    where the last substep started."""
    pose = q[b]
    tree = link[b, 0]
    if tree >= 0:
        pose = link_pose(link_poses[tree, link[b, 1]])
    return pose


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def capture_starts(
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    shape_bodies: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    shape_rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's body pose before the rigid step (`body_pose`), the identity for a static shape."""
    c = gid[0]
    if c < count:
        b = shape_bodies[shape_rows[c]]
        pose = vd.Vector(
            [
                REAL(1.0),
                REAL(0.0),
                REAL(0.0),
                REAL(0.0),
                REAL(0.0),
                REAL(0.0),
                REAL(0.0),
            ]
        )
        if b >= 0:
            pose = body_pose(q, link, link_poses, b)
        starts[c] = pose


@vd.func
def shape_pose(body, geometry):
    """A shape's rotation (w, x, y, z) and origin in the world from its body's pose."""
    local = vd.Vector([geometry[6], geometry[7], geometry[8], geometry[9]])
    rotation = quaternion_product(body[0:4], local)
    origin = body[4:7] + quaternion_matrix(body[0:4]) @ geometry[3:6]
    return rotation, origin


@vd.func
def motion_between(start, end, geometry, dt):
    """A shape's motion over a step from its body's poses (w, x, y, z, origin) at the step's start and end: its
    rotation and origin at the start and the constant velocities that take it to the end, the angular one from the
    logarithm of the rotation between them."""
    first, origin = shape_pose(start, geometry)
    last, finish = shape_pose(end, geometry)
    conjugate = vd.Vector([first[0], -first[1], -first[2], -first[3]])
    turn = quaternion_product(last, conjugate)
    if turn[0] < 0.0:
        turn = -turn
    axis = turn[1:4]
    sine = vd.sqrt(vd.dot(axis, axis))
    angular = axis * 0.0
    if sine > 0.0:
        angular = axis * (2.0 * vd.atan2(sine, turn[0]) / (sine * dt))
    return quaternion_matrix(first), origin, (finish - origin) / dt, angular


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def shape_motion(
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    shape_bodies: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read],
    shape_rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    motion: vd.TensorView[REAL, (vd.dyn, POSE_FIELDS), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's motion over the step (`deformable_contact.POSE_*`, `motion_between`)."""
    c = gid[0]
    if c < count:
        s = shape_rows[c]
        b = shape_bodies[s]
        start = starts[c]
        end = start
        if b >= 0:
            end = body_pose(q, link, link_poses, b)
        rotation, origin, linear, angular = motion_between(
            start, end, geometry[s], settings[SET_FRAME_STEP]
        )
        for row in vd.static(range(3)):
            for col in vd.static(range(3)):
                motion[c, 3 * row + col] = rotation[row, col]
        for k in vd.static(range(3)):
            motion[c, 9 + k] = origin[k]
            motion[c, 12 + k] = linear[k]
            motion[c, 15 + k] = angular[k]


@vd.func
def taken_momentum(row):
    """The momentum a responding row (`deformable_contact.BODY_*`) took over the step, about its center: its
    inertia times its turn, then its mass times its push. A link takes it rather than its colliders' impulses: a
    solve stopped short of converging reports near-rigid cones' impulses far past what moved the body."""
    i = row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6]
    turned = row[BODY_TURNED : BODY_TURNED + 3]
    torque = turned * 0.0
    if i[0] + i[1] + i[2] > 0.0:
        inverse = vd.Matrix(
            [[i[0], i[3], i[4]], [i[3], i[1], i[5]], [i[4], i[5], i[2]]]
        )
        torque = symmetric_inverse(inverse) @ turned
    return vd.Vector(
        [torque, row[BODY_PUSHED : BODY_PUSHED + 3] / row[BODY_INVERSE_MASS]]
    )


@vd.func
def responding_row(start, end, props, tree, dt):
    """A body's responding row (`deformable_contact.BODY_*`) over a step from its pose (w, x, y, z, origin) `start`
    to `end`: its inverse mass and world inverse inertia from its inertia row `props` (mass, center, packed
    inertia), none for a particle's (`tree` `PARTICLE`), its center of mass at the start and the center's constant
    velocity. A link
    responds with its own inertia, the least its tree can give it, so a stiff deformable's impulses never exceed
    what would stop the link, which the next step's wrench then applies to the whole tree."""
    rotation = quaternion_matrix(start[0:4])
    center = start[4:7] + rotation @ props[1:4]
    finish = end[4:7] + quaternion_matrix(end[0:4]) @ props[1:4]
    inverse = rotation * 0.0
    if tree != PARTICLE:
        local = vd.Matrix(
            [
                [props[4], props[7], props[8]],
                [props[7], props[5], props[9]],
                [props[8], props[9], props[6]],
            ]
        )
        inverse = symmetric_inverse(congruent(rotation, local))
    return vd.Vector(
        [
            1.0 / props[0],
            inverse[0, 0],
            inverse[1, 1],
            inverse[2, 2],
            inverse[0, 1],
            inverse[0, 2],
            inverse[1, 2],
            center,
            (finish - center) / dt,
            center * 0.0,
            center * 0.0,
        ]
    )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def load_bodies(
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.read],
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    inertia: vd.TensorView[REAL, (vd.dyn, 10), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    groups: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each coupled body's responding row (`deformable_contact.BODY_*`) at the step's start (`responding_row`), a
    link proxy's to where the step sensed its link."""
    g = gid[0]
    if g < count:
        b = groups[g]
        bodies[g] = responding_row(
            starts[members[offsets[g]]],
            body_pose(q, link, link_poses, b),
            inertia[b],
            link[b, 0],
            settings[SET_FRAME_STEP],
        )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def apply_reactions(
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    motion: vd.TensorView[REAL, (vd.dyn, POSE_FIELDS), vd.read],
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read],
    shape_rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    inertia: vd.TensorView[REAL, (vd.dyn, 10), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    groups: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read_write],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write],
    rest: vd.TensorView[REAL, (vd.dyn,), vd.read_write],
    asleep: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A free body takes the pose its first collider ends the deformables' step at and the change of velocity its
    responding row took up, and wakes while it took any; a link proxy is `apply_link_reactions`'."""
    g = gid[0]
    if g < count:
        b = groups[g]
        pose = q[b]
        props = inertia[b]
        tree = link[b, 0]
        if tree < 0:
            row = bodies[g]
            c = members[offsets[g]]
            shape = geometry[shape_rows[c]]
            m = motion[c]
            frame = vd.Matrix(
                [[m[0], m[1], m[2]], [m[3], m[4], m[5]], [m[6], m[7], m[8]]]
            )
            turned = pose[0:4]
            if tree != PARTICLE:
                local = vd.Vector([shape[6], -shape[7], -shape[8], -shape[9]])
                turned = quaternion_product(matrix_quaternion(frame), local)
                turned = turned / vd.sqrt(vd.dot(turned, turned))
                if vd.dot(turned, pose[0:4]) < 0.0:
                    turned = -turned
            rotation = quaternion_matrix(turned)
            origin = m[9:12] - rotation @ shape[3:6]
            arm = quaternion_matrix(pose[0:4]) @ props[1:4]
            velocity = v[b]
            spin = velocity[0:3] + row[BODY_TURNED : BODY_TURNED + 3]
            linear = (
                velocity[3:6]
                + vd.cross(velocity[0:3], arm)
                + row[BODY_PUSHED : BODY_PUSHED + 3]
            )
            linear = linear - vd.cross(spin, rotation @ props[1:4])
            new_pose = vd.Vector([turned, origin])
            change = vd.Vector([spin, linear])
            for k in vd.static(range(7)):
                vd.scatter(q, (b, k), new_pose[k])
            for k in vd.static(range(6)):
                vd.scatter(v, (b, k), change[k])
            pushed = row[BODY_PUSHED : BODY_PUSHED + 3]
            if vd.dot(pushed, pushed) > 0.0:
                vd.scatter(rest, (b,), REAL(0.0))
                vd.scatter(asleep, (b,), vd.i32(0))


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def apply_link_reactions(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    groups: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    link_wrench: vd.TensorView[REAL, (vd.dyn, vd.dyn, 6), vd.read_write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """A link proxy's link takes the momentum its responding row took over the step (`taken_momentum`), about its
    center of mass, as its wrench over the next step in the articulation rows, since its joints share it."""
    g = gid[0]
    if g < count:
        b = groups[g]
        tree = link[b, 0]
        if tree >= 0:
            total = taken_momentum(bodies[g]) / settings[SET_FRAME_STEP]
            for k in vd.static(range(6)):
                vd.scatter(link_wrench, (tree, link[b, 1], k), total[k])


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def load_articulations(
    topology: Topology,
    dynamics: Dynamics,
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    frame_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read_write],
    systems: vd.u32,
    row_start: vd.u32,
    row_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each articulation system's tables (`continuum_contact.SystemSolve`) for its row among this launch's
    `row_count` from `row_start`: its dofs, its inertia `A` and `L^-1` as the rigid step's last substep factored
    them, and per frame the Jacobian to its spin and the push of its center from the dofs' motion columns, which
    are about the tree root's origin."""
    y = gid[0]
    if y < systems:
        w = rows[y]
        if w >= vd.i32(row_start) and w < vd.i32(row_start + row_count):
            t = tree_row(w)
            unused_links, n, unused_configs, unused_loops, unused_contacts = (
                row_sizes(topology, t)
            )
            dofs[y] = n
            for e in range(n * (n + 1) // 2):
                vd.scatter(mass, (y, e), dynamics.mass[w, e])
                vd.scatter(inverse, (y, e), dynamics.inverse[w, e])
            dof_link, dof_end = dof_paths(topology, t, n)
            for m in range(offsets[y], offsets[y + 1]):
                f = members[m]
                link = frame_links[f]
                root = topology.joints[t, link][4]
                row = bodies[f]
                arm = row[BODY_CENTER : BODY_CENTER + 3] - vd.Vector(
                    [
                        dynamics.poses[w, root, 9],
                        dynamics.poses[w, root, 10],
                        dynamics.poses[w, root, 11],
                    ]
                )
                for e in vd.static(range(DOF_CAP)):
                    if e < n:
                        angular = arm * 0.0
                        linear = arm * 0.0
                        if moves(dof_link, dof_end, e, link):
                            angular = vd.Vector(
                                [
                                    dynamics.columns[w, e, 0],
                                    dynamics.columns[w, e, 1],
                                    dynamics.columns[w, e, 2],
                                ]
                            )
                            linear = vd.Vector(
                                [
                                    dynamics.columns[w, e, 3],
                                    dynamics.columns[w, e, 4],
                                    dynamics.columns[w, e, 5],
                                ]
                            ) + vd.cross(angular, arm)
                        for k in vd.static(range(3)):
                            vd.scatter(jacobian, (f, k, e), angular[k])
                            vd.scatter(jacobian, (f, 3 + k, e), linear[k])


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def take_articulations(
    topology: Topology,
    state: TreeState,
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    rows: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    systems: vd.u32,
    row_start: vd.u32,
    row_count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each articulation's row of this launch takes the change of velocity its system took over the deformables'
    step, and its configuration the displacement that moved its colliders, by the rigid step's integration, so the
    next step starts where the deformables left its colliders."""
    y = gid[0]
    if y < systems:
        w = rows[y]
        if w >= vd.i32(row_start) and w < vd.i32(row_start + row_count):
            t = tree_row(w)
            links, dofs, unused_configs, unused_loops, unused_contacts = (
                row_sizes(topology, t)
            )
            for e in range(dofs):
                vd.scatter(state.v, (w, e), state.v[w, e] + taken[y, e])
            for link in range(links):
                joint = topology.joints[t, link]
                kind = joint[1]
                d = joint[2]
                c = joint[3]
                if kind == REVOLUTE or kind == PRISMATIC:
                    vd.scatter(state.q, (w, c), state.q[w, c] + moved[y, d])
                elif kind == BALL or kind == FREE:
                    rotation = vd.Vector(
                        [
                            state.q[w, c],
                            state.q[w, c + 1],
                            state.q[w, c + 2],
                            state.q[w, c + 3],
                        ]
                    )
                    spin = vd.Vector(
                        [
                            REAL(0.0),
                            moved[y, d],
                            moved[y, d + 1],
                            moved[y, d + 2],
                        ]
                    )
                    turned = rotation + 0.5 * quaternion_product(spin, rotation)
                    turned = turned / vd.norm(turned)
                    for k in vd.static(range(4)):
                        vd.scatter(state.q, (w, c + k), turned[k])
                    if kind == FREE:
                        for k in vd.static(range(3)):
                            vd.scatter(
                                state.q,
                                (w, c + 4 + k),
                                state.q[w, c + 4 + k] + moved[y, d + 3 + k],
                            )


class PoolCoupling:
    """`deformables` in world `world` of `scene`, coupled with the scene's `shapes`, which are their colliders in
    order, by staggered exchange (module docstring). It owns the contact step of the scene's rigid side, the poses
    and velocities of the free bodies its shapes are on, and their links' trees' velocity changes or, for
    deformables that take no articulation, the links' wrenches; `solver` is the deformables' world."""

    def __init__(
        self,
        scene: Scene,
        shapes: Sequence[Handle],
        deformables: Deformables,
        *,
        world: int = 0,
        substeps: int = 1,
    ) -> None:
        if not shapes:
            raise ValueError("a coupling has at least one shape")
        if any(scene.shapes.world(shape) != world for shape in shapes):
            raise ValueError(f"every coupled shape is in world {world}")
        self.scene = scene
        self.shapes = tuple(shapes)
        self.substeps = int(substeps)
        meshes = [shape_collider(scene, shape) for shape in self.shapes]
        friction = [
            scene.shape_material(shape).friction for shape in self.shapes
        ]
        bodies = [scene.shape_body(shape) for shape in self.shapes]
        self._bodies = list(
            dict.fromkeys(body for body in bodies if body is not None)
        )
        members = [
            [c for c, body in enumerate(bodies) if body == group]
            for group in self._bodies
        ]
        trees = scene.articulations
        self.jointed = deformables.solves_articulations and trees is not None
        links = self._frame_links()
        articulations = []
        if self.jointed:
            rows = dict.fromkeys(int(tree) for tree, _ in links if tree >= 0)
            articulations = [
                [f for f, (tree, _) in enumerate(links) if tree == row]
                for row in rows
            ]
        self._articulations = articulations
        dofs = trees.layout.sizes["dofs"] if trees is not None else 0
        self.solver = deformables.world(
            scene.real, meshes, friction, members, articulations, dofs
        )
        self._link_table = None
        self._tree_table = None
        self.rigid = ContactStep.for_scene(scene, self.substeps)
        self.starts = vd.storage.zeros(
            dtype=scene.real, shape=(len(self.shapes), START_FIELDS)
        )
        self._offsets = vd.storage.from_numpy(
            np.cumsum([0] + [len(m) for m in members]).astype(np.int32)
        )
        self._members = vd.storage.from_numpy(
            np.array(sum(members, []) or [0], dtype=np.int32)
        )
        self._shape_rows = np.full(len(self.shapes), -1, dtype=np.int32)
        self._group_rows = np.full(
            max(len(self._bodies), 1), -1, dtype=np.int32
        )
        self._shape_table = None
        self._group_table = None
        trees = scene.articulations
        real = scene.real
        rows, links = (
            (trees.layout.worlds, trees.layout.sizes["links"])
            if trees is not None
            else (1, 1)
        )
        self._link_wrench = (
            trees.control.wrench
            if trees is not None
            else vd.storage.zeros(dtype=real, shape=(1, 1, 6))
        )
        # The articulations' link poses sensed before and after the rigid step; with no IMUs or rays sensing
        # keeps no state.
        self._sensors = Sensors(
            link_poses=vd.storage.zeros(dtype=real, shape=(rows, links, 7)),
            link_velocities=vd.storage.zeros(
                dtype=real, shape=(rows, links, 6)
            ),
            contact_forces=vd.storage.zeros(dtype=real, shape=(rows, links, 3)),
            imu=vd.storage.zeros(dtype=real, shape=(rows, 1, 6)),
            imu_velocity=vd.storage.zeros(dtype=real, shape=(rows, 1, 3)),
            heights=vd.storage.zeros(dtype=real, shape=(rows, 1)),
        )
        frames = np.zeros((1, 7))
        frames[:, 3] = 1.0
        self._sensor_layout = SensorLayout(
            imu_links=vd.storage.zeros(dtype=vd.i32, shape=(1,)),
            imu_frames=vd.storage.from_numpy(frames.astype(numpy_dtype(real))),
            ray_link=vd.storage.zeros(dtype=vd.i32, shape=(1,)),
            rays=vd.storage.zeros(dtype=real, shape=(1, 3)),
        )
        self.dt = 0.0

    def _sense_links(self) -> None:
        trees = self.scene.articulations
        if trees is None:
            return
        for start, count, cooked in self.rigid.launches:
            sense(
                trees.topology,
                trees.parameters,
                trees.terrain,
                trees.state,
                trees.rows,
                self._sensor_layout,
                self._sensors,
                self.scene.settings,
                count,
                start,
                grid=(count, 1, 1),
                specializations=cooked,
            )

    def _frame_links(self) -> np.ndarray:
        """Per coupled body its (articulation row, link), -1 rows for a free body's."""
        table = self.scene.bodies.storages["link"].to_numpy()
        rows = [self.scene.bodies.row(body) for body in self._bodies]
        return np.array(
            [table[row] for row in rows] or np.zeros((0, 2)), dtype=np.int32
        ).reshape(-1, 2)

    def _row_tables(
        self,
    ) -> tuple[vd.storage.TensorStorage, vd.storage.TensorStorage]:
        shape_rows = np.array(
            [self.scene.shapes.row(shape) for shape in self.shapes],
            dtype=np.int32,
        )
        group_rows = np.array(
            [self.scene.bodies.row(body) for body in self._bodies] or [0],
            dtype=np.int32,
        )
        if self._shape_table is None or not np.array_equal(
            shape_rows, self._shape_rows
        ):
            self._shape_rows = shape_rows
            self._shape_table = vd.storage.from_numpy(shape_rows)
        if self._group_table is None or not np.array_equal(
            group_rows, self._group_rows
        ):
            self._group_rows = group_rows
            self._group_table = vd.storage.from_numpy(group_rows)
            if self.jointed:
                links = self._frame_links()
                self._link_table = vd.storage.from_numpy(
                    np.ascontiguousarray(links[:, 1])
                )
                trees = [
                    links[frames[0], 0] for frames in self._articulations
                ] or [0]
                self._tree_table = vd.storage.from_numpy(
                    np.array(trees, dtype=np.int32)
                )
        return self._shape_table, self._group_table

    def step(self, dt: float) -> None:
        scene = self.scene
        if dt != self.dt:
            scene.write_settings(dt, self.substeps)
            self.dt = dt
        shape_rows, group_rows = self._row_tables()
        count = len(self.shapes)
        grid = (-(-count // COUPLING_LANES), 1, 1)
        bodies = scene.bodies.storages
        shape_bodies = scene.shapes.storages["body"]
        specializations = {REAL: scene.real}
        link_poses = self._sensors.link_poses
        self._sense_links()
        capture_starts(
            bodies["q"],
            bodies["link"],
            link_poses,
            shape_bodies,
            shape_rows,
            self.starts,
            np.uint32(count),
            grid=grid,
            specializations=specializations,
        )
        self.rigid(*scene.step_arguments())
        self._sense_links()
        shape_motion(
            bodies["q"],
            bodies["link"],
            link_poses,
            shape_bodies,
            scene.shapes.storages["geometry"],
            shape_rows,
            self.starts,
            scene.settings,
            self.solver.colliders.motion,
            np.uint32(count),
            grid=grid,
            specializations=specializations,
        )
        groups = len(self._bodies)
        group_grid = (-(-groups // COUPLING_LANES), 1, 1)
        if groups:
            load_bodies(
                self.starts,
                bodies["q"],
                bodies["inertia"],
                bodies["link"],
                link_poses,
                group_rows,
                self._offsets,
                self._members,
                scene.settings,
                self.solver.bodies,
                np.uint32(groups),
                grid=group_grid,
                specializations=specializations,
            )
        systems = np.uint32(len(self._articulations))
        system_grid = (
            max(-(-len(self._articulations) // COUPLING_LANES), 1),
            1,
            1,
        )
        if systems:
            trees = scene.articulations
            system = self.solver.system_solve
            for start, rows, cooked in self.rigid.launches:
                load_articulations(
                    trees.topology,
                    trees.dynamics,
                    self.solver.bodies,
                    self._link_table,
                    self._tree_table,
                    system.offsets,
                    system.members,
                    system.dofs,
                    system.mass,
                    system.inverse,
                    system.jacobian,
                    systems,
                    np.uint32(start),
                    np.uint32(rows),
                    grid=system_grid,
                    specializations=tree_specializations(
                        cooked, LOAD_SPECIALIZATIONS
                    ),
                )
        self.solver.step(dt)
        if systems:
            trees = scene.articulations
            system = self.solver.system_solve
            for start, rows, cooked in self.rigid.launches:
                take_articulations(
                    trees.topology,
                    trees.state,
                    system.taken,
                    system.moved,
                    self._tree_table,
                    systems,
                    np.uint32(start),
                    np.uint32(rows),
                    grid=system_grid,
                    specializations=tree_specializations(
                        cooked, TAKE_SPECIALIZATIONS
                    ),
                )
        if groups:
            apply_reactions(
                self.solver.reactions,
                self.solver.bodies,
                self.solver.colliders.motion,
                scene.shapes.storages["geometry"],
                shape_rows,
                bodies["inertia"],
                bodies["link"],
                group_rows,
                self._offsets,
                self._members,
                scene.settings,
                bodies["q"],
                bodies["v"],
                bodies["rest"],
                bodies["asleep"],
                np.uint32(groups),
                grid=group_grid,
                specializations=specializations,
            )
            if scene.articulations is not None and not self.jointed:
                apply_link_reactions(
                    self.solver.bodies,
                    bodies["link"],
                    group_rows,
                    scene.settings,
                    self._link_wrench,
                    np.uint32(groups),
                    grid=group_grid,
                    specializations=specializations,
                )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def capture_links(
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    shape_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.write],
    world: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's link pose where the last step ended, which the next step starts from."""
    c = gid[0]
    if c < count:
        starts[c] = link_pose(link_poses[world, shape_links[c]])


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def link_motion(
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    shape_links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read],
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    motion: vd.TensorView[REAL, (vd.dyn, POSE_FIELDS), vd.write],
    world: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's motion over the step from its link's pose at the step's start to where the step sensed it
    (`motion_between`)."""
    c = gid[0]
    if c < count:
        end = link_pose(link_poses[world, shape_links[c]])
        rotation, origin, linear, angular = motion_between(
            starts[c], end, geometry[c], settings[SET_FRAME_STEP]
        )
        for row in vd.static(range(3)):
            for col in vd.static(range(3)):
                motion[c, 3 * row + col] = rotation[row, col]
        for k in vd.static(range(3)):
            motion[c, 9 + k] = origin[k]
            motion[c, 12 + k] = linear[k]
            motion[c, 15 + k] = angular[k]


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def load_links(
    starts: vd.TensorView[REAL, (vd.dyn, START_FIELDS), vd.read],
    link_poses: vd.TensorView[REAL, (vd.dyn, vd.dyn, 7), vd.read],
    inertia: vd.TensorView[REAL, (vd.dyn, vd.dyn, 10), vd.read],
    links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.write],
    world: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each coupled link's responding row (`responding_row`) from its pose at the step's start to where the step
    sensed it."""
    g = gid[0]
    if g < count:
        link = links[g]
        bodies[g] = responding_row(
            starts[members[offsets[g]]],
            link_pose(link_poses[world, link]),
            inertia[world, link],
            0,
            settings[SET_FRAME_STEP],
        )


@vd.kernel(workgroup_size=(COUPLING_LANES, 1, 1))
def apply_link_wrenches(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    links: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    wrench: vd.TensorView[REAL, (vd.dyn, vd.dyn, 6), vd.read_write],
    world: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each coupled link's momentum its responding row took over the step (`taken_momentum`), about its center of
    mass, as its wrench over the next step."""
    g = gid[0]
    if g < count:
        link = links[g]
        total = taken_momentum(bodies[g]) / settings[SET_FRAME_STEP]
        for k in vd.static(range(6)):
            vd.scatter(wrench, (world, link, k), total[k])


class ModelCoupling:
    """`deformables` coupled with world `world` of a cooked `model` stepped by `step`, the template's shapes
    `shapes` their colliders in order. The shapes are on articulation links: the world's tree responds within the
    deformables' step and its velocities take the change, or, for deformables that take no articulation
    (`solves_articulations`), each link responds with its own inertia and the coupling owns those links' rows of
    the world's `control.wrench` (module docstring). A step starts from the link poses the last step ended at, so
    after writing the world's state the caller calls `refresh`; `solver` is the deformables' world."""

    def __init__(
        self,
        model: Model,
        step: Step,
        shapes: Sequence[int],
        deformables: Deformables,
        *,
        world: int = 0,
    ) -> None:
        if not shapes:
            raise ValueError("a coupling has at least one shape")
        if not 0 <= world < model.worlds:
            raise ValueError(f"the model has no world {world}")
        template = model.template
        self.model = model
        self.rigid = step
        self.world = int(world)
        self.shapes = tuple(int(index) for index in shapes)
        meshes = [template_collider(template, index) for index in self.shapes]
        friction = [
            template.materials[template.shapes[index].material].friction
            for index in self.shapes
        ]
        shape_links = [template.shapes[index].link for index in self.shapes]
        links = list(dict.fromkeys(shape_links))
        members = [
            [c for c, link in enumerate(shape_links) if link == group]
            for group in links
        ]
        self.jointed = deformables.solves_articulations
        articulations = [list(range(len(links)))] if self.jointed else []
        self.solver = deformables.world(
            model.real,
            meshes,
            friction,
            members,
            articulations,
            template.dof_count,
        )
        self._rows = vd.storage.from_numpy(
            np.array([self.world], dtype=np.int32)
        )
        # The world's links sensed again once its tree took the deformables' change; the model's own sensors keep
        # what its step sensed.
        self._sensors = Sensors(
            **{
                name: vd.storage.from_numpy(np.zeros_like(storage.to_numpy()))
                for name, storage in vars(model.sensors).items()
            }
        )
        geometry = np.zeros((len(self.shapes), 10))
        for c, index in enumerate(self.shapes):
            shape = template.shapes[index]
            size = np.asarray(shape.size, dtype=np.float64)
            geometry[c, 0 : size.size] = size
            geometry[c, 3:6] = shape.position
            geometry[c, 6:10] = shape.rotation
        dtype = model.dtype
        self._shape_links = vd.storage.from_numpy(
            np.array(shape_links, dtype=np.int32)
        )
        self._geometry = vd.storage.from_numpy(geometry.astype(dtype))
        self._links = vd.storage.from_numpy(np.array(links, dtype=np.int32))
        self._offsets = vd.storage.from_numpy(
            np.cumsum([0] + [len(m) for m in members]).astype(np.int32)
        )
        self._members = vd.storage.from_numpy(
            np.array(sum(members, []), dtype=np.int32)
        )
        self._groups = len(links)
        self.starts = vd.storage.zeros(
            dtype=model.real, shape=(len(self.shapes), START_FIELDS)
        )
        self.dt = 0.0
        self.refresh()

    def refresh(self) -> None:
        """The colliders' start poses from the world's current state, by the host's forward kinematics."""
        template = self.model.template
        q = self.model.state.q.to_numpy()[
            self.world, : template.config_count
        ].astype(np.float64)
        kinematics = forward_kinematics(template, q)
        starts = np.zeros((len(self.shapes), START_FIELDS))
        for c, index in enumerate(self.shapes):
            link = template.shapes[index].link
            starts[c, 0:4] = matrix_to_quaternion(kinematics.rotations[link])
            starts[c, 4:7] = kinematics.positions[link]
        self.starts.copy_from_numpy(starts.astype(self.model.dtype))

    def step(self, dt: float) -> None:
        model = self.model
        if dt != self.dt:
            model.write_settings(dt, self.rigid.substeps)
            self.dt = dt
        count = np.uint32(len(self.shapes))
        grid = (-(-len(self.shapes) // COUPLING_LANES), 1, 1)
        world = np.uint32(self.world)
        specializations = {REAL: model.real}
        self.rigid(*model.arguments())
        link_motion(
            model.sensors.link_poses,
            self._shape_links,
            self._geometry,
            self.starts,
            model.settings,
            self.solver.colliders.motion,
            world,
            count,
            grid=grid,
            specializations=specializations,
        )
        groups = np.uint32(self._groups)
        group_grid = (-(-self._groups // COUPLING_LANES), 1, 1)
        load_links(
            self.starts,
            model.sensors.link_poses,
            model.parameters.inertia,
            self._links,
            self._offsets,
            self._members,
            model.settings,
            self.solver.bodies,
            world,
            groups,
            grid=group_grid,
            specializations=specializations,
        )
        if self.jointed:
            self._solve_articulation(dt)
        else:
            self.solver.step(dt)
            apply_link_wrenches(
                self.solver.bodies,
                self._links,
                model.settings,
                model.control.wrench,
                world,
                groups,
                grid=group_grid,
                specializations=specializations,
            )
        capture_links(
            self._sensors.link_poses
            if self.jointed
            else model.sensors.link_poses,
            self._shape_links,
            self.starts,
            world,
            count,
            grid=grid,
            specializations=specializations,
        )

    def _solve_articulation(self, dt: float) -> None:
        """The deformables' step with the world's tree responding, and the tree's velocities and configuration
        taking its change, sensed again for the next step's start."""
        model = self.model
        cooked = self.rigid.cooked
        system = self.solver.system_solve
        one = np.uint32(1)
        world = np.uint32(self.world)
        load_articulations(
            model.topology,
            model.dynamics,
            self.solver.bodies,
            self._links,
            self._rows,
            system.offsets,
            system.members,
            system.dofs,
            system.mass,
            system.inverse,
            system.jacobian,
            one,
            world,
            one,
            grid=(1, 1, 1),
            specializations=tree_specializations(cooked, LOAD_SPECIALIZATIONS),
        )
        self.solver.step(dt)
        take_articulations(
            model.topology,
            model.state,
            system.taken,
            system.moved,
            self._rows,
            one,
            world,
            one,
            grid=(1, 1, 1),
            specializations=tree_specializations(cooked, TAKE_SPECIALIZATIONS),
        )
        sense(
            model.topology,
            model.parameters,
            model.terrain,
            model.state,
            model.rows,
            model.layout,
            self._sensors,
            model.settings,
            one,
            world,
            grid=(1, 1, 1),
            specializations=self.rigid.cooked,
        )
