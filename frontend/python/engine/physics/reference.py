"""Host reference of the step's dynamics in numpy, f64: the cooker assembles loops with it, and tests check the
kernels against it.

Spatial vectors are (angular, linear) along world axes, about the root of each link's tree at its current position:
a twist's linear part is the velocity of the material point at that root, a wrench's angular part the moment about it.
A column of the motion subspace, `s_d`, is the twist of the link moved by a unit rate of velocity coordinate `d`.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .template import JOINT_DOF, JointType, LoopKind, WorldTemplate


def quaternion_matrix(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )


def quaternion_product(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def matrix_quaternion(m: np.ndarray) -> np.ndarray:
    trace = np.trace(m)
    if trace > 0.0:
        s = 2.0 * np.sqrt(trace + 1.0)
        q = np.array(
            [
                0.25 * s,
                (m[2, 1] - m[1, 2]) / s,
                (m[0, 2] - m[2, 0]) / s,
                (m[1, 0] - m[0, 1]) / s,
            ]
        )
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = np.array(
            [
                (m[2, 1] - m[1, 2]) / s,
                0.25 * s,
                (m[0, 1] + m[1, 0]) / s,
                (m[0, 2] + m[2, 0]) / s,
            ]
        )
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = np.array(
            [
                (m[0, 2] - m[2, 0]) / s,
                (m[0, 1] + m[1, 0]) / s,
                0.25 * s,
                (m[1, 2] + m[2, 1]) / s,
            ]
        )
    else:
        s = 2.0 * np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = np.array(
            [
                (m[1, 0] - m[0, 1]) / s,
                (m[0, 2] + m[2, 0]) / s,
                (m[1, 2] + m[2, 1]) / s,
                0.25 * s,
            ]
        )
    return q if q[0] >= 0.0 else -q


def axis_angle_matrix(axis: np.ndarray, angle: float) -> np.ndarray:
    x, y, z = axis
    c, s = np.cos(angle), np.sin(angle)
    t = 1.0 - c
    return np.array(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


def motion_cross(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.concatenate(
        [
            np.cross(a[:3], b[:3]),
            np.cross(a[:3], b[3:]) + np.cross(a[3:], b[:3]),
        ]
    )


def force_cross(a: np.ndarray, f: np.ndarray) -> np.ndarray:
    return np.concatenate(
        [
            np.cross(a[:3], f[:3]) + np.cross(a[3:], f[3:]),
            np.cross(a[:3], f[3:]),
        ]
    )


@dataclass
class Kinematics:
    rotations: np.ndarray  # (L, 3, 3) world from link
    positions: np.ndarray  # (L, 3) link origins in the world
    roots: np.ndarray  # (L,) each link's tree root
    columns: np.ndarray  # (D, 6) about the dof's tree root
    dof_links: np.ndarray  # (D,) the link each dof moves


def forward_kinematics(template: WorldTemplate, q: np.ndarray) -> Kinematics:
    links = template.links
    count = len(links)
    rotations = np.zeros((count, 3, 3))
    positions = np.zeros((count, 3))
    roots = template.topology()["joints"][:, 4]
    dofs = template.dof_starts
    configs = template.config_starts
    columns = np.zeros((template.dof_count, 6))
    dof_links = np.zeros(template.dof_count, dtype=np.int32)
    for index, link in enumerate(links):
        if link.parent >= 0:
            parent_rotation, parent_position = (
                rotations[link.parent],
                positions[link.parent],
            )
        else:
            parent_rotation, parent_position = np.eye(3), np.zeros(3)
        rest = parent_rotation @ quaternion_matrix(link.rest_rotation)
        origin = parent_position + parent_rotation @ link.rest_position
        c = configs[index]
        motion = np.eye(3)
        offset = np.zeros(3)
        if link.joint is JointType.REVOLUTE:
            motion = axis_angle_matrix(link.axis, q[c])
        elif link.joint is JointType.PRISMATIC:
            offset = q[c] * link.axis
        elif link.joint is JointType.BALL:
            motion = quaternion_matrix(q[c : c + 4])
        elif link.joint is JointType.FREE:
            motion = quaternion_matrix(q[c : c + 4])
            offset = q[c + 4 : c + 7]
        rotations[index] = rest @ motion
        positions[index] = origin + rest @ offset
        reference = (
            positions[roots[index]] if link.parent >= 0 else positions[index]
        )
        arm = positions[index] - reference
        d = dofs[index]
        if link.joint is JointType.REVOLUTE:
            axis = rest @ link.axis
            columns[d] = np.concatenate([axis, np.cross(arm, axis)])
        elif link.joint is JointType.PRISMATIC:
            columns[d] = np.concatenate([np.zeros(3), rest @ link.axis])
        elif link.joint in (JointType.BALL, JointType.FREE):
            for k in range(3):
                axis = rest[:, k]
                columns[d + k] = np.concatenate([axis, np.cross(arm, axis)])
            if link.joint is JointType.FREE:
                for k in range(3):
                    columns[d + 3 + k, 3 + k] = 1.0
        for k in range(JOINT_DOF[link.joint]):
            dof_links[d + k] = index
    return Kinematics(rotations, positions, roots, columns, dof_links)


def link_twists(
    template: WorldTemplate, kinematics: Kinematics, v: np.ndarray
) -> np.ndarray:
    twists = np.zeros((template.link_count, 6))
    dofs = template.dof_starts
    for index, link in enumerate(template.links):
        twist = twists[link.parent].copy() if link.parent >= 0 else np.zeros(6)
        d = dofs[index]
        for k in range(JOINT_DOF[link.joint]):
            twist += kinematics.columns[d + k] * v[d + k]
        twists[index] = twist
    return twists


def spatial_inertia(
    mass: float, center: np.ndarray, rotational: np.ndarray
) -> np.ndarray:
    """About the reference point, `center` relative to it, `rotational` about the center along world axes."""
    skew = np.array(
        [
            [0, -center[2], center[1]],
            [center[2], 0, -center[0]],
            [-center[1], center[0], 0],
        ]
    )
    result = np.zeros((6, 6))
    result[:3, :3] = rotational + mass * (
        np.dot(center, center) * np.eye(3) - np.outer(center, center)
    )
    result[:3, 3:] = mass * skew
    result[3:, :3] = -mass * skew
    result[3:, 3:] = mass * np.eye(3)
    return result


def link_inertias(
    template: WorldTemplate, kinematics: Kinematics
) -> np.ndarray:
    result = np.zeros((template.link_count, 6, 6))
    for index, link in enumerate(template.links):
        rotation = kinematics.rotations[index]
        reference = kinematics.positions[kinematics.roots[index]]
        center = (
            kinematics.positions[index] + rotation @ link.center - reference
        )
        result[index] = spatial_inertia(
            link.mass, center, rotation @ link.inertia @ rotation.T
        )
    return result


def mass_matrix(template: WorldTemplate, kinematics: Kinematics) -> np.ndarray:
    inertias = link_inertias(template, kinematics)
    composite = inertias.copy()
    for index in range(template.link_count - 1, -1, -1):
        parent = template.links[index].parent
        if parent >= 0:
            composite[parent] += composite[index]
    dofs = template.dof_count
    mass = np.zeros((dofs, dofs))
    starts = template.dof_starts
    for d in range(dofs):
        link = kinematics.dof_links[d]
        force = composite[link] @ kinematics.columns[d]
        ancestor = link
        while ancestor >= 0:
            start = starts[ancestor]
            for e in range(
                start, start + JOINT_DOF[template.links[ancestor].joint]
            ):
                mass[d, e] = mass[e, d] = kinematics.columns[e] @ force
            ancestor = template.links[ancestor].parent
    return mass


def bias_force(
    template: WorldTemplate,
    kinematics: Kinematics,
    v: np.ndarray,
    gravity: np.ndarray,
) -> np.ndarray:
    """Gravity, Coriolis and gyroscopic terms: the joint forces holding the velocity's rates at zero."""
    twists = link_twists(template, kinematics, v)
    inertias = link_inertias(template, kinematics)
    starts = template.dof_starts
    configs = template.config_starts
    count = template.link_count
    accelerations = np.zeros((count, 6))
    forces = np.zeros((count, 6))
    for index, link in enumerate(template.links):
        parent_twist = twists[link.parent] if link.parent >= 0 else np.zeros(6)
        parent_acceleration = (
            accelerations[link.parent]
            if link.parent >= 0
            else np.concatenate([np.zeros(3), -gravity])
        )
        joint_twist = twists[index] - parent_twist
        acceleration = parent_acceleration + motion_cross(
            parent_twist, joint_twist
        )
        if link.joint is JointType.FREE:
            d = starts[index]
            acceleration[3:] += np.cross(v[d + 3 : d + 6], v[d : d + 3])
        accelerations[index] = acceleration
        forces[index] = inertias[index] @ acceleration + force_cross(
            twists[index], inertias[index] @ twists[index]
        )
    del configs
    for index in range(count - 1, -1, -1):
        parent = template.links[index].parent
        if parent >= 0:
            forces[parent] += forces[index]
    bias = np.zeros(template.dof_count)
    for d in range(template.dof_count):
        bias[d] = kinematics.columns[d] @ forces[kinematics.dof_links[d]]
    return bias


def point_jacobian(
    template: WorldTemplate,
    kinematics: Kinematics,
    link: int,
    point: np.ndarray,
) -> np.ndarray:
    """(6, D): the angular velocity of `link` and the velocity of world point `point` moving with it."""
    jacobian = np.zeros((6, template.dof_count))
    arm = point - kinematics.positions[kinematics.roots[link]]
    starts = template.dof_starts
    ancestor = link
    while ancestor >= 0:
        start = starts[ancestor]
        for d in range(
            start, start + JOINT_DOF[template.links[ancestor].joint]
        ):
            column = kinematics.columns[d]
            jacobian[:3, d] = column[:3]
            jacobian[3:, d] = column[3:] + np.cross(column[:3], arm)
        ancestor = template.links[ancestor].parent
    return jacobian


def integrate(
    template: WorldTemplate, q: np.ndarray, v: np.ndarray, h: float
) -> np.ndarray:
    result = q.copy()
    dofs = template.dof_starts
    configs = template.config_starts
    for index, link in enumerate(template.links):
        d, c = dofs[index], configs[index]
        if link.joint in (JointType.REVOLUTE, JointType.PRISMATIC):
            result[c] += h * v[d]
        elif link.joint in (JointType.BALL, JointType.FREE):
            spin = np.concatenate([[0.0], v[d : d + 3]])
            turned = q[c : c + 4] + 0.5 * h * quaternion_product(
                spin, q[c : c + 4]
            )
            result[c : c + 4] = turned / np.linalg.norm(turned)
            if link.joint is JointType.FREE:
                result[c + 4 : c + 7] += h * v[d + 3 : d + 6]
    return result


def kinetic_energy(
    template: WorldTemplate, q: np.ndarray, v: np.ndarray
) -> float:
    return 0.5 * v @ mass_matrix(template, forward_kinematics(template, q)) @ v


def potential_energy(
    template: WorldTemplate, q: np.ndarray, gravity: np.ndarray
) -> float:
    kinematics = forward_kinematics(template, q)
    energy = 0.0
    for index, link in enumerate(template.links):
        center = (
            kinematics.positions[index]
            + kinematics.rotations[index] @ link.center
        )
        energy -= link.mass * gravity @ center
    return energy


def loop_frames(
    template: WorldTemplate, kinematics: Kinematics, loop
) -> tuple[np.ndarray, ...]:
    """World rotation and position of the loop's frame on each side."""
    rotation_a = kinematics.rotations[loop.link_a] @ quaternion_matrix(
        loop.rotation_a
    )
    position_a = (
        kinematics.positions[loop.link_a]
        + kinematics.rotations[loop.link_a] @ loop.position_a
    )
    if loop.link_b >= 0:
        rotation_b = kinematics.rotations[loop.link_b] @ quaternion_matrix(
            loop.rotation_b
        )
        position_b = (
            kinematics.positions[loop.link_b]
            + kinematics.rotations[loop.link_b] @ loop.position_b
        )
    else:
        rotation_b = quaternion_matrix(loop.rotation_b)
        position_b = loop.position_b.copy()
    return rotation_a, position_a, rotation_b, position_b


def loop_error(
    template: WorldTemplate, kinematics: Kinematics, loop
) -> np.ndarray:
    """The loop's closure error, one entry per row: frame a's position from frame b's along world axes, then for a
    revolute cut the tilt of b's z axis about a's x and y axes, for a weld also the twist about a's z axis."""
    rotation_a, position_a, rotation_b, position_b = loop_frames(
        template, kinematics, loop
    )
    rows = list(position_a - position_b)
    xa, ya, za = rotation_a.T
    xb, yb, zb = rotation_b.T
    if loop.kind in (LoopKind.REVOLUTE, LoopKind.WELD):
        rows += [zb @ ya, -(zb @ xa)]
    if loop.kind is LoopKind.WELD:
        rows.append(0.5 * (yb @ xa - xb @ ya))
    return np.array(rows)


def loop_jacobian(
    template: WorldTemplate, kinematics: Kinematics, loop
) -> np.ndarray:
    rotation_a, position_a, rotation_b, position_b = loop_frames(
        template, kinematics, loop
    )
    jacobian_a = point_jacobian(template, kinematics, loop.link_a, position_a)
    jacobian_b = (
        point_jacobian(template, kinematics, loop.link_b, position_b)
        if loop.link_b >= 0
        else np.zeros_like(jacobian_a)
    )
    relative = jacobian_a - jacobian_b
    rows = [relative[3 + k] for k in range(3)]
    if loop.kind in (LoopKind.REVOLUTE, LoopKind.WELD):
        rows += [
            rotation_a[:, 0] @ relative[:3],
            rotation_a[:, 1] @ relative[:3],
        ]
    if loop.kind is LoopKind.WELD:
        rows.append(rotation_a[:, 2] @ relative[:3])
    return np.array(rows)


def dof_positions(template: WorldTemplate, q: np.ndarray) -> np.ndarray:
    """Per dof its one-dof joint's coordinate, 0 for another joint's (kernels.py `dof_positions`)."""
    positions = np.zeros(template.dof_count)
    for index, link in enumerate(template.links):
        if link.joint in (JointType.REVOLUTE, JointType.PRISMATIC):
            positions[template.dof_starts[index]] = q[
                template.config_starts[index]
            ]
    return positions


def coupling_terms(coupling, sides: np.ndarray, positions: np.ndarray):
    """A coupling's error `first . q - poly(second . q)` and its gradient over the dofs (kernels.py `constrain`)."""
    x = sides[1] @ positions
    coefficients = np.asarray(coupling.polynomial, dtype=np.float64)
    if coupling.second < 0:
        coefficients = np.array([coefficients[0], 0.0, 0.0, 0.0, 0.0])
    value = np.polynomial.polynomial.polyval(x, coefficients)
    slope = np.polynomial.polynomial.polyval(
        x, np.polynomial.polynomial.polyder(coefficients)
    )
    return sides[0] @ positions - value, sides[0] - slope * sides[1]


def reference_configuration(template: WorldTemplate) -> np.ndarray:
    """Every coordinate 0 and every rotation the identity: MuJoCo's qpos0, at which it weighs its soft rows."""
    q = np.zeros(max(template.config_count, 1))
    for index, link in enumerate(template.links):
        if link.joint in (JointType.BALL, JointType.FREE):
            q[template.config_starts[index]] = 1.0
    return q


@dataclass
class ReferenceWeights:
    """MuJoCo's `invweight0`s, the diagonal its soft rows take for `W` in place of the current Delassus diagonal:
    per link the mean of `J A^-1 J^T`'s translational, then rotational, diagonal at its center of mass, and `A^-1`,
    all at the reference configuration with the armature on A."""

    links: np.ndarray  # (L, 2)
    inverse: np.ndarray  # (D, D)

    def row(self, coefficients: np.ndarray) -> float:
        """A dense row's `c A^-1 c^T` over the dofs: a tendon's `tendon_invweight0`, a dof's `dof_invweight0`."""
        return float(coefficients @ self.inverse @ coefficients)


def reference_weights(template: WorldTemplate) -> ReferenceWeights:
    if template.dof_count == 0:
        return ReferenceWeights(
            np.zeros((template.link_count, 2)), np.zeros((0, 0))
        )
    q = reference_configuration(template)
    kinematics = forward_kinematics(template, q)
    armature = template.dof_parameters()[: template.dof_count, 0]
    mass = mass_matrix(template, kinematics) + np.diag(armature)
    try:
        inverse = np.linalg.inv(np.linalg.cholesky(mass))
    except np.linalg.LinAlgError as error:
        raise ValueError(
            "the mass matrix is singular at the reference configuration"
        ) from error
    inverse = inverse.T @ inverse
    links = np.zeros((template.link_count, 2))
    for index, link in enumerate(template.links):
        center = (
            kinematics.positions[index]
            + kinematics.rotations[index] @ link.center
        )
        jacobian = point_jacobian(template, kinematics, index, center)
        weighed = np.einsum("ij,jk,ik->i", jacobian, inverse, jacobian)
        links[index] = weighed[3:].mean(), weighed[:3].mean()
    return ReferenceWeights(links, inverse)


def assemble(
    template: WorldTemplate,
    q: np.ndarray,
    *,
    iterations: int = 50,
    tolerance: float = 1e-12,
    damping: float = 1e-9,
) -> np.ndarray:
    """`q` moved onto the loops' closure and the couplings by damped Gauss-Newton, the least change of the velocity
    coordinates."""
    if not template.loops and not template.couplings:
        return q.copy()
    q = q.copy()
    sides = template.coupling_arrays()["couplings"][: len(template.couplings)]
    for _ in range(iterations):
        kinematics = forward_kinematics(template, q)
        positions = dof_positions(template, q)
        coupled = [
            coupling_terms(coupling, side, positions)
            for coupling, side in zip(template.couplings, sides, strict=True)
        ]
        error = np.concatenate(
            [loop_error(template, kinematics, loop) for loop in template.loops]
            + [np.array([value]) for value, _ in coupled]
        )
        if np.linalg.norm(error) <= tolerance:
            break
        jacobian = np.vstack(
            [
                loop_jacobian(template, kinematics, loop)
                for loop in template.loops
            ]
            + [row[None] for _, row in coupled]
        )
        step = -jacobian.T @ np.linalg.solve(
            jacobian @ jacobian.T + damping * np.eye(len(error)), error
        )
        q = integrate(template, q, step, 1.0)
    return q
