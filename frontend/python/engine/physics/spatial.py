"""Device helpers of the step kernels: rotations, spatial algebra and dense factorizations on Tensor Values.

Spatial vectors are (angular, linear) along world axes about a tree's root origin, as in `reference.py`; a spatial
inertia is its mass, its first moment `h = m c` and its rotational inertia `Io` about the same point.
"""

from __future__ import annotations

import vernon_dsl as vd

REAL = vd.specialization("REAL", vd.type)
DOFS = vd.specialization("DOFS", vd.i32)


@vd.func
def quaternion_matrix(q):
    w = q[0]
    x = q[1]
    y = q[2]
    z = q[3]
    s = 2.0 / (w * w + x * x + y * y + z * z)
    return vd.Matrix(
        [
            [
                1.0 - s * (y * y + z * z),
                s * (x * y - w * z),
                s * (x * z + w * y),
            ],
            [
                s * (x * y + w * z),
                1.0 - s * (x * x + z * z),
                s * (y * z - w * x),
            ],
            [
                s * (x * z - w * y),
                s * (y * z + w * x),
                1.0 - s * (x * x + y * y),
            ],
        ]
    )


@vd.func
def axis_angle_matrix(axis, angle):
    x = axis[0]
    y = axis[1]
    z = axis[2]
    c = vd.cos(angle)
    s = vd.sin(angle)
    t = 1.0 - c
    return vd.Matrix(
        [
            [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
            [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
            [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
        ]
    )


@vd.func
def quaternion_product(a, b):
    return vd.Vector(
        [
            a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
            a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
            a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
            a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
        ]
    )


@vd.func
def matrix_quaternion(m):
    trace = m[0, 0] + m[1, 1] + m[2, 2]
    q = vd.Vector([1.0, 0.0, 0.0, 0.0])
    if trace > 0.0:
        s = 2.0 * vd.sqrt(trace + 1.0)
        q = vd.Vector(
            [
                0.25 * s,
                (m[2, 1] - m[1, 2]) / s,
                (m[0, 2] - m[2, 0]) / s,
                (m[1, 0] - m[0, 1]) / s,
            ]
        )
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = 2.0 * vd.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2])
        q = vd.Vector(
            [
                (m[2, 1] - m[1, 2]) / s,
                0.25 * s,
                (m[0, 1] + m[1, 0]) / s,
                (m[0, 2] + m[2, 0]) / s,
            ]
        )
    elif m[1, 1] > m[2, 2]:
        s = 2.0 * vd.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2])
        q = vd.Vector(
            [
                (m[0, 2] - m[2, 0]) / s,
                (m[0, 1] + m[1, 0]) / s,
                0.25 * s,
                (m[1, 2] + m[2, 1]) / s,
            ]
        )
    else:
        s = 2.0 * vd.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1])
        q = vd.Vector(
            [
                (m[1, 0] - m[0, 1]) / s,
                (m[0, 2] + m[2, 0]) / s,
                (m[1, 2] + m[2, 1]) / s,
                0.25 * s,
            ]
        )
    if q[0] < 0.0:
        q = -q
    return q


@vd.func
def column(m, k):
    return vd.Vector([m[0, k], m[1, k], m[2, k]])


@vd.func
def transposed_times(m, x):
    """`m^T x` for a 3x3 `m`."""
    return vd.Vector(
        [
            m[0, 0] * x[0] + m[1, 0] * x[1] + m[2, 0] * x[2],
            m[0, 1] * x[0] + m[1, 1] * x[1] + m[2, 1] * x[2],
            m[0, 2] * x[0] + m[1, 2] * x[1] + m[2, 2] * x[2],
        ]
    )


@vd.func
def congruent(m, s):
    """`m s m^T` for 3x3 `m` and symmetric `s`."""
    t = m @ s
    return vd.Matrix(
        [
            [vd.dot(t[0], m[0]), vd.dot(t[0], m[1]), vd.dot(t[0], m[2])],
            [vd.dot(t[1], m[0]), vd.dot(t[1], m[1]), vd.dot(t[1], m[2])],
            [vd.dot(t[2], m[0]), vd.dot(t[2], m[1]), vd.dot(t[2], m[2])],
        ]
    )


@vd.func
def shifted_inertia(mass, center, rotational):
    """The rotational inertia about a point `center` away from the center of mass, `rotational` about the center."""
    cc = vd.dot(center, center)
    return vd.Matrix(
        [
            [
                rotational[0, 0] + mass * (cc - center[0] * center[0]),
                rotational[0, 1] - mass * center[0] * center[1],
                rotational[0, 2] - mass * center[0] * center[2],
            ],
            [
                rotational[1, 0] - mass * center[1] * center[0],
                rotational[1, 1] + mass * (cc - center[1] * center[1]),
                rotational[1, 2] - mass * center[1] * center[2],
            ],
            [
                rotational[2, 0] - mass * center[2] * center[0],
                rotational[2, 1] - mass * center[2] * center[1],
                rotational[2, 2] + mass * (cc - center[2] * center[2]),
            ],
        ]
    )


@vd.func
def inertia_times(mass, moment, rotational, angular, linear):
    """The spatial inertia (mass, moment `h`, `Io`) times the twist (angular, linear): (Io w + h x v, m v - h x w)."""
    return vd.Vector(
        [
            rotational @ angular + vd.cross(moment, linear),
            mass * linear - vd.cross(moment, angular),
        ]
    )


@vd.func
def motion_cross(a, b):
    """The spatial motion cross product of six-vectors."""
    aw = a[0:3]
    av = a[3:6]
    bw = b[0:3]
    bv = b[3:6]
    return vd.Vector([vd.cross(aw, bw), vd.cross(aw, bv) + vd.cross(av, bw)])


@vd.func
def force_cross(a, f):
    """The spatial force cross product of a twist and a wrench."""
    aw = a[0:3]
    av = a[3:6]
    fn = f[0:3]
    ff = f[3:6]
    return vd.Vector([vd.cross(aw, fn) + vd.cross(av, ff), vd.cross(aw, ff)])


@vd.func
def tangent_basis(normal):
    """Two unit vectors completing the unit `normal` to an orthonormal basis."""
    t = vd.Vector([1.0, 0.0, 0.0])
    if vd.abs(normal[0]) > 0.9:
        t = vd.Vector([0.0, 1.0, 0.0])
    first = vd.normalize(t - vd.dot(t, normal) * normal)
    return first, vd.cross(normal, first)
