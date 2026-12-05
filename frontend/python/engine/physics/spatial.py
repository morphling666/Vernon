"""Device helpers of the step kernels: rotations, spatial algebra and dense factorizations on Tensor Values.

Spatial vectors are (angular, linear) along world axes about a tree's root origin, as in `reference.py`; a spatial
inertia is its mass, its first moment `h = m c` and its rotational inertia `Io` about the same point.
"""

from __future__ import annotations

import vernon_dsl as vd

REAL = vd.specialization("REAL", vd.type)
DOFS = vd.specialization("DOFS", vd.i32)
# A rigid body's dofs, its spatial columns: angular, then linear.
BODY_DOFS = 6


def device_real(real=None):
    """`real`, or the session's default precision when None: f64 on the CPU, f32 on a GPU, as the cooked Programs
    are (`VernonPhysicsPrograms.cmake`)."""
    if real is not None:
        return real
    session = vd.current_session()
    return vd.f64 if session is None or session.arch == vd.cpu else vd.f32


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


@vd.func
def add_frame_hessian(values, start, world, r):
    """`values` plus `A^T W A` packed from `start` (lower triangle over spin, then push), `W` a world Hessian at `r`
    from the frame's center and `A = [-[r]x, I]` the frame's velocity there."""
    zero = r[0] * 0.0
    turn = vd.Matrix(
        [[zero, r[2], -r[1]], [-r[2], zero, r[0]], [r[1], -r[0], zero]]
    )
    moved = world @ turn
    spun = (
        vd.Matrix(
            [
                [turn[0, 0], turn[1, 0], turn[2, 0]],
                [turn[0, 1], turn[1, 1], turn[2, 1]],
                [turn[0, 2], turn[1, 2], turn[2, 2]],
            ]
        )
        @ moved
    )
    result = values
    for i in vd.static(range(3)):
        for j in vd.static(range(3)):
            result = result.at[start + (i + 3) * (i + 4) // 2 + j].add(
                moved[i, j]
            )
        for j in vd.static(range(i + 1)):
            result = result.at[start + i * (i + 1) // 2 + j].add(spun[i, j])
            result = result.at[start + (i + 3) * (i + 4) // 2 + j + 3].add(
                world[i, j]
            )
    return result


@vd.func
def symmetric_inverse(xx, yy, zz, xy, xz, yz):
    """The inverse of a symmetric positive definite 3x3 matrix by its adjugate, as (xx, yy, zz, xy, xz, yz).

    The matrix is scaled to a unit mean diagonal first: a node at the material's edge weighs down to 1e-13 kg, and
    in f32 its determinant, the cube of that, flushes to zero."""
    scale = 3.0 / (xx + yy + zz)
    xx = xx * scale
    yy = yy * scale
    zz = zz * scale
    xy = xy * scale
    xz = xz * scale
    yz = yz * scale
    c00 = yy * zz - yz * yz
    c01 = xz * yz - xy * zz
    c02 = xy * yz - xz * yy
    det = xx * c00 + xy * c01 + xz * c02
    return vd.Vector(
        [
            c00,
            xx * zz - xz * xz,
            xx * yy - xy * xy,
            c01,
            c02,
            xy * xz - xx * yz,
        ]
    ) * (scale / det)


@vd.func
def packed(i, j):
    """The entry of (i, j) in a packed symmetric triangle."""
    upper = vd.max(i, j)
    return upper * (upper + 1) // 2 + vd.min(i, j)


@vd.func
def factor_system(hessian, y, n):
    """`H = L D L^T` in place in row `y`'s packed triangle over its first `n` dofs, column `col` keeping `D L`
    below the pivot as `factor_block`."""
    for col in range(n):
        inverse_pivot = 1.0 / hessian[y, col * (col + 3) // 2]
        for j in range(col + 1, n):
            factor = hessian[y, j * (j + 1) // 2 + col] * inverse_pivot
            for i in range(j, n):
                entry = i * (i + 1) // 2 + j
                vd.scatter(
                    hessian,
                    (y, entry),
                    hessian[y, entry]
                    - hessian[y, i * (i + 1) // 2 + col] * factor,
                )


@vd.func
def solve_system(hessian, y, n, values):
    """`values[y] <- H^-1 values[y]` over the first `n` dofs on `factor_system`'s factor."""
    for col in range(n):
        value = values[y, col] / hessian[y, col * (col + 3) // 2]
        for j in range(col + 1, n):
            vd.scatter(
                values,
                (y, j),
                values[y, j] - hessian[y, j * (j + 1) // 2 + col] * value,
            )
    k = n - 1
    while k >= 0:
        value = values[y, k] / hessian[y, k * (k + 3) // 2]
        vd.scatter(values, (y, k), value)
        for i in range(k):
            vd.scatter(
                values,
                (y, i),
                values[y, i] - hessian[y, k * (k + 1) // 2 + i] * value,
            )
        k -= 1


@vd.func
def factor_block(blocks, m, width):
    """`P = L D L^T` in place in row m's packed lower triangle of a `BODY_DOFS` block (entry `i (i + 1) / 2 + j`
    for `i >= j`), over its last `width` dofs."""
    lead = BODY_DOFS - width
    for col in vd.static(range(BODY_DOFS)):
        if col >= lead:
            inverse = 1.0 / blocks[m, col * (col + 3) // 2]
            for j in vd.static(range(col + 1, BODY_DOFS)):
                factor = blocks[m, j * (j + 1) // 2 + col] * inverse
                for i in vd.static(range(j, BODY_DOFS)):
                    entry = i * (i + 1) // 2 + j
                    vd.scatter(
                        blocks,
                        (m, entry),
                        blocks[m, entry]
                        - blocks[m, i * (i + 1) // 2 + col] * factor,
                    )


@vd.func
def block_solve(blocks, m, rhs, width):
    """`P^-1 rhs` from row m's factored block (`factor_block`), zero past its last `width` dofs."""
    lead = BODY_DOFS - width
    solved = rhs
    for col in vd.static(range(BODY_DOFS)):
        if col >= lead:
            for j in vd.static(range(col + 1, BODY_DOFS)):
                solved = solved.at[j].add(
                    -blocks[m, j * (j + 1) // 2 + col]
                    / blocks[m, col * (col + 3) // 2]
                    * solved[col]
                )
    result = vd.tensor.zeros(REAL, (BODY_DOFS,))
    for k in vd.static(range(BODY_DOFS - 1, -1, -1)):
        if k >= lead:
            value = solved[k] / blocks[m, k * (k + 3) // 2]
            result = result.at[k].set(value)
            for i in vd.static(range(k)):
                solved = solved.at[i].add(
                    -blocks[m, k * (k + 1) // 2 + i] * value
                )
    return result
