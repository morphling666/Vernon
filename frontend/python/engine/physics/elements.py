"""Element kinds on particles (architecture.md 3.2): each gives its energy, the gradient at one of its vertices and
that vertex's positive semidefinite 3x3 Hessian block, as block descent solves per vertex (`vbd.py`), and the
energy's change as that vertex alone moves.

The per-corner functions take the element's corner positions and its record (`deformable_pool.spawn_records`):
`*_terms` return `(energy, gradient, hessian)` for corner `corner`, and `*_change` the energy change as corner
`corner` moves by `s`, in a form that keeps a short move's change where the difference of two energies loses it to
the cancellation of the strain near rest. The tets also give their Gauss-Newton Hessian along a move of every corner
(`tet_directional`, `tet_hessian_times`), as the islands' solids take them. They are generic over the positions'
element type.
"""

from __future__ import annotations

import vernon_dsl as vd

# Spring record: rest length, stiffness, damping.
SPRING_REST = 0
SPRING_STIFFNESS = 1
SPRING_DAMPING = 2
SPRING_FIELDS = 3

# Triangle record: the inverse of the 2x2 rest matrix in the triangle's rest frame (row-major), its rest area, then
# the membrane's Lame parameters (per unit area) and damping.
TRI_INVERSE = 0
TRI_AREA = 4
TRI_MU = 5
TRI_LAMBDA = 6
TRI_DAMPING = 7
TRIANGLE_FIELDS = 8

# Hinge record over (edge start, edge end, opposite of face 0, opposite of face 1): rest dihedral angle, stiffness
# (bending stiffness times 3 |e|^2 / (A0 + A1)), damping.
HINGE_ANGLE = 0
HINGE_STIFFNESS = 1
HINGE_DAMPING = 2
HINGE_FIELDS = 3

# Tet record: the inverse of the 3x3 rest matrix (row-major), the rest volume, the stable Neo-Hookean mu and lambda,
# damping.
TET_INVERSE = 0
TET_VOLUME = 9
TET_MU = 10
TET_LAMBDA = 11
TET_DAMPING = 12
TET_FIELDS = 13

# Rod bend record over (segment start, shared vertex, segment end): rest turn `|t1 - t0|`, stiffness (bending
# stiffness over the two segments' rest lengths), damping.
ROD_TURN = 0
ROD_STIFFNESS = 1
ROD_DAMPING = 2
ROD_FIELDS = 3


@vd.func
def outer(a, b):
    return vd.Matrix(
        [
            [a[0] * b[0], a[0] * b[1], a[0] * b[2]],
            [a[1] * b[0], a[1] * b[1], a[1] * b[2]],
            [a[2] * b[0], a[2] * b[1], a[2] * b[2]],
        ]
    )


@vd.func
def scaled_identity(s):
    zero = s * 0.0
    return vd.Matrix([[s, zero, zero], [zero, s, zero], [zero, zero, s]])


@vd.func
def spring_terms(xi, xj, record, corner):
    """`E = k/2 (|xi - xj| - L)^2`. The exact block `k (d d^T + (1 - L/l)(I - d d^T))` is projected by clamping
    `1 - L/l` at 0, its eigenvalue across the spring."""
    rest = record[SPRING_REST]
    k = record[SPRING_STIFFNESS]
    d = xi - xj
    if corner == 1:
        d = xj - xi
    length = vd.sqrt(vd.dot(d, d))
    stretch = length - rest
    energy = 0.5 * k * stretch * stretch
    gradient = d * 0.0
    hessian = scaled_identity(k * 0.0)
    if length > 0.0:
        u = d / length
        across = vd.max(1.0 - rest / length, 0.0 * length)
        gradient = k * stretch * u
        along = outer(u, u)
        hessian = k * (
            along + across * (scaled_identity(k * 0.0 + 1.0) - along)
        )
    return energy, gradient, hessian


@vd.func
def spring_change(xi, xj, record, corner, s):
    """`k/2 (l' - l)(l' + l - 2L)`, with `l' - l` from `|d + s|^2 - |d|^2 = s.(2d + s)`."""
    rest = record[SPRING_REST]
    d = xi - xj
    if corner == 1:
        d = xj - xi
    moved = d + s
    length = vd.sqrt(vd.dot(d, d))
    after = vd.sqrt(vd.dot(moved, moved))
    change = length * 0.0
    if length + after > 0.0:
        lengthening = vd.dot(s, d + moved) / (length + after)
        change = (
            0.5
            * record[SPRING_STIFFNESS]
            * lengthening
            * ((after - rest) + (length - rest))
        )
    return change


@vd.func
def triangle_weights(record, corner):
    """`w` with `dF/dx_corner = I (x) w^T`: a row of the inverse rest matrix, or minus their sum at corner 0."""
    w1 = vd.Vector([record[TRI_INVERSE + 0], record[TRI_INVERSE + 1]])
    w2 = vd.Vector([record[TRI_INVERSE + 2], record[TRI_INVERSE + 3]])
    w = -(w1 + w2)
    if corner == 1:
        w = w1
    if corner == 2:
        w = w2
    return w


@vd.func
def triangle_strain(x0, x1, x2, record):
    """The columns of `F = [x1 - x0, x2 - x0] Dm^-1` (3x2) and the Green strain `G = (F^T F - I) / 2`."""
    d1 = x1 - x0
    d2 = x2 - x0
    f0 = d1 * record[TRI_INVERSE + 0] + d2 * record[TRI_INVERSE + 2]
    f1 = d1 * record[TRI_INVERSE + 1] + d2 * record[TRI_INVERSE + 3]
    g00 = 0.5 * (vd.dot(f0, f0) - 1.0)
    g01 = 0.5 * vd.dot(f0, f1)
    g11 = 0.5 * (vd.dot(f1, f1) - 1.0)
    return f0, f1, g00, g01, g11


@vd.func
def unit_or(v, fallback):
    """`v` normalized, or `fallback` when `v` is too short to give a direction."""
    length = vd.dot(v, v)
    result = fallback
    if length > 1.0e-24:
        result = v / vd.sqrt(length)
    return result


@vd.func
def membrane_part(v, f0, f1, fw, along, across):
    """`B v` for `B = along fw fw^T + across (f0 f0^T + f1 f1^T)`."""
    return along * vd.dot(fw, v) * fw + across * (
        vd.dot(f0, v) * f0 + vd.dot(f1, v) * f1
    )


@vd.func
def membrane_block(c, f0, f1, fw, along, across):
    """The PSD projection of `c I + B` (`membrane_part`). `B` is PSD with its range in the span of `f0` and `f1`, so
    the eigenvalues are `c` across the span and `c + beta` for the eigenvalues `beta` of `B` on it, a 2x2 problem
    in closed form; `c >= 0` leaves the block as it is."""
    zero = c * 0.0
    block = (
        scaled_identity(c)
        + along * outer(fw, fw)
        + across * (outer(f0, f0) + outer(f1, f1))
    )
    if c < 0.0:
        axis = vd.Vector([zero + 1.0, zero, zero])
        e1 = unit_or(f0, unit_or(f1, axis))
        side = vd.Vector([zero, zero + 1.0, zero])
        if vd.abs(e1[0]) > 0.5:
            side = vd.Vector([zero, zero, zero + 1.0])
        fallback = vd.normalize(side - vd.dot(side, e1) * e1)
        e2 = unit_or(f1 - vd.dot(f1, e1) * e1, fallback)
        b1 = membrane_part(e1, f0, f1, fw, along, across)
        b2 = membrane_part(e2, f0, f1, fw, along, across)
        a = vd.dot(e1, b1)
        b = vd.dot(e1, b2)
        d = vd.dot(e2, b2)
        mean = 0.5 * (a + d)
        radius = vd.sqrt(0.25 * (a - d) * (a - d) + b * b)
        high = mean + radius
        # The eigenvector of `high` from whichever row of `M - high I` keeps it well conditioned.
        u = vd.Vector([b, high - a])
        if vd.abs(high - a) < vd.abs(high - d):
            u = vd.Vector([high - d, b])
        top = unit_or(u[0] * e1 + u[1] * e2, e1)
        other = vd.cross(vd.cross(e1, e2), top)
        block = vd.max(c + high, zero) * outer(top, top) + vd.max(
            c + mean - radius, zero
        ) * outer(other, other)
    return block


@vd.func
def triangle_terms(x0, x1, x2, record, corner):
    """StVK membrane in the triangle's rest frame (`triangle_strain`): `E = A (mu |G|^2 + lambda/2 tr(G)^2)`. The
    block is `A ((w^T S w) I + (mu + lambda) F w (F w)^T + mu |w|^2 F F^T)` with `S = 2 mu G + lambda tr(G) I`,
    projected to PSD (`membrane_block`) because compression makes `w^T S w` negative."""
    f0, f1, g00, g01, g11 = triangle_strain(x0, x1, x2, record)
    area = record[TRI_AREA]
    mu = record[TRI_MU]
    lam = record[TRI_LAMBDA]
    trace = g00 + g11
    energy = area * (
        mu * (g00 * g00 + 2.0 * g01 * g01 + g11 * g11)
        + 0.5 * lam * trace * trace
    )
    s00 = 2.0 * mu * g00 + lam * trace
    s01 = 2.0 * mu * g01
    s11 = 2.0 * mu * g11 + lam * trace
    w = triangle_weights(record, corner)
    p0 = f0 * s00 + f1 * s01
    p1 = f0 * s01 + f1 * s11
    gradient = area * (p0 * w[0] + p1 * w[1])
    fw = f0 * w[0] + f1 * w[1]
    wsw = w[0] * (s00 * w[0] + s01 * w[1]) + w[1] * (s01 * w[0] + s11 * w[1])
    return (
        energy,
        gradient,
        area * membrane_block(wsw, f0, f1, fw, mu + lam, mu * vd.dot(w, w)),
    )


@vd.func
def triangle_change(x0, x1, x2, record, corner, s):
    """The move adds `s w^T` to `F`, so `G` changes by exactly `dG = (F^T s w^T + w s^T F + |s|^2 w w^T) / 2` and
    the energy by `A (mu dG:(2G + dG) + lambda/2 tr(dG) (2 tr(G) + tr(dG)))`."""
    f0, f1, g00, g01, g11 = triangle_strain(x0, x1, x2, record)
    w = triangle_weights(record, corner)
    a0 = vd.dot(f0, s)
    a1 = vd.dot(f1, s)
    ss = vd.dot(s, s)
    d00 = w[0] * a0 + 0.5 * w[0] * w[0] * ss
    d01 = 0.5 * (w[1] * a0 + w[0] * a1 + w[0] * w[1] * ss)
    d11 = w[1] * a1 + 0.5 * w[1] * w[1] * ss
    dtrace = d00 + d11
    strain = (
        d00 * (2.0 * g00 + d00)
        + 2.0 * d01 * (2.0 * g01 + d01)
        + d11 * (2.0 * g11 + d11)
    )
    return record[TRI_AREA] * (
        record[TRI_MU] * strain
        + 0.5 * record[TRI_LAMBDA] * dtrace * (2.0 * (g00 + g11) + dtrace)
    )


@vd.func
def dihedral(x0, x1, x2, x3):
    """The signed dihedral angle of the hinge and its gradient at each vertex. Face 0 is (x0, x1, x2) and face 1
    (x1, x0, x3), so a flat hinge has angle 0; the gradients are Bridson et al.'s (2003), `-n0 / h0` at x2,
    `-n1 / h1` at x3, and the edge vertices take the balance by the opposite vertices' barycentric weights along the
    edge. A degenerate face gives angle 0 and no gradient."""
    e = x1 - x0
    m0 = vd.cross(e, x2 - x0)
    m1 = vd.cross(x3 - x0, e)
    ee = vd.dot(e, e)
    a0 = vd.dot(m0, m0)
    a1 = vd.dot(m1, m1)
    zero = e * 0.0
    angle = ee * 0.0
    g0 = zero
    g1 = zero
    g2 = zero
    g3 = zero
    if ee > 0.0 and a0 > 0.0 and a1 > 0.0:
        length = vd.sqrt(ee)
        n0 = m0 / vd.sqrt(a0)
        n1 = m1 / vd.sqrt(a1)
        angle = vd.atan2(vd.dot(vd.cross(n0, n1), e) / length, vd.dot(n0, n1))
        # |m| = |e| h, so n / h = m |e| / |m|^2.
        q0 = m0 * (length / a0)
        q1 = m1 * (length / a1)
        t0 = vd.dot(x2 - x0, e) / ee
        t1 = vd.dot(x3 - x0, e) / ee
        g2 = -q0
        g3 = -q1
        g0 = (1.0 - t0) * q0 + (1.0 - t1) * q1
        g1 = t0 * q0 + t1 * q1
    return angle, g0, g1, g2, g3


@vd.func
def hinge_terms(x0, x1, x2, x3, record, corner):
    """`E = k (theta - theta0)^2` (Grinspun et al. 2003, with `k` cooked per hinge). The block is the Gauss-Newton
    `2 k g g^T` of the angle's gradient `g` at the corner, PSD by construction and exact at the rest angle."""
    angle, g0, g1, g2, g3 = dihedral(x0, x1, x2, x3)
    k = record[HINGE_STIFFNESS]
    delta = angle - record[HINGE_ANGLE]
    g = g0
    if corner == 1:
        g = g1
    if corner == 2:
        g = g2
    if corner == 3:
        g = g3
    return k * delta * delta, 2.0 * k * delta * g, 2.0 * k * outer(g, g)


@vd.func
def moved_corner(x, c, corner, s):
    """Corner `c`'s position `x`, moved by `s` when it is the moving corner."""
    q = x
    if c == corner:
        q = x + s
    return q


@vd.func
def hinge_change(x0, x1, x2, x3, record, corner, s):
    """`k (a' - a)(a' + a - 2 a0)` for the angle `a'` after the move."""
    angle, _g0, _g1, _g2, _g3 = dihedral(x0, x1, x2, x3)
    after, _h0, _h1, _h2, _h3 = dihedral(
        moved_corner(x0, 0, corner, s),
        moved_corner(x1, 1, corner, s),
        moved_corner(x2, 2, corner, s),
        moved_corner(x3, 3, corner, s),
    )
    rest = record[HINGE_ANGLE]
    return (
        record[HINGE_STIFFNESS]
        * (after - angle)
        * ((after - rest) + (angle - rest))
    )


@vd.func
def tet_weights(record, corner):
    w1 = vd.Vector(
        [
            record[TET_INVERSE + 0],
            record[TET_INVERSE + 1],
            record[TET_INVERSE + 2],
        ]
    )
    w2 = vd.Vector(
        [
            record[TET_INVERSE + 3],
            record[TET_INVERSE + 4],
            record[TET_INVERSE + 5],
        ]
    )
    w3 = vd.Vector(
        [
            record[TET_INVERSE + 6],
            record[TET_INVERSE + 7],
            record[TET_INVERSE + 8],
        ]
    )
    w = -(w1 + w2 + w3)
    if corner == 1:
        w = w1
    if corner == 2:
        w = w2
    if corner == 3:
        w = w3
    return w


@vd.func
def tet_deformation(x0, x1, x2, x3, record):
    """The columns of `F = [x1 - x0, x2 - x0, x3 - x0] Dm^-1`."""
    d1 = x1 - x0
    d2 = x2 - x0
    d3 = x3 - x0
    f0 = (
        d1 * record[TET_INVERSE + 0]
        + d2 * record[TET_INVERSE + 3]
        + d3 * record[TET_INVERSE + 6]
    )
    f1 = (
        d1 * record[TET_INVERSE + 1]
        + d2 * record[TET_INVERSE + 4]
        + d3 * record[TET_INVERSE + 7]
    )
    f2 = (
        d1 * record[TET_INVERSE + 2]
        + d2 * record[TET_INVERSE + 5]
        + d3 * record[TET_INVERSE + 8]
    )
    return f0, f1, f2


@vd.func
def tet_terms(x0, x1, x2, x3, record, corner):
    """Stable Neo-Hookean (Smith, de Goes and Kim 2018) without the log term: `E = V (mu/2 (I_C - 3) + lambda/2
    (J - alpha)^2)`, `alpha = 1 + mu / lambda`, so the rest shape has no force. `P = mu F + lambda (J - alpha)
    cof(F)`. The corner block is `V (mu |w|^2 I + lambda c c^T)` with `c = cof(F) w`: the Hessian of `J` is a cross
    product in each pair of columns and vanishes on a vertex's own block, so the block is exact and PSD at any `F`,
    inverted too."""
    f0, f1, f2 = tet_deformation(x0, x1, x2, x3, record)
    c0 = vd.cross(f1, f2)
    c1 = vd.cross(f2, f0)
    c2 = vd.cross(f0, f1)
    j = vd.dot(f0, c0)
    volume = record[TET_VOLUME]
    mu = record[TET_MU]
    lam = record[TET_LAMBDA]
    alpha = 1.0 + mu / lam
    invariant = vd.dot(f0, f0) + vd.dot(f1, f1) + vd.dot(f2, f2)
    energy = volume * (
        0.5 * mu * (invariant - 3.0) + 0.5 * lam * (j - alpha) * (j - alpha)
    )
    w = tet_weights(record, corner)
    fw = f0 * w[0] + f1 * w[1] + f2 * w[2]
    cw = c0 * w[0] + c1 * w[1] + c2 * w[2]
    gradient = volume * (mu * fw + lam * (j - alpha) * cw)
    hessian = volume * (
        scaled_identity(mu * vd.dot(w, w)) + lam * outer(cw, cw)
    )
    return energy, gradient, hessian


@vd.func
def tet_change(x0, x1, x2, x3, record, corner, s):
    """The move adds `s w^T` to `F`, so `I_C` changes by `2 (F w).s + |w|^2 |s|^2` and `J` by `(cof(F) w).s`
    exactly, the determinant being linear in a rank-one change."""
    f0, f1, f2 = tet_deformation(x0, x1, x2, x3, record)
    c0 = vd.cross(f1, f2)
    c1 = vd.cross(f2, f0)
    c2 = vd.cross(f0, f1)
    lam = record[TET_LAMBDA]
    mu = record[TET_MU]
    excess = vd.dot(f0, c0) - (1.0 + mu / lam)
    w = tet_weights(record, corner)
    fw = f0 * w[0] + f1 * w[1] + f2 * w[2]
    dj = vd.dot(c0 * w[0] + c1 * w[1] + c2 * w[2], s)
    invariant = 2.0 * vd.dot(fw, s) + vd.dot(w, w) * vd.dot(s, s)
    return record[TET_VOLUME] * (
        0.5 * mu * invariant + 0.5 * lam * dj * (2.0 * excess + dj)
    )


@vd.func
def tet_directional(x0, x1, x2, x3, d0, d1, d2, d3, record):
    """The energy's (`tet_terms`) derivative `P : dF` as the corners move along `d`, `dF = [d1 - d0, ...] Dm^-1`,
    and the curvature `d^T H d = V (mu |dF|^2 + lambda (cof(F) : dF)^2)` of the Gauss-Newton Hessian, which drops
    `lambda (J - alpha)` times the Hessian of `J`: that term is indefinite at any `F`, the rest is PSD."""
    f0, f1, f2 = tet_deformation(x0, x1, x2, x3, record)
    g0, g1, g2 = tet_deformation(d0, d1, d2, d3, record)
    c0 = vd.cross(f1, f2)
    c1 = vd.cross(f2, f0)
    c2 = vd.cross(f0, f1)
    volume = record[TET_VOLUME]
    mu = record[TET_MU]
    lam = record[TET_LAMBDA]
    excess = vd.dot(f0, c0) - (1.0 + mu / lam)
    dj = vd.dot(c0, g0) + vd.dot(c1, g1) + vd.dot(c2, g2)
    slope = volume * (
        mu * (vd.dot(f0, g0) + vd.dot(f1, g1) + vd.dot(f2, g2))
        + lam * excess * dj
    )
    curvature = volume * (
        mu * (vd.dot(g0, g0) + vd.dot(g1, g1) + vd.dot(g2, g2)) + lam * dj * dj
    )
    return slope, curvature


@vd.func
def tet_hessian_times(x0, x1, x2, x3, d0, d1, d2, d3, record, corner):
    """Corner `corner`'s rows of the Gauss-Newton Hessian (`tet_directional`) times the move `d`:
    `V (mu dF w + lambda (cof(F) : dF) cof(F) w)`."""
    f0, f1, f2 = tet_deformation(x0, x1, x2, x3, record)
    g0, g1, g2 = tet_deformation(d0, d1, d2, d3, record)
    c0 = vd.cross(f1, f2)
    c1 = vd.cross(f2, f0)
    c2 = vd.cross(f0, f1)
    w = tet_weights(record, corner)
    dj = vd.dot(c0, g0) + vd.dot(c1, g1) + vd.dot(c2, g2)
    return record[TET_VOLUME] * (
        record[TET_MU] * (g0 * w[0] + g1 * w[1] + g2 * w[2])
        + record[TET_LAMBDA] * dj * (c0 * w[0] + c1 * w[1] + c2 * w[2])
    )


@vd.func
def rod_turn(x0, x1, x2):
    """`D = t1 - t0` of the unit tangents of the segments `x0 x1` and `x1 x2`, `|D| = 2 sin(theta / 2)` for the
    turn `theta` between them, and each segment's `(I - t t^T) / l`; a zero-length segment gives no turn."""
    zero = x0 * 0.0
    e0 = x1 - x0
    e1 = x2 - x1
    l0 = vd.sqrt(vd.dot(e0, e0))
    l1 = vd.sqrt(vd.dot(e1, e1))
    p0 = scaled_identity(l0 * 0.0)
    p1 = p0
    turn = zero
    if l0 > 0.0 and l1 > 0.0:
        t0 = e0 / l0
        t1 = e1 / l1
        turn = t1 - t0
        unit = scaled_identity(l0 * 0.0 + 1.0)
        p0 = (unit - outer(t0, t0)) / l0
        p1 = (unit - outer(t1, t1)) / l1
    return turn, p0, p1


@vd.func
def rod_terms(x0, x1, x2, record, corner):
    """`E = k (|D| - c)^2` over the turn `D` (`rod_turn`), `k |D|^2 = 2 k (1 - cos theta)` for a straight rest so
    the energy stays smooth through straight, with `k = EI / (l0 + l1)` (Bergou et al. 2008) at rest. `dD/dx` is
    `P0` at corner 0, `P1` at corner 2 and `-(P0 + P1)` at corner 1, each symmetric; the block is `2 k J J`, the
    Gauss-Newton block of `k |D|^2`, exact at a straight rest and above `k (|D| - c)^2`'s own."""
    turn, p0, p1 = rod_turn(x0, x1, x2)
    k = record[ROD_STIFFNESS]
    rest = record[ROD_TURN]
    jacobian = p0
    if corner == 1:
        jacobian = -(p0 + p1)
    if corner == 2:
        jacobian = p1
    length = vd.sqrt(vd.dot(turn, turn))
    excess = length - rest
    scale = 2.0 * k
    if rest > 0.0:
        scale = length * 0.0
        if length > 0.0:
            scale = 2.0 * k * excess / length
    return (
        k * excess * excess,
        scale * (jacobian @ turn),
        2.0 * k * (jacobian @ jacobian),
    )


@vd.func
def rod_change(x0, x1, x2, record, corner, s):
    """`k (|D'| - |D|)(|D'| + |D| - 2c)`, with `|D'| - |D| = (D' - D).(D' + D) / (|D'| + |D|)`; `k (D' - D).(D' + D)`
    for a straight rest."""
    turn, _p0, _p1 = rod_turn(x0, x1, x2)
    after, _q0, _q1 = rod_turn(
        moved_corner(x0, 0, corner, s),
        moved_corner(x1, 1, corner, s),
        moved_corner(x2, 2, corner, s),
    )
    k = record[ROD_STIFFNESS]
    rest = record[ROD_TURN]
    squares = vd.dot(after - turn, after + turn)
    change = k * squares
    if rest > 0.0:
        length = vd.sqrt(vd.dot(turn, turn))
        moved = vd.sqrt(vd.dot(after, after))
        change = squares * 0.0
        if length + moved > 0.0:
            change = (
                k * squares / (length + moved) * (moved + length - 2.0 * rest)
            )
    return change
