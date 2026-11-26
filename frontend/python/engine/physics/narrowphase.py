"""Contact manifolds of the broadphase's candidate pairs (architecture.md 5, design.md "Narrowphase").

A port of `geometry::contacts` (geometry/collision/contacts.hpp) for spheres, capsules, boxes, cylinders and
convex hulls against each other, planes and mesh triangles, each a core grown by a margin: a sphere is a point and a
capsule a segment grown by the radius, the others their own core. Per pair, in shape A's frame:

- two smooth shapes (spheres, capsules) take the closed form between their axes;
- any other pair runs GJK on the cores, then inflate and EPA when they overlap, and GJK again from the pose where A
  has cleared B to find the deepest points;
- the manifold clips the face each core turns toward the other against the other's, adds the deepest point when no
  clipped point reaches as deep, and keeps at most four. Two skew segments (capsule axes, cylinder sides) touch at
  the deepest point only.

The pairs are sorted by their two kinds so that neighboring lanes take the same path; each pair's manifold is written
to the pair's own slot, so the output order is the pair order with no atomics. A manifold's normal points from B
toward A, `witness_b = witness_a - distance * normal`, and only points within the pair's speculative limit (the
distance its surfaces can close in a step, at least `MARGIN_SPEED * h`) are kept. Each point
record holds its normal, which every point of one manifold shares.

An SDF pair (`sdf_contacts`) samples surface points against distances instead, each point with its own normal. A pair
whose two materials have a pressure slope cuts a hydroelastic patch from the field's cells instead, its pieces summed
by stiffness into the same slots; such a point carries its stiffness in `POINT_STIFFNESS`, a sampled point 0.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd
from vernon_dsl import lib

from .broadphase import ShapeRows, StaticTree, shape_extent
from .kernels import MARGIN_SPEED, SET_STEP, SETTINGS
from .sdf import BRICK, POINT_CHUNK, SAMPLES
from .spatial import REAL, column, quaternion_matrix, transposed_times
from .template import MAT_FIELDS, MAT_PRESSURE_SLOPE

LANES = 64
# A pair's kind key is A's kind times 16 plus B's; an SDF pair's is `SDF_KEY` plus its other shape's kind, so the
# SDF pairs sort after the others.
KIND_BITS = 8
# The kind key past the written pairs: the largest, so a stable sort leaves the written pairs in front.
NO_PAIR = 255
PLANE = 4
TRIANGLE = 6
HULL = 7
SDF = 8
SDF_KEY = SDF * 16
# An SDF pair keeps up to `MANIFOLD_POINTS` points per bin of normals, a bin per axis and sign of their largest
# component, in its own `SDF_SLOTS` slots past the written pairs' manifolds.
SDF_BINS = 6
SDF_LANES = 64
# A bin keeps its deepest point besides its four spread points when it lies deeper than they by this part of the
# speculative margin.
SDF_DEEPER = 0.1
# A hydroelastic pair's cell splits into the six tetrahedra of its Kuhn split, one per axis order (a, b, third),
# tetrahedron t taking a = t // 2 and the lower or the higher of the other two axes as b by t's parity.
HYDRO_TETS = 6
# A piece lies in the overlap when its gap is below this part of the field's cell, so that pieces where the two
# pressures vanish together (a face's edge on the other's face) fall alike in every precision.
HYDRO_PRESSED = 1e-4
BRICK_CELLS = BRICK * BRICK * BRICK
HALF_DIAGONAL = 0.8660254037844386
CAPSULE_PROBES = 5
CYLINDER_RIM = 8
# Normals of two triangles' manifolds that agree to this merge them, as the geometry library's `merge`.
SAME_NORMAL = 0.9998
GJK_ITERATIONS = 64
EPA_ITERATIONS = 128
EPA_POINTS = EPA_ITERATIONS + 4
# A closed triangulated polytope of n points has 2n - 4 facets, and dead facets' slots are reused.
EPA_FACETS = 2 * EPA_POINTS
EPA_RIM = EPA_POINTS
FACE = 8
# Each clip by a side plane adds at most one corner to a convex polygon.
CLIP = 2 * FACE
CANDIDATES = CLIP + 1
MANIFOLD_POINTS = 4
SDF_SLOTS = SDF_BINS * MANIFOLD_POINTS
# A point record: the witness on A, the witness on B, the distance, then the normal from B toward A.
POINT_FIELDS = 11
POINT_NORMAL = 7
# A point's own stiffness (N/m), a hydroelastic patch's share of its pressure; 0 takes the materials'.
POINT_STIFFNESS = 10
FAR = 1e30
QUARTER_PI = 0.7853981633974483
PRECISE = vd.specialization("PRECISE", vd.i32)


@vd.params
class ContactBuffer:
    """Contact points by slot along world axes (`slot_count`). Pair p's manifold takes slots `MANIFOLD_POINTS p` on,
    its points first. Right past the written pairs' manifolds (`sdf_base`), the i-th SDF pair in sorted order takes
    `SDF_SLOTS` slots from `SDF_SLOTS i` on, by bin, and its manifold count stays 0, so the live slots are a prefix
    whose cost the later stages follow; a slot past them is stale."""

    # Per candidate pair, the points of its manifold, 0 to 4.
    counts: vd.TensorView[vd.i32, (vd.dyn,), vd.write]
    # Per slot the pair its point belongs to, -1 for no point.
    slots: vd.TensorView[vd.i32, (vd.dyn,), vd.write]
    # Per slot its point record (`POINT_FIELDS`), the distance negative in penetration.
    points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.write]
    # The SDF pairs the last narrowphase found; past the SDF slots' capacity they have no points, and the host grows
    # the buffer for later steps.
    found: vd.TensorView[vd.u32, (1,), vd.write]


def slot_count(pair_capacity: int, sdf_capacity: int) -> int:
    """The contact buffer's slots for `pair_capacity` pairs of which `sdf_capacity` SDF pairs get points."""
    return int(pair_capacity) * MANIFOLD_POINTS + int(sdf_capacity) * SDF_SLOTS


@vd.params
class SurfaceTriangles:
    """The static meshes' triangles a pair's `triangle_leaf` names (`surfaces.py`)."""

    # A `TRIANGLE` shape's geometry: size (first edge, third corner's x and y), first corner, rotation (w, x, y, z).
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    # Bit i: the edge from corner i to corner i + 1 is active, so a contact there keeps its own normal.
    edges: vd.TensorView[vd.i32, (vd.dyn,), vd.read]


@vd.params
class HullTable:
    """The scene's convex hulls (`hulls.py`), each in its own frame, which a `HULL` shape's pose places."""

    # Per hull its first point row and point count, then its first facet row and facet count.
    ranges: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read]
    points: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    # Per facet its corners' point rows ccw seen from outside, the first `counts` of `FACE`.
    facets: vd.TensorView[vd.i32, (vd.dyn, FACE), vd.read]
    counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    normals: vd.TensorView[REAL, (vd.dyn, 3), vd.read]


# `SdfTable.ranges` fields: bricks along x, y and z, the coarse grid's first sample, the brick index's first entry,
# then the first surface point, the point count and the first chunk.
SDF_BRICKS = 0
SDF_COARSE = 3
SDF_INDEX = 4
SDF_POINTS = 5
SDF_POINT_COUNT = 6
SDF_CHUNKS = 7
SDF_RANGES = 8
# `SdfTable.frames` fields: the box's low corner, the cell size and the band.
SDF_FRAME = 5


@vd.params
class SdfTable:
    """The scene's signed distance fields (`sdf.py`), each in its shape's frame, which an `SDF` shape's pose places."""

    frames: vd.TensorView[REAL, (vd.dyn, SDF_FRAME), vd.read]
    ranges: vd.TensorView[vd.i32, (vd.dyn, SDF_RANGES), vd.read]
    # Per field its coarse grid, then each stored brick's samples; a grid is x fastest, then y, then z.
    samples: vd.TensorView[REAL, (vd.dyn,), vd.read]
    # Per field and brick the brick's first sample in `samples`, -1 for a brick the coarse grid answers.
    index: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    points: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    # Per run of `POINT_CHUNK` surface points its bounding sphere's center and radius.
    chunks: vd.TensorView[REAL, (vd.dyn, 4), vd.read]


# ---- small helpers ---------------------------------------------------------------------------------------------------


@vd.func
def row3(m, i):
    return vd.Vector([m[i, 0], m[i, 1], m[i, 2]])


@vd.func
def put3(m, i, x):
    m = m.at[i, 0].set(x[0])
    m = m.at[i, 1].set(x[1])
    return m.at[i, 2].set(x[2])


@vd.func
def unit(x):
    """`x` normalized, or `x` itself when it is zero, as Eigen's `normalized`."""
    length = vd.norm(x)
    result = x
    if length > 0.0:
        result = x / length
    return result


@vd.func
def transposed_product(m, n):
    """`m^T n` for 3x3 `m` and `n`."""
    return vd.Matrix(
        [
            [
                vd.dot(column(m, 0), column(n, 0)),
                vd.dot(column(m, 0), column(n, 1)),
                vd.dot(column(m, 0), column(n, 2)),
            ],
            [
                vd.dot(column(m, 1), column(n, 0)),
                vd.dot(column(m, 1), column(n, 1)),
                vd.dot(column(m, 1), column(n, 2)),
            ],
            [
                vd.dot(column(m, 2), column(n, 0)),
                vd.dot(column(m, 2), column(n, 1)),
                vd.dot(column(m, 2), column(n, 2)),
            ],
        ]
    )


@vd.func
def volume(a, b, c, d):
    return vd.dot(b - a, vd.cross(c - a, d - a))


@vd.func
def tolerances():
    """GJK's overlap, progress and flatness tolerances, relative to the size of A - B, then the length below which
    the closed forms take a fallback normal. f32 cannot resolve the f64 engine's."""
    overlap = REAL(1e-9)
    progress = REAL(1e-12)
    flat = REAL(1e-12)
    epsilon = REAL(1e-10)
    if PRECISE == 0:
        overlap = REAL(1e-6)
        progress = REAL(1e-6)
        flat = REAL(1e-10)
        epsilon = REAL(1e-6)
    return overlap, progress, flat, epsilon


@vd.func
def expansion_tolerance():
    """How close EPA's support must come to its nearest facet, relative to the size of A - B. Curved cores converge
    slowly and each step scans every facet, so f32 stops where its rounding of the depth does."""
    tolerance = REAL(1e-9)
    if PRECISE == 0:
        tolerance = REAL(1e-5)
    return tolerance


# ---- cores -----------------------------------------------------------------------------------------------------------


@vd.func
def core_support(hulls, kind, size, hull, rotation, origin, direction):
    """The point of a shape's core farthest along `direction`: a sphere's center, a capsule's axis end, a box's
    corner, a cylinder's rim point, a hull's first farthest point. Other ties go as in the CPU cores."""
    local = transposed_times(rotation, direction)
    point = REAL(0.0) * local
    if kind == 1:
        z = -size[1]
        if local[2] > 0.0:
            z = size[1]
        point = vd.Vector([REAL(0.0), REAL(0.0), z])
    elif kind == 2:
        x = size[0]
        y = size[1]
        z = size[2]
        if local[0] < 0.0:
            x = -x
        if local[1] < 0.0:
            y = -y
        if local[2] < 0.0:
            z = -z
        point = vd.Vector([x, y, z])
    elif kind == 3:
        z = size[1]
        if local[2] < 0.0:
            z = -z
        radial = vd.sqrt(local[0] * local[0] + local[1] * local[1])
        x = REAL(0.0)
        y = REAL(0.0)
        if radial > 0.0:
            x = local[0] * (size[0] / radial)
            y = local[1] * (size[0] / radial)
        point = vd.Vector([x, y, z])
    elif kind == TRIANGLE:
        second = size[0] * local[0]
        third = size[1] * local[0] + size[2] * local[1]
        if second > 0.0 and second >= third:
            point = vd.Vector([size[0], REAL(0.0), REAL(0.0)])
        elif third > 0.0 and third > second:
            point = vd.Vector([size[1], size[2], REAL(0.0)])
    elif kind == HULL:
        # The CPU climbs the hull's edges; a scan of a hull's few points needs no adjacency and finds the same
        # support value, the point only differing on ties.
        start = hulls.ranges[hull, 0]
        point = hulls.points[start]
        best = vd.dot(local, point)
        for i in range(hulls.ranges[hull, 1]):
            candidate = hulls.points[start + i]
            value = vd.dot(local, candidate)
            if value > best:
                point = candidate
                best = value
    return rotation @ point + origin


@vd.func
def margin(kind, size):
    grown = REAL(0.0)
    if kind <= 1:
        grown = size[0]
    return grown


@vd.func
def support_pair(
    hulls,
    a_kind,
    a_size,
    a_hull,
    a_shift,
    b_kind,
    b_size,
    b_hull,
    b_rotation,
    b_origin,
    direction,
):
    """The support points of A (moved by `a_shift`) along `direction` and of B against it; A - B's is their
    difference."""
    toward = unit(direction)
    a = core_support(
        hulls, a_kind, a_size, a_hull, vd.tensor.eye(REAL, 3), a_shift, toward
    )
    b = core_support(
        hulls, b_kind, b_size, b_hull, b_rotation, b_origin, -toward
    )
    return a, b


# ---- GJK with the signed-volume subalgorithm ------------------------------------------------------------------------
#
# The nearest point of a simplex's hull to the origin is (index, weight, size, point): the `size` simplex points it
# lies between, by row of `w`, and its weights over them.


@vd.func
def vertex_of(w, i):
    return (
        vd.Vector([i, 0, 0, 0]),
        vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0), REAL(0.0)]),
        1,
        row3(w, i),
    )


@vd.func
def segment(w, i, j):
    wi = row3(w, i)
    t = row3(w, j) - wi
    tt = vd.dot(t, t)
    u = REAL(0.0)
    if tt > 0.0:
        u = -vd.dot(wi, t) / tt
    index = vd.Vector([i, j, 0, 0])
    weight = vd.Vector([1.0 - u, u, REAL(0.0), REAL(0.0)])
    size = 2
    point = wi + u * t
    if u <= 0.0:
        index, weight, size, point = vertex_of(w, i)
    elif u >= 1.0:
        index, weight, size, point = vertex_of(w, j)
    return index, weight, size, point


@vd.func
def triangle(w, i, j, k, flat_tolerance):
    """Signed areas of the sub-triangles that replace one vertex by the origin's projection give its weights; only
    the edges opposite a vertex without positive weight can hold the nearest point. A flat triangle tries every edge
    in the order (i, j), (j, k), (k, i), a full one the edges opposite vertices i, j, k; the first nearest wins."""
    wi = row3(w, i)
    wj = row3(w, j)
    wk = row3(w, k)
    e1 = wj - wi
    e2 = wk - wi
    n = vd.cross(e1, e2)
    nn = vd.dot(n, n)
    flat = nn <= flat_tolerance * vd.dot(e1, e1) * vd.dot(e2, e2)
    lam = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
    point = REAL(0.0) * n
    if not flat:
        point = n * (vd.dot(wi, n) / nn)
        lam = vd.Vector(
            [
                vd.dot(vd.cross(wj - point, wk - point), n) / nn,
                vd.dot(vd.cross(wk - point, wi - point), n) / nn,
                vd.dot(vd.cross(wi - point, wj - point), n) / nn,
            ]
        )
    index, weight, size, nearest = vertex_of(w, i)
    if not flat and lam[0] > 0.0 and lam[1] > 0.0 and lam[2] > 0.0:
        index = vd.Vector([i, j, k, 0])
        weight = vd.Vector([lam[0], lam[1], lam[2], REAL(0.0)])
        size = 3
        nearest = point
    else:
        corners = vd.Vector([i, j, k])
        found = False
        for m in range(3):
            first = m + 1
            if flat:
                first = m
            if flat or lam[m] <= 0.0:
                c_index, c_weight, c_size, c_point = segment(
                    w, corners[first % 3], corners[(first + 1) % 3]
                )
                if not found or vd.dot(c_point, c_point) < vd.dot(
                    nearest, nearest
                ):
                    index = c_index
                    weight = c_weight
                    size = c_size
                    nearest = c_point
                found = True
    return index, weight, size, nearest


@vd.func
def tetrahedron(w, flat_tolerance):
    """As `triangle`, one dimension up. Face f is the triangle opposite vertex f; a flat tetrahedron tries faces 3, 0,
    1, 2, a full one the faces opposite vertices without positive weight in order."""
    w0 = row3(w, 0)
    w1 = row3(w, 1)
    w2 = row3(w, 2)
    w3 = row3(w, 3)
    zero = REAL(0.0) * w0
    det = volume(w0, w1, w2, w3)
    scale = vd.norm(w1 - w0) * vd.norm(w2 - w0) * vd.norm(w3 - w0)
    flat = vd.abs(det) <= vd.sqrt(flat_tolerance) * scale
    lam = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0), REAL(0.0)])
    if not flat:
        lam = vd.Vector(
            [
                volume(zero, w1, w2, w3) / det,
                volume(w0, zero, w2, w3) / det,
                volume(w0, w1, zero, w3) / det,
                volume(w0, w1, w2, zero) / det,
            ]
        )
    index, weight, size, nearest = vertex_of(w, 0)
    if (
        not flat
        and lam[0] > 0.0
        and lam[1] > 0.0
        and lam[2] > 0.0
        and lam[3] > 0.0
    ):
        index = vd.Vector([0, 1, 2, 3])
        weight = lam
        size = 4
        nearest = zero
    else:
        found = False
        for m in range(4):
            face = m
            if flat:
                face = (m + 3) % 4
            if flat or lam[face] <= 0.0:
                x0 = 0
                if face == 0:
                    x0 = 1
                x1 = 1
                if face <= 1:
                    x1 = 2
                x2 = 2
                if face <= 2:
                    x2 = 3
                c_index, c_weight, c_size, c_point = triangle(
                    w, x0, x1, x2, flat_tolerance
                )
                if not found or vd.dot(c_point, c_point) < vd.dot(
                    nearest, nearest
                ):
                    index = c_index
                    weight = c_weight
                    size = c_size
                    nearest = c_point
                found = True
    return index, weight, size, nearest


@vd.func
def nearest_on_hull(w, count, flat_tolerance):
    index, weight, size, point = vertex_of(w, 0)
    if count == 2:
        index, weight, size, point = segment(w, 0, 1)
    elif count == 3:
        index, weight, size, point = triangle(w, 0, 1, 2, flat_tolerance)
    elif count == 4:
        index, weight, size, point = tetrahedron(w, flat_tolerance)
    return index, weight, size, point


@vd.func
def gjk(
    hulls,
    a_kind,
    a_size,
    a_hull,
    a_shift,
    b_kind,
    b_size,
    b_hull,
    b_rotation,
    b_origin,
):
    """GJK (Gilbert, Johnson, Keerthi 1988) with the signed-volume subalgorithm (Montanari, Petrinic, Barbieri 2017):
    the simplex's support points of A and B, its weights and size, whether A and B overlap, and the largest point of
    A - B seen, which tolerances scale with."""
    overlap_tolerance, progress_tolerance, flat_tolerance, epsilon = (
        tolerances()
    )
    sa = vd.tensor.zeros(REAL, (4, 3))
    sb = vd.tensor.zeros(REAL, (4, 3))
    weight = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0), REAL(0.0)])
    first_a, first_b = support_pair(
        hulls,
        a_kind,
        a_size,
        a_hull,
        a_shift,
        b_kind,
        b_size,
        b_hull,
        b_rotation,
        b_origin,
        vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)]),
    )
    sa = put3(sa, 0, first_a)
    sb = put3(sb, 0, first_b)
    size = 1
    v = first_a - first_b
    scale = vd.norm(v)
    overlap = False
    for _iteration in range(GJK_ITERATIONS):
        vv = vd.dot(v, v)
        limit = overlap_tolerance * vd.max(scale, 1e-30)
        if vv <= limit * limit:
            overlap = True
            break
        next_a, next_b = support_pair(
            hulls,
            a_kind,
            a_size,
            a_hull,
            a_shift,
            b_kind,
            b_size,
            b_hull,
            b_rotation,
            b_origin,
            -v,
        )
        next_w = next_a - next_b
        scale = vd.max(scale, vd.norm(next_w))
        # no point of A - B lies nearer the origin than v along v: v is the nearest point
        if vv - vd.dot(v, next_w) <= progress_tolerance * vv:
            break
        repeated = False
        for i in range(size):
            gap = row3(sa, i) - row3(sb, i) - next_w
            if vd.dot(gap, gap) <= progress_tolerance * vv:
                repeated = True
        if repeated:
            break
        ga = put3(sa, size, next_a)
        gb = put3(sb, size, next_b)
        index, nearest_weight, nearest_size, point = nearest_on_hull(
            ga - gb, size + 1, flat_tolerance
        )
        # rounding can stall the descent; the previous simplex is then the better answer
        if vd.dot(point, point) >= vv:
            break
        r0 = row3(ga, index[0])
        r1 = row3(ga, index[1])
        r2 = row3(ga, index[2])
        r3 = row3(ga, index[3])
        s0 = row3(gb, index[0])
        s1 = row3(gb, index[1])
        s2 = row3(gb, index[2])
        s3 = row3(gb, index[3])
        sa = put3(put3(put3(put3(ga, 0, r0), 1, r1), 2, r2), 3, r3)
        sb = put3(put3(put3(put3(gb, 0, s0), 1, s1), 2, s2), 3, s3)
        weight = nearest_weight
        size = nearest_size
        v = point
        if size == 4:
            overlap = True
            break
    return sa, sb, weight, size, overlap, scale


@vd.func
def inflate(
    hulls,
    a_kind,
    a_size,
    a_hull,
    b_kind,
    b_size,
    b_hull,
    b_rotation,
    b_origin,
    sa,
    sb,
    size,
    tolerance,
):
    """Grows an overlapping simplex to four affinely independent points for EPA. Fails when A - B is flat, with
    `normal` the direction across it."""
    overlap_tolerance, progress_tolerance, flat_tolerance, epsilon = (
        tolerances()
    )
    zero = REAL(0.0) * b_origin
    normal = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
    failed = False
    for _attempt in range(3):
        if size < 4 and not failed:
            count = size
            origin = row3(sa, 0) - row3(sb, 0)
            edge = row3(sa, 1) - row3(sb, 1) - origin
            third = row3(sa, 2) - row3(sb, 2) - origin
            front = unit(vd.cross(edge, third))
            grown = False
            for d in range(3):
                axis = (
                    vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)]).at[d].set(1.0)
                )
                direction = axis
                valid = True
                if count == 2:
                    direction = vd.cross(edge, axis)
                    valid = vd.dot(
                        direction, direction
                    ) > flat_tolerance * vd.dot(edge, edge)
                elif count == 3:
                    direction = vd.cross(edge, third)
                    valid = d == 0
                if valid and not grown:
                    normal = unit(direction)
                    for s in vd.static(range(2)):
                        sign = 1.0 if s == 0 else -1.0
                        pa, pb = support_pair(
                            hulls,
                            a_kind,
                            a_size,
                            a_hull,
                            zero,
                            b_kind,
                            b_size,
                            b_hull,
                            b_rotation,
                            b_origin,
                            sign * direction,
                        )
                        offset = pa - pb - origin
                        off = vd.norm(offset)
                        if count == 2:
                            off = vd.norm(vd.cross(edge, offset)) / vd.norm(
                                edge
                            )
                        elif count == 3:
                            off = vd.abs(vd.dot(front, offset))
                        if not grown and off > tolerance:
                            sa = put3(sa, size, pa)
                            sb = put3(sb, size, pb)
                            size += 1
                            grown = True
            if not grown:
                failed = True
    return sa, sb, size, not failed, normal


@vd.func
def make_facet(points, i, j, k):
    """The outward unit normal of facet (i, j, k) and its plane's distance from the origin; a degenerate facet has a
    zero normal and distance `FAR`, so it is never expanded."""
    p0 = row3(points, i)
    n = vd.cross(row3(points, j) - p0, row3(points, k) - p0)
    length = vd.norm(n)
    normal = REAL(0.0) * n
    distance = REAL(FAR)
    if length > 0.0:
        normal = n / length
        distance = vd.dot(normal, p0)
    return normal, distance


@vd.func
def put_facet(vertex, normals, distances, alive, f, i, j, k, normal, distance):
    vertex = vertex.at[f, 0].set(i)
    vertex = vertex.at[f, 1].set(j)
    vertex = vertex.at[f, 2].set(k)
    normals = put3(normals, f, normal)
    distances = distances.at[f].set(distance)
    alive = alive.at[f].set(1)
    return vertex, normals, distances, alive


@vd.func
def epa(
    hulls,
    a_kind,
    a_size,
    a_hull,
    b_kind,
    b_size,
    b_hull,
    b_rotation,
    b_origin,
    sa,
    sb,
    scale,
):
    """EPA (van den Bergen 2001): expands the facet nearest the origin by the support point along its normal until
    the support gets no farther. Every facet the new point sees dies and the rim of the hole (the ridges of one dead
    facet only) joins the point, so the polytope stays convex. Returns the direction A moves to clear B and how far.
    Facets and points live in fixed arrays; running out of either ends the expansion like a non-convex step."""
    zero = REAL(0.0) * b_origin
    tolerance = expansion_tolerance() * vd.max(scale, 1e-30)
    w0 = row3(sa, 0) - row3(sb, 0)
    w1 = row3(sa, 1) - row3(sb, 1)
    w2 = row3(sa, 2) - row3(sb, 2)
    w3 = row3(sa, 3) - row3(sb, 3)
    if volume(w0, w1, w2, w3) > 0.0:
        swap = w1
        w1 = w2
        w2 = swap
    points = vd.tensor.zeros(REAL, (EPA_POINTS, 3))
    points = put3(points, 0, w0)
    points = put3(points, 1, w1)
    points = put3(points, 2, w2)
    points = put3(points, 3, w3)
    vertex = vd.tensor.zeros(vd.i32, (EPA_FACETS, 3))
    normals = vd.tensor.zeros(REAL, (EPA_FACETS, 3))
    distances = vd.tensor.zeros(REAL, (EPA_FACETS,))
    alive = vd.tensor.zeros(vd.i32, (EPA_FACETS,))
    n0, d0 = make_facet(points, 0, 1, 2)
    vertex, normals, distances, alive = put_facet(
        vertex, normals, distances, alive, 0, 0, 1, 2, n0, d0
    )
    n1, d1 = make_facet(points, 0, 3, 1)
    vertex, normals, distances, alive = put_facet(
        vertex, normals, distances, alive, 1, 0, 3, 1, n1, d1
    )
    n2, d2 = make_facet(points, 0, 2, 3)
    vertex, normals, distances, alive = put_facet(
        vertex, normals, distances, alive, 2, 0, 2, 3, n2, d2
    )
    n3, d3 = make_facet(points, 1, 3, 2)
    vertex, normals, distances, alive = put_facet(
        vertex, normals, distances, alive, 3, 1, 3, 2, n3, d3
    )
    facet_count = 4
    point_count = 4
    rim_ridge = vd.tensor.zeros(vd.i32, (EPA_RIM, 2))
    rim_joined = vd.tensor.zeros(vd.i32, (EPA_RIM, 3))
    rim_alive = vd.tensor.zeros(vd.i32, (EPA_RIM,))
    # The support along a facet's normal is the exact depth along it, so the least one explored bounds the
    # penetration from above as the facets' distances bound it from below. Rounding can leave a stale facet nearer
    # than the true polytope late in the expansion; the least explored depth never trusts one.
    best_normal = n0
    best_distance = REAL(FAR)
    for _iteration in range(EPA_ITERATIONS):
        nearest = -1
        nearest_distance = REAL(FAR)
        for f in range(facet_count):
            distance = distances[f]
            if (
                alive[f] != 0
                and distance < 0.5 * FAR
                and (nearest < 0 or distance < nearest_distance)
            ):
                nearest = f
                nearest_distance = distance
        if nearest < 0:
            break
        normal = row3(normals, nearest)
        pa, pb = support_pair(
            hulls,
            a_kind,
            a_size,
            a_hull,
            zero,
            b_kind,
            b_size,
            b_hull,
            b_rotation,
            b_origin,
            normal,
        )
        w = pa - pb
        reach = vd.dot(w, normal)
        if reach < best_distance:
            best_normal = normal
            best_distance = reach
        if reach - nearest_distance <= tolerance or point_count == EPA_POINTS:
            break
        added = point_count
        points = put3(points, added, w)
        point_count += 1
        # Each ridge is its facet's corners without one slot; the facet joining it to the new point puts the point in
        # that slot, which keeps the outward order.
        rim_count = 0
        convex = True
        for f in range(facet_count):
            if alive[f] != 0:
                corner = vd.Vector([vertex[f, 0], vertex[f, 1], vertex[f, 2]])
                if (
                    vd.dot(row3(normals, f), w - row3(points, corner[0]))
                    > tolerance
                ):
                    alive = alive.at[f].set(0)
                    for slot in vd.static(range(3)):
                        first = corner[(slot + 1) % 3]
                        second = corner[(slot + 2) % 3]
                        low = vd.min(first, second)
                        high = vd.max(first, second)
                        shared = -1
                        for r in range(rim_count):
                            if (
                                rim_alive[r] != 0
                                and rim_ridge[r, 0] == low
                                and rim_ridge[r, 1] == high
                            ):
                                shared = r
                        if shared >= 0:
                            rim_alive = rim_alive.at[shared].set(0)
                        elif rim_count < EPA_RIM:
                            joined = corner.at[slot].set(added)
                            rim_ridge = rim_ridge.at[rim_count, 0].set(low)
                            rim_ridge = rim_ridge.at[rim_count, 1].set(high)
                            rim_joined = rim_joined.at[rim_count, 0].set(
                                joined[0]
                            )
                            rim_joined = rim_joined.at[rim_count, 1].set(
                                joined[1]
                            )
                            rim_joined = rim_joined.at[rim_count, 2].set(
                                joined[2]
                            )
                            rim_alive = rim_alive.at[rim_count].set(1)
                            rim_count += 1
                        else:
                            convex = False
        for r in range(rim_count):
            if rim_alive[r] != 0:
                slot = facet_count
                for f in range(facet_count):
                    if alive[f] == 0 and slot == facet_count:
                        slot = f
                if slot == facet_count:
                    if facet_count < EPA_FACETS:
                        facet_count += 1
                    else:
                        slot = -1
                if slot >= 0:
                    j0 = rim_joined[r, 0]
                    j1 = rim_joined[r, 1]
                    j2 = rim_joined[r, 2]
                    facet_normal, facet_distance = make_facet(
                        points, j0, j1, j2
                    )
                    vertex, normals, distances, alive = put_facet(
                        vertex,
                        normals,
                        distances,
                        alive,
                        slot,
                        j0,
                        j1,
                        j2,
                        facet_normal,
                        facet_distance,
                    )
                    convex = convex and facet_distance >= -tolerance
                else:
                    convex = False
        # rounding left the origin outside a new facet: the polytope is no longer trusted
        if not convex:
            break
    if best_distance >= 0.5 * FAR:
        best_distance = d0
    return -best_normal, best_distance


@vd.func
def convex_collision(
    hulls, a_kind, a_size, a_hull, b_kind, b_size, b_hull, b_rotation, b_origin
):
    """The cores' normal from B toward A, their distance (negative in penetration) and the nearest or deepest point
    of each core, as `convexCollision` without margins."""
    overlap_tolerance, progress_tolerance, flat_tolerance, epsilon = (
        tolerances()
    )
    zero = REAL(0.0) * b_origin
    sa, sb, weight, size, overlap, scale = gjk(
        hulls,
        a_kind,
        a_size,
        a_hull,
        zero,
        b_kind,
        b_size,
        b_hull,
        b_rotation,
        b_origin,
    )
    on_a = zero
    on_b = zero
    normal = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
    distance = REAL(0.0)
    if not overlap:
        for i in range(size):
            on_a = on_a + weight[i] * row3(sa, i)
            on_b = on_b + weight[i] * row3(sb, i)
        v = on_a - on_b
        distance = vd.norm(v)
        normal = v / distance
    else:
        tolerance = overlap_tolerance * vd.max(scale, 1e-30)
        fa, fb, full_size, full, across = inflate(
            hulls,
            a_kind,
            a_size,
            a_hull,
            b_kind,
            b_size,
            b_hull,
            b_rotation,
            b_origin,
            sa,
            sb,
            size,
            tolerance,
        )
        if full:
            # Moved along the normal past the depth, A clears B with the origin's projection still on the same face
            # of A - B, so GJK on the cleared pair finds the deepest points.
            penetration, depth = epa(
                hulls,
                a_kind,
                a_size,
                a_hull,
                b_kind,
                b_size,
                b_hull,
                b_rotation,
                b_origin,
                fa,
                fb,
                scale,
            )
            shift = penetration * (depth + 1e-3 * scale)
            (
                ca,
                cb,
                cleared_weight,
                cleared_size,
                cleared_overlap,
                cleared_scale,
            ) = gjk(
                hulls,
                a_kind,
                a_size,
                a_hull,
                shift,
                b_kind,
                b_size,
                b_hull,
                b_rotation,
                b_origin,
            )
            for i in range(cleared_size):
                on_a = on_a + cleared_weight[i] * (row3(ca, i) - shift)
                on_b = on_b + cleared_weight[i] * row3(cb, i)
            normal = penetration
            distance = -depth
        else:
            # A - B is flat, so the sets only touch, where the GJK simplex met the origin
            for i in range(vd.min(size, 3)):
                on_a = on_a + weight[i] * row3(sa, i)
                on_b = on_b + weight[i] * row3(sb, i)
            normal = across
    return normal, distance, on_a, on_b


# ---- closed forms ----------------------------------------------------------------------------------------------------


@vd.func
def closest_segment_points(p0, p1, q0, q1):
    """The closest points of segments p and q (Ericson, Real-Time Collision Detection 5.1.9), as
    `closestPointsBetweenSegments`."""
    d1 = p1 - p0
    d2 = q1 - q0
    r = p0 - q0
    a = vd.dot(d1, d1)
    e = vd.dot(d2, d2)
    f = vd.dot(d2, r)
    s = REAL(0.0)
    t = REAL(0.0)
    if a <= 1e-8:
        if e > 1e-8:
            t = vd.clamp(f / e, 0.0, 1.0)
    else:
        c = vd.dot(d1, r)
        if e <= 1e-8:
            s = vd.clamp(-c / a, 0.0, 1.0)
        else:
            b = vd.dot(d1, d2)
            denom = a * e - b * b
            # parallel segments: any s works, the clamps below pick the matching t
            if denom != 0.0:
                s = vd.clamp((b * f - c * e) / denom, 0.0, 1.0)
            t = (b * s + f) / e
            if t < 0.0:
                t = REAL(0.0)
                s = vd.clamp(-c / a, 0.0, 1.0)
            elif t > 1.0:
                t = REAL(1.0)
                s = vd.clamp((b - c) / a, 0.0, 1.0)
    return p0 + d1 * s, q0 + d2 * t


@vd.func
def any_perpendicular(x, epsilon):
    """The first world axis made orthogonal to `x`, normalized; the x axis for a zero `x`."""
    result = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
    if vd.max(vd.max(vd.abs(x[0]), vd.abs(x[1])), vd.abs(x[2])) > epsilon:
        n = x / vd.norm(x)
        across = vd.Vector([1.0 - n[0] * n[0], -n[0] * n[1], -n[0] * n[2]])
        if vd.norm(across) <= 1e-8:
            across = vd.Vector([-n[1] * n[0], 1.0 - n[1] * n[1], -n[1] * n[2]])
        result = across / vd.norm(across)
    return result


@vd.func
def smooth_collision(a_kind, a_size, b_kind, b_size, b_rotation, b_origin):
    """Spheres and capsules between their axes, as the CPU closed forms: the normal, the axes' distance and the
    nearest point of each axis. Coincident axes separate along the CPU's fallback normal."""
    overlap_tolerance, progress_tolerance, flat_tolerance, epsilon = (
        tolerances()
    )
    half_a = REAL(0.0)
    if a_kind == 1:
        half_a = a_size[1]
    half_b = REAL(0.0)
    if b_kind == 1:
        half_b = b_size[1]
    end_a = vd.Vector([REAL(0.0), REAL(0.0), half_a])
    end_b = column(b_rotation, 2) * half_b
    on_a, on_b = closest_segment_points(
        -end_a, end_a, b_origin - end_b, b_origin + end_b
    )
    offset = on_a - on_b
    length = vd.norm(offset)
    normal = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
    if length > epsilon:
        normal = offset / length
    elif a_kind == 1:
        # crossing axes separate along their common perpendicular, parallel ones across their direction
        normal = any_perpendicular(2.0 * end_a, epsilon)
        across = vd.cross(2.0 * end_a, 2.0 * end_b)
        if (
            vd.max(
                vd.max(vd.abs(across[0]), vd.abs(across[1])), vd.abs(across[2])
            )
            > epsilon
        ):
            normal = unit(across)
    elif b_kind == 1:
        # the CPU finds a sphere against a capsule as the capsule against the sphere, in the capsule's frame
        normal = -column(b_rotation, 0)
    return normal, length, on_a, on_b


# ---- manifolds -------------------------------------------------------------------------------------------------------


@vd.func
def supporting_face(hulls, kind, size, hull, rotation, origin, direction):
    """The corners of the face a core turns toward `direction`: a box's face ccw seen from outside; a cylinder's cap
    as an inscribed octagon toward its axis, its side's segment across it, else its support point; a capsule's axis
    across `direction`, else its end; a sphere's center; a triangle's corners whatever the direction; a hull's first
    facet whose normal lies nearest `direction`."""
    face = vd.tensor.zeros(REAL, (FACE, 3))
    count = 1
    local = transposed_times(rotation, direction)
    if kind == 0:
        face = put3(face, 0, origin)
    elif kind == 1:
        end = column(rotation, 2) * size[1]
        if vd.abs(vd.dot(2.0 * end, direction)) <= 0.1 * vd.norm(
            2.0 * end
        ) * vd.norm(direction):
            face = put3(face, 0, origin - end)
            face = put3(face, 1, origin + end)
            count = 2
        else:
            face = put3(
                face,
                0,
                core_support(
                    hulls, kind, size, hull, rotation, origin, direction
                ),
            )
    elif kind == 2:
        axis = 0
        if vd.abs(local[1]) > vd.abs(local[axis]):
            axis = 1
        if vd.abs(local[2]) > vd.abs(local[axis]):
            axis = 2
        side = REAL(-1.0)
        if local[axis] >= 0.0:
            side = REAL(1.0)
        u = (axis + 1) % 3
        v = (axis + 2) % 3
        for k in vd.static(range(4)):
            # the corners (u, v) = (-,-), (+,-), (+,+), (-,+) run ccw about +axis; the far side runs them backwards
            su = 1.0 if k == 1 or k == 2 else -1.0
            sv = 1.0 if k >= 2 else -1.0
            corner = REAL(0.0) * local
            corner = corner.at[axis].set(side * size[axis])
            if side > 0.0:
                corner = corner.at[u].set(su * size[u])
                corner = corner.at[v].set(sv * size[v])
            else:
                corner = corner.at[u].set(sv * size[u])
                corner = corner.at[v].set(su * size[v])
            face = put3(face, k, rotation @ corner + origin)
        count = 4
    elif kind == TRIANGLE:
        face = put3(face, 0, origin)
        face = put3(
            face,
            1,
            rotation @ vd.Vector([size[0], REAL(0.0), REAL(0.0)]) + origin,
        )
        face = put3(
            face,
            2,
            rotation @ vd.Vector([size[1], size[2], REAL(0.0)]) + origin,
        )
        count = 3
    elif kind == 3:
        cosine = local[2] / vd.norm(local)
        if vd.abs(cosine) >= 0.995:
            side = REAL(-1.0)
            if cosine > 0.0:
                side = REAL(1.0)
            for k in vd.static(range(FACE)):
                angle = side * (QUARTER_PI * k)
                corner = vd.Vector(
                    [
                        size[0] * vd.cos(angle),
                        size[0] * vd.sin(angle),
                        side * size[1],
                    ]
                )
                face = put3(face, k, rotation @ corner + origin)
            count = FACE
        elif vd.abs(cosine) <= 0.1:
            radial = vd.sqrt(local[0] * local[0] + local[1] * local[1])
            x = REAL(0.0)
            y = REAL(0.0)
            if radial > 0.0:
                x = local[0] * (size[0] / radial)
                y = local[1] * (size[0] / radial)
            face = put3(
                face, 0, rotation @ vd.Vector([x, y, -size[1]]) + origin
            )
            face = put3(face, 1, rotation @ vd.Vector([x, y, size[1]]) + origin)
            count = 2
        else:
            face = put3(
                face,
                0,
                core_support(
                    hulls, kind, size, hull, rotation, origin, direction
                ),
            )
    elif kind == HULL:
        start = hulls.ranges[hull, 2]
        best = start
        best_value = vd.dot(hulls.normals[start], local)
        for i in range(hulls.ranges[hull, 3]):
            value = vd.dot(hulls.normals[start + i], local)
            if value > best_value:
                best = start + i
                best_value = value
        count = hulls.counts[best]
        for k in vd.static(range(FACE)):
            if k < count:
                face = put3(
                    face,
                    k,
                    rotation @ hulls.points[hulls.facets[best, k]] + origin,
                )
    return face, count


@vd.func
def diameter(face_a, count_a, face_b, count_b):
    low = row3(face_a, 0)
    high = low
    for i in range(count_a):
        low = vd.min(low, row3(face_a, i))
        high = vd.max(high, row3(face_a, i))
    for i in range(count_b):
        low = vd.min(low, row3(face_b, i))
        high = vd.max(high, row3(face_b, i))
    return vd.norm(high - low)


@vd.func
def polygon_normal(face, count):
    """Newell's normal, unnormalized."""
    n = REAL(0.0) * row3(face, 0)
    for i in range(count):
        n = n + vd.cross(row3(face, i), row3(face, (i + 1) % count))
    return n


@vd.func
def clip(source, count, target, origin, side):
    """The part of a polygon, segment or point where `side . (p - origin) <= 0`, into `target`."""
    kept = 0
    if count > 0 and count <= 2:
        first = row3(source, 0)
        last = row3(source, count - 1)
        f = vd.dot(side, first - origin)
        t = vd.dot(side, last - origin)
        first_in = f <= 0.0
        last_in = t <= 0.0
        if first_in:
            target = put3(target, kept, first)
            kept += 1
        if count == 2 and (
            (first_in and not last_in) or (last_in and not first_in)
        ):
            target = put3(target, kept, first + (last - first) * (f / (f - t)))
            kept += 1
        if count == 2 and last_in:
            target = put3(target, kept, last)
            kept += 1
    elif count > 2:
        for i in range(count):
            start = row3(source, i)
            end = row3(source, (i + 1) % count)
            f = vd.dot(side, start - origin)
            t = vd.dot(side, end - origin)
            start_in = f <= 0.0
            end_in = t <= 0.0
            if start_in:
                target = put3(target, kept, start)
                kept += 1
            if (start_in and not end_in) or (end_in and not start_in):
                target = put3(
                    target, kept, start + (end - start) * (f / (f - t))
                )
                kept += 1
    return target, vd.min(kept, CLIP)


@vd.func
def clip_faces(
    normal,
    face_a,
    count_a,
    face_b,
    count_b,
    margin_a,
    margin_b,
    max_distance,
    on_a,
    on_b,
    gaps,
):
    """The points of the incident face clipped to the side planes of the reference face and projected onto its plane
    along the normal, into the candidate arrays. The reference is the face more aligned with the normal; a segment
    against a segment clips to the planes through the reference's ends."""
    count = 0
    polygon_a = count_a >= 3
    polygon_b = count_b >= 3
    normal_a = normal
    if polygon_a:
        normal_a = unit(polygon_normal(face_a, count_a))
    normal_b = normal
    if polygon_b:
        normal_b = unit(polygon_normal(face_b, count_b))
    reference_is_a = polygon_a or not polygon_b
    if polygon_a and polygon_b:
        reference_is_a = vd.abs(vd.dot(normal_a, normal)) >= vd.abs(
            vd.dot(normal_b, normal)
        )
    plane = normal_b
    reference_count = count_b
    incident_count = count_a
    if reference_is_a:
        plane = normal_a
        reference_count = count_a
        incident_count = count_b
    alignment = vd.dot(plane, normal)
    if vd.abs(alignment) >= 1e-6:
        tolerance = 1e-6 * vd.max(
            diameter(face_a, count_a, face_b, count_b), 1e-12
        )
        reference = vd.tensor.zeros(REAL, (FACE, 3))
        polygon = vd.tensor.zeros(REAL, (CLIP, 3))
        spare = vd.tensor.zeros(REAL, (CLIP, 3))
        for i in range(FACE):
            if reference_is_a:
                reference = put3(reference, i, row3(face_a, i))
                polygon = put3(polygon, i, row3(face_b, i))
            else:
                reference = put3(reference, i, row3(face_b, i))
                polygon = put3(polygon, i, row3(face_a, i))
        kept = incident_count
        in_spare = False
        corner0 = row3(reference, 0)
        if reference_count >= 3:
            centroid = REAL(0.0) * corner0
            for i in range(reference_count):
                centroid = centroid + row3(reference, i) / reference_count
            # The side planes hold the normal, as Jolt's do, so a kept point projects along the normal into the face:
            # with planes square to a tilted face it would land past the face and deeper than the shapes reach.
            for i in range(reference_count):
                if kept > 0:
                    start = row3(reference, i)
                    side = vd.cross(
                        row3(reference, (i + 1) % reference_count) - start,
                        normal,
                    )
                    if vd.dot(side, centroid - start) > 0.0:
                        side = -side
                    if in_spare:
                        polygon, kept = clip(spare, kept, polygon, start, side)
                    else:
                        spare, kept = clip(polygon, kept, spare, start, side)
                    in_spare = not in_spare
        else:
            # Skew segments touch at one point, the deepest; only segments parallel across the normal touch along a
            # stretch, within the angle at which a segment is the face across the normal.
            corner1 = row3(reference, 1)
            along = corner1 - corner0
            along = along - normal * vd.dot(normal, along)
            incident_along = row3(polygon, kept - 1) - row3(polygon, 0)
            incident_along = incident_along - normal * vd.dot(
                normal, incident_along
            )
            if vd.norm(vd.cross(along, incident_along)) > 0.1 * vd.norm(
                along
            ) * vd.norm(incident_along):
                kept = 0
            elif vd.norm(along) > tolerance:
                spare, kept = clip(polygon, kept, spare, corner0, -along)
                polygon, kept = clip(spare, kept, polygon, corner1, along)
        for k in range(kept):
            point = row3(polygon, k)
            if in_spare:
                point = row3(spare, k)
            t = vd.dot(corner0 - point, plane) / alignment
            on_reference = point + t * normal
            point_a = point
            point_b = on_reference
            distance = -t - margin_a - margin_b
            if reference_is_a:
                point_a = on_reference
                point_b = point
                distance = t - margin_a - margin_b
            if distance <= max_distance and count < CLIP:
                on_a = put3(on_a, count, point_a - margin_a * normal)
                on_b = put3(on_b, count, point_b + margin_b * normal)
                gaps = gaps.at[count].set(distance)
                count += 1
    return on_a, on_b, gaps, count


@vd.func
def reduce(normal, on_b, gaps, count):
    """The candidates kept, at most four: the deepest, the one farthest from it, then the two spanning the largest
    area on either side of the line between them (Jolt's `PruneContactPoints` without its rotation weighting)."""
    chosen = vd.Vector([0, 1, 2, 3])
    kept = count
    if count > MANIFOLD_POINTS:
        deepest = 0
        for i in range(count):
            if gaps[i] < gaps[deepest]:
                deepest = i
        b_deepest = row3(on_b, deepest)
        origin = b_deepest - normal * vd.dot(normal, b_deepest)
        far = deepest
        far_gap = REAL(0.0)
        for i in range(count):
            b_point = row3(on_b, i)
            offset = b_point - normal * vd.dot(normal, b_point) - origin
            if vd.dot(offset, offset) > far_gap:
                far = i
                far_gap = vd.dot(offset, offset)
        b_far = row3(on_b, far)
        line = b_far - normal * vd.dot(normal, b_far) - origin
        left = -1
        right = -1
        left_area = REAL(0.0)
        right_area = REAL(0.0)
        for i in range(count):
            if i != deepest and i != far:
                b_point = row3(on_b, i)
                value = vd.dot(
                    vd.cross(
                        line,
                        b_point - normal * vd.dot(normal, b_point) - origin,
                    ),
                    normal,
                )
                if value > 0.0 and (left < 0 or value > left_area):
                    left = i
                    left_area = value
                if value < 0.0 and (right < 0 or value < right_area):
                    right = i
                    right_area = value
        chosen = chosen.at[0].set(deepest)
        kept = 1
        if far != deepest:
            chosen = chosen.at[kept].set(far)
            kept += 1
        if left >= 0:
            chosen = chosen.at[kept].set(left)
            kept += 1
        if right >= 0:
            chosen = chosen.at[kept].set(right)
            kept += 1
    return chosen, kept


@vd.func
def plane_contact(
    hulls,
    a_kind,
    a_size,
    a_hull,
    a_margin,
    b_rotation,
    b_origin,
    max_distance,
    on_a,
    on_b,
    gaps,
):
    """A against the solid below plane B, as the geometry library's plane `contacts`: A's point deepest below the plane
    decides the distance, and the points of the face A turns toward the plane within `max_distance` are kept, with
    the deepest point when none reaches as deep. The normal is the plane's."""
    up = column(b_rotation, 2)
    identity = vd.tensor.eye(REAL, 3)
    zero = REAL(0.0) * b_origin
    deepest = (
        core_support(hulls, a_kind, a_size, a_hull, identity, zero, -up)
        - a_margin * up
    )
    found = vd.dot(deepest - b_origin, up)
    count = 0
    if found <= max_distance:
        face, face_count = supporting_face(
            hulls, a_kind, a_size, a_hull, identity, zero, -up
        )
        for i in range(face_count):
            point = row3(face, i) - a_margin * up
            gap = vd.dot(point - b_origin, up)
            if gap <= max_distance:
                on_a = put3(on_a, count, point)
                on_b = put3(on_b, count, point - gap * up)
                gaps = gaps.at[count].set(gap)
                count += 1
        tolerance = 1e-6 * vd.max(diameter(face, face_count, face, 0), 1e-12)
        least = REAL(FAR)
        for i in range(count):
            least = vd.min(least, gaps[i])
        if count == 0 or least > found + tolerance:
            on_a = put3(on_a, count, deepest)
            on_b = put3(on_b, count, deepest - found * up)
            gaps = gaps.at[count].set(found)
            count += 1
    return up, found, on_a, on_b, gaps, count


@vd.func
def triangle_corner(size, k):
    corner = vd.Vector([size[1], size[2], REAL(0.0)])
    if k == 0:
        corner = REAL(0.0) * corner
    elif k == 1:
        corner = vd.Vector([size[0], REAL(0.0), REAL(0.0)])
    return corner


@vd.func
def on_inactive_feature(size, edges, point):
    """Whether `point`, in a triangle's own frame, lies on a corner or an edge whose normal no contact may take: the
    geometry library's feature of GJK's final simplex, found here from where the point lies."""
    scale = vd.max(size[0], vd.sqrt(size[1] * size[1] + size[2] * size[2]))
    tolerance = REAL(1e-9) * scale
    if PRECISE == 0:
        tolerance = REAL(1e-5) * scale
    vertex = -1
    for k in vd.static(range(3)):
        if (
            vertex < 0
            and vd.norm(point - triangle_corner(size, k)) <= tolerance
        ):
            vertex = k
    edge = -1
    if vertex < 0:
        for k in vd.static(range(3)):
            start = triangle_corner(size, k)
            along = triangle_corner(size, (k + 1) % 3) - start
            t = vd.clamp(
                vd.dot(point - start, along) / vd.dot(along, along), 0.0, 1.0
            )
            if edge < 0 and vd.norm(point - start - t * along) <= tolerance:
                edge = k
    inactive = False
    if vertex >= 0:
        # a corner is active when either edge meeting it is
        inactive = ((edges >> vertex) & 1) == 0 and (
            (edges >> ((vertex + 2) % 3)) & 1
        ) == 0
    elif edge >= 0:
        inactive = ((edges >> edge) & 1) == 0
    return inactive


@vd.func
def over_face(size, point):
    """Whether `point`, in a triangle's own frame, lies over or under the face rather than past a side."""
    turns = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
    for k in vd.static(range(3)):
        start = triangle_corner(size, k)
        along = triangle_corner(size, (k + 1) % 3) - start
        turns = turns.at[k].set(
            along[0] * (point[1] - start[1]) - along[1] * (point[0] - start[0])
        )
    return (turns[0] >= 0.0 and turns[1] >= 0.0 and turns[2] >= 0.0) or (
        turns[0] <= 0.0 and turns[1] <= 0.0 and turns[2] <= 0.0
    )


@vd.func
def trilinear(samples, base, side_x, side_y, cx, cy, cz, t, cell):
    """The trilinear value and gradient in the cell at corner (cx, cy, cz), `t` the point's fractions in it, of a grid
    from `samples[base]` of `side_x` by `side_y` corners per layer, x fastest, with cells of side `cell`."""
    value = REAL(0.0)
    slope = REAL(0.0) * t
    for dz in vd.static(range(2)):
        for dy in vd.static(range(2)):
            for dx in vd.static(range(2)):
                v = samples[
                    base + (cx + dx) + side_x * ((cy + dy) + side_y * (cz + dz))
                ]
                # 1 - t for the lower corner and t for the upper one; the slope's sign likewise.
                wx = (1 - dx) + (2 * dx - 1) * t[0]
                wy = (1 - dy) + (2 * dy - 1) * t[1]
                wz = (1 - dz) + (2 * dz - 1) * t[2]
                value += v * wx * wy * wz
                slope += v * vd.Vector(
                    [
                        (2 * dx - 1) * wy * wz,
                        wx * (2 * dy - 1) * wz,
                        wx * wy * (2 * dz - 1),
                    ]
                )
    return value, slope / cell


@vd.func
def sdf_sample(sdfs, sdf, point):
    """Field `sdf`'s distance at `point` in its frame and the distance's gradient, as `SparseSdf.sample`: a stored
    brick's samples, else the coarse grid's, and past the box the box's nearest point plus the distance to it."""
    frame = sdfs.frames[sdf]
    h = frame[3]
    nx = sdfs.ranges[sdf, SDF_BRICKS]
    ny = sdfs.ranges[sdf, SDF_BRICKS + 1]
    nz = sdfs.ranges[sdf, SDF_BRICKS + 2]
    u = (point - frame[0:3]) / h
    clamped = vd.Vector(
        [
            vd.clamp(u[0], REAL(0.0), REAL(nx * BRICK)),
            vd.clamp(u[1], REAL(0.0), REAL(ny * BRICK)),
            vd.clamp(u[2], REAL(0.0), REAL(nz * BRICK)),
        ]
    )
    away = (u - clamped) * h
    bx = vd.min(vd.i32(vd.floor(clamped[0] / BRICK)), nx - 1)
    by = vd.min(vd.i32(vd.floor(clamped[1] / BRICK)), ny - 1)
    bz = vd.min(vd.i32(vd.floor(clamped[2] / BRICK)), nz - 1)
    entry = sdfs.index[sdfs.ranges[sdf, SDF_INDEX] + bx + nx * (by + ny * bz)]
    base = sdfs.ranges[sdf, SDF_COARSE]
    side_x = nx + 1
    side_y = ny + 1
    cells_x = nx
    cells_y = ny
    cells_z = nz
    cell = h * BRICK
    at = clamped / BRICK
    if entry >= 0:
        base = entry
        side_x = SAMPLES
        side_y = SAMPLES
        cells_x = BRICK
        cells_y = BRICK
        cells_z = BRICK
        cell = h
        at = clamped - vd.Vector(
            [REAL(bx * BRICK), REAL(by * BRICK), REAL(bz * BRICK)]
        )
    cx = vd.clamp(vd.i32(vd.floor(at[0])), 0, cells_x - 1)
    cy = vd.clamp(vd.i32(vd.floor(at[1])), 0, cells_y - 1)
    cz = vd.clamp(vd.i32(vd.floor(at[2])), 0, cells_z - 1)
    t = at - vd.Vector([REAL(cx), REAL(cy), REAL(cz)])
    distance, gradient = trilinear(
        sdfs.samples, base, side_x, side_y, cx, cy, cz, t, cell
    )
    outside = vd.norm(away)
    if outside > 0.0:
        distance = distance + outside
        gradient = away / outside
    return distance, gradient


@vd.func
def manifold_normal(points, pair):
    record = points[pair * MANIFOLD_POINTS]
    return record[POINT_NORMAL : POINT_NORMAL + 3]


@vd.func
def shape_pose(shapes, q, row):
    geometry = shapes.geometry[row]
    rotation = quaternion_matrix(geometry[6:10])
    center = geometry[3:6]
    body = shapes.body[row]
    if body >= 0:
        pose = q[body]
        body_rotation = quaternion_matrix(pose[0:4])
        center = pose[4:7] + body_rotation @ center
        rotation = body_rotation @ rotation
    return rotation, center


@vd.func
def surface_speed(shapes, q, v, row):
    """A bound on how fast shape row `row`'s surface moves: its center's speed plus its body's spin times its reach
    (`shape_extent`); 0 for a static shape or a mesh triangle (`row` < 0)."""
    speed = REAL(0.0)
    if row >= 0:
        body = shapes.body[row]
        if body >= 0:
            geometry = shapes.geometry[row]
            body_rotation = quaternion_matrix(q[body][0:4])
            offset = body_rotation @ geometry[3:6]
            twist = v[body]
            spin = twist[0:3]
            unused_extent, reach = shape_extent(
                shapes.kind[row],
                geometry[0:3],
                body_rotation @ quaternion_matrix(geometry[6:10]),
            )
            speed = (
                vd.norm(twist[3:6] + vd.cross(spin, offset))
                + vd.norm(spin) * reach
            )
    return speed


@vd.func
def speculative_limit(shapes, q, v, settings, a, b):
    """The farthest gap at which pair (a, b) keeps a point: what the pair may close over the substep, at least
    `MARGIN_SPEED` times it, so a pair closing faster than that still meets within the substep it would pass in."""
    closing = surface_speed(shapes, q, v, a) + surface_speed(shapes, q, v, b)
    return settings[SET_STEP] * vd.max(REAL(MARGIN_SPEED), closing)


# ---- kernels ---------------------------------------------------------------------------------------------------------


@vd.kernel(workgroup_size=(LANES, 1, 1))
def pair_kinds(
    shapes: ShapeRows,
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    keys: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    values: vd.TensorView[vd.u32, (vd.dyn,), vd.write],
    capacity: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each pair slot's sort key, its two shapes' kinds, and `NO_PAIR` past the written pairs."""
    p = gid[0]
    if p < capacity:
        key = vd.u32(NO_PAIR)
        if p < pair_counts[0]:
            pair = pairs[p]
            a_kind = shapes.kind[pair[0]]
            b_kind = TRIANGLE
            if pair[1] >= 0:
                b_kind = shapes.kind[pair[1]]
            key = vd.u32(a_kind * 16 + b_kind)
            if a_kind == SDF:
                key = vd.u32(SDF_KEY + b_kind)
            elif b_kind == SDF:
                key = vd.u32(SDF_KEY + a_kind)
        keys[p] = key
        values[p] = p


@vd.kernel(workgroup_size=(LANES, 1, 1))
def pair_contacts(
    shapes: ShapeRows,
    surfaces: SurfaceTriangles,
    hulls: HullTable,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    contact_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    contact_points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The manifold of the pair at sorted position p, found in A's frame and written along world axes."""
    p = gid[0]
    if p < pair_counts[0]:
        pair = vd.i32(order[p])
        a = pairs[pair, 0]
        b = pairs[pair, 1]
        a_kind = shapes.kind[a]
        a_size = shapes.geometry[a][0:3]
        a_hull = shapes.hull[a]
        a_rotation, a_center = shape_pose(shapes, q, a)
        b_kind = TRIANGLE
        b_size = REAL(0.0) * a_size
        b_hull = -1
        b_world_rotation = vd.tensor.eye(REAL, 3)
        b_center = REAL(0.0) * a_center
        edges = 0
        if b >= 0:
            b_kind = shapes.kind[b]
            b_size = shapes.geometry[b][0:3]
            b_hull = shapes.hull[b]
            b_world_rotation, b_center = shape_pose(shapes, q, b)
        else:
            triangle = surfaces.geometry[-2 - b]
            b_size = triangle[0:3]
            b_world_rotation = quaternion_matrix(triangle[6:10])
            b_center = triangle[3:6]
            edges = surfaces.edges[-2 - b]
        b_rotation = transposed_product(a_rotation, b_world_rotation)
        b_origin = transposed_times(a_rotation, b_center - a_center)
        a_margin = margin(a_kind, a_size)
        b_margin = margin(b_kind, b_size)
        max_distance = speculative_limit(shapes, q, v, settings, a, b)
        identity = vd.tensor.eye(REAL, 3)
        zero = REAL(0.0) * b_origin
        on_a = vd.tensor.zeros(REAL, (CANDIDATES, 3))
        on_b = vd.tensor.zeros(REAL, (CANDIDATES, 3))
        gaps = vd.tensor.zeros(REAL, (CANDIDATES,))
        count = 0
        normal = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
        chosen = vd.Vector([0, 1, 2, 3])
        kept = 0
        # An SDF pair's points are `sdf_contacts`'; its manifold slots stay empty.
        if a_kind != SDF and b_kind != SDF:
            if b_kind == PLANE:
                normal, found, on_a, on_b, gaps, count = plane_contact(
                    hulls,
                    a_kind,
                    a_size,
                    a_hull,
                    a_margin,
                    b_rotation,
                    b_origin,
                    max_distance,
                    on_a,
                    on_b,
                    gaps,
                )
            else:
                core_distance = REAL(0.0)
                core_a = zero
                core_b = zero
                if a_kind <= 1 and b_kind <= 1:
                    normal, core_distance, core_a, core_b = smooth_collision(
                        a_kind, a_size, b_kind, b_size, b_rotation, b_origin
                    )
                else:
                    normal, core_distance, core_a, core_b = convex_collision(
                        hulls,
                        a_kind,
                        a_size,
                        a_hull,
                        b_kind,
                        b_size,
                        b_hull,
                        b_rotation,
                        b_origin,
                    )
                found = core_distance - a_margin - b_margin
                if b_kind == TRIANGLE and found <= max_distance:
                    face_normal = column(b_rotation, 2)
                    # A surface is solid behind its triangles. A core that has sunk past a face's plane (a soft
                    # contact deeper than A's margin) finds the face from behind, and GJK's normal would pull it
                    # further in.
                    behind = vd.dot(normal, face_normal) < 0.0
                    if behind or on_inactive_feature(
                        b_size,
                        edges,
                        transposed_times(b_rotation, core_b - b_origin),
                    ):
                        # Across an inactive edge the surface is flat or concave, so A touches the face beside it
                        # too: the face's normal, measured from A's point deepest along it.
                        normal = face_normal
                        core_a = core_support(
                            hulls,
                            a_kind,
                            a_size,
                            a_hull,
                            identity,
                            zero,
                            -normal,
                        )
                        found = vd.dot(
                            core_a - a_margin * normal - b_origin, normal
                        )
                        core_b = core_a - (a_margin + found) * normal
                        # Behind the plane but past the face, the neighboring face answers.
                        if behind and not over_face(
                            b_size,
                            transposed_times(b_rotation, core_b - b_origin),
                        ):
                            found = REAL(FAR)
                if found <= max_distance:
                    face_a, count_a = supporting_face(
                        hulls, a_kind, a_size, a_hull, identity, zero, -normal
                    )
                    face_b, count_b = supporting_face(
                        hulls,
                        b_kind,
                        b_size,
                        b_hull,
                        b_rotation,
                        b_origin,
                        normal,
                    )
                    if count_a >= 2 and count_b >= 2:
                        on_a, on_b, gaps, count = clip_faces(
                            normal,
                            face_a,
                            count_a,
                            face_b,
                            count_b,
                            a_margin,
                            b_margin,
                            max_distance,
                            on_a,
                            on_b,
                            gaps,
                        )
                    tolerance = 1e-6 * vd.max(
                        diameter(face_a, count_a, face_b, count_b), 1e-12
                    )
                    deepest = REAL(FAR)
                    for i in range(count):
                        deepest = vd.min(deepest, gaps[i])
                    if count == 0 or deepest > found + tolerance:
                        on_a = put3(on_a, count, core_a - a_margin * normal)
                        on_b = put3(on_b, count, core_b + b_margin * normal)
                        gaps = gaps.at[count].set(found)
                        count += 1
            chosen, kept = reduce(normal, on_b, gaps, count)
        world_normal = a_rotation @ normal
        # `order` is a permutation, so each pair's slots have one writer.
        for k in vd.static(range(MANIFOLD_POINTS)):
            slot = pair * MANIFOLD_POINTS + k
            owner = -1
            if k < kept:
                owner = pair
                index = chosen[k]
                witness_a = a_rotation @ row3(on_a, index) + a_center
                witness_b = a_rotation @ row3(on_b, index) + a_center
                for e in vd.static(range(3)):
                    vd.scatter(contact_points, (slot, e), witness_a[e])
                    vd.scatter(contact_points, (slot, 3 + e), witness_b[e])
                    vd.scatter(
                        contact_points,
                        (slot, POINT_NORMAL + e),
                        world_normal[e],
                    )
                vd.scatter(contact_points, (slot, 6), gaps[index])
            vd.scatter(contact_slots, (slot,), owner)
        vd.scatter(contact_counts, (pair,), kept)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def merge_surfaces(
    owners: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contact_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    contact_points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.read_write],
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Merges a shape's manifolds against the triangles of one mesh whose normals agree, as the geometry library's
    `merge`, so a shape lying across coplanar triangles gets one manifold. The broadphase writes a dynamic shape's pairs
    contiguously, so the lane at the first of them owns all their slots, and walks them in pair order: each manifold
    joins the first earlier one that agrees, adding the points it does not share, then keeps four. A manifold's
    points share its normal, so its first point's is the manifold's."""
    p = gid[0]
    written = vd.i32(pair_counts[0])
    if vd.i32(p) < written:
        start = vd.i32(p)
        a = pairs[start, 0]
        first = True
        if start > 0:
            first = pairs[start - 1, 0] != a
        if first:
            q = start
            while q < written and pairs[q, 0] == a:
                leaf = pairs[q, 1]
                if leaf < -1 and contact_counts[q] > 0:
                    owner = owners[-2 - leaf]
                    normal = manifold_normal(contact_points, q)
                    into = -1
                    r = start
                    while r < q and into < 0:
                        other = pairs[r, 1]
                        if other < -1 and contact_counts[r] > 0:
                            agree = (
                                vd.dot(
                                    manifold_normal(contact_points, r), normal
                                )
                                >= SAME_NORMAL
                            )
                            if owners[-2 - other] == owner and agree:
                                into = r
                        r += 1
                    if into >= 0:
                        on_a = vd.tensor.zeros(REAL, (2 * MANIFOLD_POINTS, 3))
                        on_b = vd.tensor.zeros(REAL, (2 * MANIFOLD_POINTS, 3))
                        gaps = vd.tensor.zeros(REAL, (2 * MANIFOLD_POINTS,))
                        count = contact_counts[into]
                        for k in vd.static(range(MANIFOLD_POINTS)):
                            if k < count:
                                point = contact_points[
                                    into * MANIFOLD_POINTS + k
                                ]
                                on_a = put3(on_a, k, point[0:3])
                                on_b = put3(on_b, k, point[3:6])
                                gaps = gaps.at[k].set(point[6])
                        for k in vd.static(range(MANIFOLD_POINTS)):
                            if k < contact_counts[q]:
                                point = contact_points[q * MANIFOLD_POINTS + k]
                                known = False
                                for i in range(count):
                                    old = row3(on_a, i)
                                    scale = vd.max(
                                        1.0,
                                        vd.max(
                                            vd.max(
                                                vd.abs(old[0]), vd.abs(old[1])
                                            ),
                                            vd.abs(old[2]),
                                        ),
                                    )
                                    known = (
                                        known
                                        or vd.norm(old - point[0:3])
                                        <= 1e-6 * scale
                                    )
                                if not known:
                                    on_a = put3(on_a, count, point[0:3])
                                    on_b = put3(on_b, count, point[3:6])
                                    gaps = gaps.at[count].set(point[6])
                                    count += 1
                        into_normal = manifold_normal(contact_points, into)
                        chosen, kept = reduce(into_normal, on_a, gaps, count)
                        for k in vd.static(range(MANIFOLD_POINTS)):
                            slot = into * MANIFOLD_POINTS + k
                            taken = -1
                            if k < kept:
                                taken = into
                                index = chosen[k]
                                witness_a = row3(on_a, index)
                                witness_b = row3(on_b, index)
                                for e in vd.static(range(3)):
                                    vd.scatter(
                                        contact_points, (slot, e), witness_a[e]
                                    )
                                    vd.scatter(
                                        contact_points,
                                        (slot, 3 + e),
                                        witness_b[e],
                                    )
                                    vd.scatter(
                                        contact_points,
                                        (slot, POINT_NORMAL + e),
                                        into_normal[e],
                                    )
                                vd.scatter(
                                    contact_points, (slot, 6), gaps[index]
                                )
                            vd.scatter(contact_slots, (slot,), taken)
                            vd.scatter(
                                contact_slots, (q * MANIFOLD_POINTS + k,), -1
                            )
                        vd.scatter(contact_counts, (into,), kept)
                        vd.scatter(contact_counts, (q,), 0)
                q += 1


# ---- SDF pairs -------------------------------------------------------------------------------------------------------


@vd.func
def lower_bound(keys, count, key):
    """The first index below `count` whose key is not below `key`, in ascending `keys`."""
    low = 0
    high = count
    while low < high:
        middle = (low + high) // 2
        if keys[middle] < key:
            low = middle + 1
        else:
            high = middle
    return low


@vd.func
def axis_signs(point):
    signs = vd.Vector([REAL(1.0), REAL(1.0), REAL(1.0)])
    for e in vd.static(range(3)):
        if point[e] < 0.0:
            signs = signs.at[e].set(REAL(-1.0))
    return signs


@vd.func
def triangle_distance(size, edges, point):
    """The distance above a triangle in its frame and its gradient, and whether the triangle answers: a point over
    the face takes the face's normal, and one past a side the direction from its nearest point there, unless it lies
    below the face's plane or nearest an inactive edge, where a neighbor's face answers."""
    flat = vd.Vector([point[0], point[1], REAL(0.0)])
    nearest = flat
    nearest_gap = REAL(FAR)
    for k in vd.static(range(3)):
        start = triangle_corner(size, k)
        along = triangle_corner(size, (k + 1) % 3) - start
        t = vd.clamp(
            vd.dot(flat - start, along) / vd.dot(along, along), 0.0, 1.0
        )
        on_edge = start + t * along
        gap = vd.norm(flat - on_edge)
        if gap < nearest_gap:
            nearest = on_edge
            nearest_gap = gap
    inside = over_face(size, point)
    distance = point[2]
    gradient = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
    valid = True
    if not inside:
        offset = point - nearest
        distance = vd.norm(offset)
        if distance > 0.0:
            gradient = offset / distance
        valid = point[2] >= 0.0 and not on_inactive_feature(
            size, edges, nearest
        )
    return distance, gradient, valid


@vd.func
def shape_distance(hulls, sdfs, kind, size, hull, sdf, edges, point):
    """The distance from shape B's surface at `point` in B's frame, negative inside, its gradient, and whether B
    answers there (`triangle_distance`). The distance never exceeds the true one by more than a field's error, so it
    bounds a chunk's: a hull's is its largest facet plane distance."""
    distance = REAL(0.0)
    gradient = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
    valid = True
    if kind == 0:
        length = vd.norm(point)
        distance = length - size[0]
        if length > 0.0:
            gradient = point / length
    elif kind == 1:
        offset = point - vd.Vector(
            [REAL(0.0), REAL(0.0), vd.clamp(point[2], -size[1], size[1])]
        )
        length = vd.norm(offset)
        distance = length - size[0]
        if length > 0.0:
            gradient = offset / length
    elif kind == 2:
        signs = axis_signs(point)
        q = vd.abs(point) - size
        out = vd.max(q, REAL(0.0) * q)
        outside = vd.norm(out)
        if outside > 0.0:
            distance = outside
            gradient = signs * out / outside
        else:
            axis = 0
            if q[1] > q[axis]:
                axis = 1
            if q[2] > q[axis]:
                axis = 2
            distance = q[axis]
            gradient = (REAL(0.0) * point).at[axis].set(signs[axis])
    elif kind == 3:
        radial = vd.sqrt(point[0] * point[0] + point[1] * point[1])
        across = vd.Vector([REAL(1.0), REAL(0.0), REAL(0.0)])
        if radial > 0.0:
            across = vd.Vector(
                [point[0] / radial, point[1] / radial, REAL(0.0)]
            )
        up = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
        if point[2] < 0.0:
            up = -up
        side = radial - size[0]
        cap = vd.abs(point[2]) - size[1]
        if side > 0.0 or cap > 0.0:
            out_side = vd.max(side, REAL(0.0))
            out_cap = vd.max(cap, REAL(0.0))
            distance = vd.sqrt(out_side * out_side + out_cap * out_cap)
            gradient = (out_side * across + out_cap * up) / distance
        elif side > cap:
            distance = side
            gradient = across
        else:
            distance = cap
            gradient = up
    elif kind == PLANE:
        distance = point[2]
    elif kind == TRIANGLE:
        distance, gradient, valid = triangle_distance(size, edges, point)
    elif kind == HULL:
        start = hulls.ranges[hull, 2]
        distance = REAL(-FAR)
        for i in range(hulls.ranges[hull, 3]):
            facet_normal = hulls.normals[start + i]
            value = vd.dot(
                facet_normal, point - hulls.points[hulls.facets[start + i, 0]]
            )
            if value > distance:
                distance = value
                gradient = facet_normal
    elif kind == SDF:
        # A trilinear field's gradient is not unit length off the faces, and vanishes where the field is flat.
        distance, gradient = sdf_sample(sdfs, sdf, point)
        valid = vd.norm(gradient) > 0.0
        gradient = unit(gradient)
    return distance, gradient, valid


@vd.func
def probe_count(hulls, kind, hull):
    """The points of a convex shape B that probe a field: what the field's own surface points may miss, B's corners
    and edges where it is sharper than the field's sampling."""
    count = 0
    if kind == 0:
        count = 1
    elif kind == 1:
        count = CAPSULE_PROBES
    elif kind == 2:
        count = 26
    elif kind == 3:
        count = 2 * CYLINDER_RIM + 2
    elif kind == TRIANGLE:
        count = 7
    elif kind == HULL:
        count = hulls.ranges[hull, 1]
    return count


@vd.func
def probe(hulls, kind, size, hull, i):
    """Probe `i` of a convex shape in its frame and the margin the shape grows it by: a sphere's center, points along
    a capsule's axis, a box's corners, edge midpoints and face centers, a cylinder's rims and cap centers, a
    triangle's corners, edge midpoints and center, a hull's points."""
    point = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
    grown = REAL(0.0)
    if kind == 0:
        grown = size[0]
    elif kind == 1:
        point = vd.Vector(
            [
                REAL(0.0),
                REAL(0.0),
                size[1] * (REAL(2 * i) / REAL(CAPSULE_PROBES - 1) - 1.0),
            ]
        )
        grown = size[0]
    elif kind == 2:
        # the 27 points of a 3 x 3 x 3 grid over the box but its center
        j = i
        if i >= 13:
            j = i + 1
        point = (
            vd.Vector(
                [REAL(j % 3 - 1), REAL((j // 3) % 3 - 1), REAL(j // 9 - 1)]
            )
            * size
        )
    elif kind == 3:
        z = size[1]
        if i % 2 == 1:
            z = -z
        point = vd.Vector([REAL(0.0), REAL(0.0), z])
        if i < 2 * CYLINDER_RIM:
            angle = REAL(i // 2) * REAL(2.0 * 3.141592653589793 / CYLINDER_RIM)
            point = vd.Vector(
                [size[0] * vd.cos(angle), size[0] * vd.sin(angle), z]
            )
    elif kind == TRIANGLE:
        if i < 3:
            point = triangle_corner(size, i)
        elif i < 6:
            point = 0.5 * (
                triangle_corner(size, i - 3)
                + triangle_corner(size, (i - 2) % 3)
            )
        else:
            point = (triangle_corner(size, 1) + triangle_corner(size, 2)) / 3.0
    elif kind == HULL:
        point = hulls.points[hulls.ranges[hull, 0] + i]
    return point, grown


@vd.func
def normal_bin(normal):
    axis = 0
    if vd.abs(normal[1]) > vd.abs(normal[axis]):
        axis = 1
    if vd.abs(normal[2]) > vd.abs(normal[axis]):
        axis = 2
    bin = 2 * axis
    if normal[axis] < 0.0:
        bin += 1
    return bin


@vd.func
def sdf_candidate(
    hulls,
    sdfs,
    sdf,
    point_count,
    kind,
    size,
    hull,
    other_sdf,
    edges,
    rotation,
    origin,
    limit,
    id,
):
    """Candidate `id` of an SDF pair in the field shape's frame, the other shape placed by `rotation` and `origin`:
    whether it is a point within `limit`, its distance, its witness on the field's shape and its normal from the
    other shape toward the field's. Ids below `point_count` are the field's surface points, measured against the
    other shape; the rest the other shape's surface points or probes, measured against the field."""
    valid = False
    distance = REAL(FAR)
    witness = REAL(0.0) * origin
    normal = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
    if id < point_count:
        point = sdfs.points[sdfs.ranges[sdf, SDF_POINTS] + id]
        found, gradient, answers = shape_distance(
            hulls,
            sdfs,
            kind,
            size,
            hull,
            other_sdf,
            edges,
            transposed_times(rotation, point - origin),
        )
        if answers and found <= limit:
            valid = True
            distance = found
            witness = point
            normal = rotation @ gradient
    else:
        core = REAL(0.0) * origin
        grown = REAL(0.0)
        if kind == SDF:
            core = sdfs.points[
                sdfs.ranges[other_sdf, SDF_POINTS] + id - point_count
            ]
        else:
            core, grown = probe(hulls, kind, size, hull, id - point_count)
        point = rotation @ core + origin
        found, gradient = sdf_sample(sdfs, sdf, point)
        if found - grown <= limit and vd.norm(gradient) > 0.0:
            valid = True
            distance = found - grown
            witness = point - found * unit(gradient)
            normal = -unit(gradient)
    return valid, distance, witness, normal


@vd.func
def sdf_items(hulls, sdfs, sdf, kind, hull, other_sdf):
    """An SDF pair's work items: the field's chunks, then the other field's chunks or the other shape's probes."""
    items = (sdfs.ranges[sdf, SDF_POINT_COUNT] + POINT_CHUNK - 1) // POINT_CHUNK
    if kind == SDF:
        items += (
            sdfs.ranges[other_sdf, SDF_POINT_COUNT] + POINT_CHUNK - 1
        ) // POINT_CHUNK
    elif kind != PLANE:
        items += probe_count(hulls, kind, hull)
    return items


@vd.func
def sdf_item(
    hulls,
    sdfs,
    sdf,
    point_count,
    kind,
    size,
    hull,
    other_sdf,
    edges,
    rotation,
    origin,
    limit,
    item,
):
    """The candidate ids `[first, last)` of work item `item`, none when its chunk's sphere lies farther than `limit`
    from the other shape. A field's coarse grid is exact only at its corners, so a chunk's bound against a field
    widens by a brick."""
    chunks = (point_count + POINT_CHUNK - 1) // POINT_CHUNK
    first = 0
    last = 0
    if item < chunks:
        chunk = sdfs.chunks[sdfs.ranges[sdf, SDF_CHUNKS] + item]
        reach, reach_gradient, reach_valid = shape_distance(
            hulls,
            sdfs,
            kind,
            size,
            hull,
            other_sdf,
            edges,
            transposed_times(rotation, chunk[0:3] - origin),
        )
        slack = REAL(0.0)
        if kind == SDF:
            slack = REAL(BRICK) * sdfs.frames[other_sdf][3]
        if reach - chunk[3] <= limit + slack:
            first = item * POINT_CHUNK
            last = vd.min(first + POINT_CHUNK, point_count)
    elif kind == SDF:
        j = item - chunks
        chunk = sdfs.chunks[sdfs.ranges[other_sdf, SDF_CHUNKS] + j]
        reach, reach_gradient = sdf_sample(
            sdfs, sdf, rotation @ chunk[0:3] + origin
        )
        slack = REAL(BRICK) * sdfs.frames[sdf][3]
        if reach - chunk[3] <= limit + slack:
            first = point_count + j * POINT_CHUNK
            last = point_count + vd.min(
                (j + 1) * POINT_CHUNK, sdfs.ranges[other_sdf, SDF_POINT_COUNT]
            )
    else:
        first = point_count + item - chunks
        last = first + 1
    return first, last


@vd.func
def anchor_row(deepest, first, axis, foot, line, least):
    return vd.Vector(
        [
            REAL(deepest),
            REAL(first),
            axis[0],
            axis[1],
            axis[2],
            foot[0],
            foot[1],
            foot[2],
            line[0],
            line[1],
            line[2],
            least,
        ]
    )


@vd.func
def world_point(
    field_rotation, field_center, witness, normal, distance, flipped
):
    """A point of an SDF pair in the field shape's frame, its witness on the field's shape, as world witnesses on A
    and on B and the normal from B toward A."""
    on_field = field_rotation @ witness + field_center
    world_normal = field_rotation @ normal
    on_other = on_field - distance * world_normal
    witness_a = on_field
    witness_b = on_other
    if flipped:
        witness_a = on_other
        witness_b = on_field
        world_normal = -world_normal
    return witness_a, witness_b, world_normal


@vd.func
def hydro_cell(
    hulls,
    sdfs,
    sdf,
    kind,
    size,
    hull,
    other_sdf,
    rotation,
    origin,
    slope_a,
    slope_b,
    limit,
    item,
):
    """Cell `item` of field `sdf`'s bricks, brick by brick and x fastest in each, as a hydroelastic pair's work item:
    whether it is live, its low corner in the field's frame, its side, and per corner (x fastest) the pressure
    `slope (-d)` of the field's shape and of the other's. A live cell's brick is stored and within reach of the other
    shape, every corner's distance answers, and the pressures' difference changes sign over its corners. A field's
    stored samples are exact, so the field's own pressure takes them rather than its trilinear sample."""
    frame = sdfs.frames[sdf]
    h = frame[3]
    nx = sdfs.ranges[sdf, SDF_BRICKS]
    ny = sdfs.ranges[sdf, SDF_BRICKS + 1]
    brick = item // BRICK_CELLS
    cell = item % BRICK_CELLS
    bx = brick % nx
    by = (brick // nx) % ny
    bz = brick // (nx * ny)
    cx = cell % BRICK
    cy = (cell // BRICK) % BRICK
    cz = cell // (BRICK * BRICK)
    low = frame[0:3] + h * vd.Vector(
        [REAL(bx * BRICK + cx), REAL(by * BRICK + cy), REAL(bz * BRICK + cz)]
    )
    pa = vd.tensor.zeros(REAL, (8,))
    pb = vd.tensor.zeros(REAL, (8,))
    entry = sdfs.index[sdfs.ranges[sdf, SDF_INDEX] + brick]
    live = entry >= 0
    if live:
        span = REAL(BRICK) * h
        center = frame[0:3] + span * vd.Vector(
            [REAL(bx) + 0.5, REAL(by) + 0.5, REAL(bz) + 0.5]
        )
        reach, reach_gradient, reach_valid = shape_distance(
            hulls,
            sdfs,
            kind,
            size,
            hull,
            other_sdf,
            0,
            transposed_times(rotation, center - origin),
        )
        slack = REAL(0.0)
        if kind == SDF:
            slack = REAL(BRICK) * sdfs.frames[other_sdf][3]
        live = reach - HALF_DIAGONAL * span <= limit + slack
    if live:
        above = 0
        for corner in vd.static(range(8)):
            dx = corner % 2
            dy = (corner // 2) % 2
            dz = corner // 4
            sample = sdfs.samples[
                entry + (cx + dx) + SAMPLES * ((cy + dy) + SAMPLES * (cz + dz))
            ]
            point = low + h * vd.Vector([REAL(dx), REAL(dy), REAL(dz)])
            distance, gradient, answers = shape_distance(
                hulls,
                sdfs,
                kind,
                size,
                hull,
                other_sdf,
                0,
                transposed_times(rotation, point - origin),
            )
            live = live and answers
            pa = pa.at[corner].set(-slope_a * sample)
            pb = pb.at[corner].set(-slope_b * distance)
            if pa[corner] > pb[corner]:
                above += 1
        live = live and above > 0 and above < 8
    return live, low, h, pa, pb


@vd.func
def along_axes(steps, a, b):
    """`steps` along axes a, b and the third, as a vector along x, y and z."""
    c = 3 - a - b
    out = REAL(0.0) * steps
    for e in vd.static(range(3)):
        if a == e:
            out = out.at[e].set(steps[0])
        if b == e:
            out = out.at[e].set(steps[1])
        if c == e:
            out = out.at[e].set(steps[2])
    return out


@vd.func
def axis_bit(axis):
    bit = 1
    if axis == 1:
        bit = 2
    elif axis == 2:
        bit = 4
    return bit


# The tetrahedron's values and corners are picked by unrolled comparisons, never by a lane-varying index, so that
# they stay in registers: a dynamically indexed local array spills to scratch at every inlined call site.
@vd.func
def cell_corner(values, k):
    value = values[0]
    for c in vd.static(range(1, 8)):
        if k == c:
            value = values[c]
    return value


@vd.func
def tet_corner(f, x0, x1, x2, x3, i):
    value = f[0]
    x = x0
    if i == 1:
        value = f[1]
        x = x1
    elif i == 2:
        value = f[2]
        x = x2
    elif i == 3:
        value = f[3]
        x = x3
    return value, x


@vd.func
def tet_cut(f, x0, x1, x2, x3, i, j):
    """Where the linear `f` vanishes on the edge between tetrahedron corners i and j."""
    fi, xi = tet_corner(f, x0, x1, x2, x3, i)
    fj, xj = tet_corner(f, x0, x1, x2, x3, j)
    return xi + fi / (fi - fj) * (xj - xi)


@vd.func
def hydro_tet(low, h, pa, pb, t, limit):
    """Tetrahedron `t` of a cell's Kuhn split along its diagonal from corner 0 to corner 7, through corners 0, 2^a,
    2^a + 2^b and 7 for its axis order (a, b) (`HYDRO_TETS`), over which both pressures are linear. The polygon where
    they balance is the patch's piece there: whether it exists within `limit`, its gap `-p0 / g`, its centroid, its
    normal from the other shape toward the field's (up the pressures' difference), and its stiffness `area g`, for
    p0 the pressure at the centroid and g = ga gb / (ga + gb) the two pressures' slopes along the normal combined
    (Masterjohn et al. 2022). The tetrahedra of neighboring cells share their faces, so the patch has no cracks."""
    a = t // 2
    b = 0
    if t % 2 == 0:
        if a == 0:
            b = 1
    else:
        b = 2
        if a == 2:
            b = 1
    c1 = axis_bit(a)
    c2 = c1 + axis_bit(b)
    p1 = cell_corner(pa, c1)
    p2 = cell_corner(pa, c2)
    p = vd.Vector([pa[0], p1, p2, pa[7]])
    f = vd.Vector(
        [
            pa[0] - pb[0],
            p1 - cell_corner(pb, c1),
            p2 - cell_corner(pb, c2),
            pa[7] - pb[7],
        ]
    )
    x0 = low
    x1 = low + h * vd.Vector([REAL(c1 % 2), REAL((c1 // 2) % 2), REAL(c1 // 4)])
    x2 = low + h * vd.Vector([REAL(c2 % 2), REAL((c2 // 2) % 2), REAL(c2 // 4)])
    x3 = low + h * vd.Vector([REAL(1.0), REAL(1.0), REAL(1.0)])
    above = 0
    for v in vd.static(range(4)):
        if f[v] > 0.0:
            above += 1
    valid = above > 0 and above < 4
    gap = REAL(FAR)
    centroid = low
    normal = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
    stiffness = REAL(0.0)
    if valid:
        # The first two corners above and below, in corner order, and the one that differs from the other three.
        up0 = -1
        up1 = -1
        down0 = -1
        down1 = -1
        for v in vd.static(range(4)):
            if f[v] > 0.0:
                if up0 < 0:
                    up0 = v
                elif up1 < 0:
                    up1 = v
            else:
                if down0 < 0:
                    down0 = v
                elif down1 < 0:
                    down1 = v
        q0 = low
        q1 = low
        q2 = low
        q3 = low
        if above == 2:
            q0 = tet_cut(f, x0, x1, x2, x3, up0, down0)
            q1 = tet_cut(f, x0, x1, x2, x3, up0, down1)
            q2 = tet_cut(f, x0, x1, x2, x3, up1, down1)
            q3 = tet_cut(f, x0, x1, x2, x3, up1, down0)
        else:
            lone = up0
            if above == 3:
                lone = down0
            other0 = -1
            other1 = -1
            other2 = -1
            for v in vd.static(range(4)):
                if v != lone:
                    if other0 < 0:
                        other0 = v
                    elif other1 < 0:
                        other1 = v
                    else:
                        other2 = v
            q0 = tet_cut(f, x0, x1, x2, x3, lone, other0)
            q1 = tet_cut(f, x0, x1, x2, x3, lone, other1)
            q2 = tet_cut(f, x0, x1, x2, x3, lone, other2)
            q3 = q2
        first = 0.5 * vd.norm(vd.cross(q1 - q0, q2 - q0))
        second = 0.5 * vd.norm(vd.cross(q2 - q0, q3 - q0))
        area = first + second
        # Along the corner path each edge steps along one axis.
        slope_f = along_axes(
            vd.Vector([f[1] - f[0], f[2] - f[1], f[3] - f[2]]) / h, a, b
        )
        slope_a = along_axes(
            vd.Vector([p[1] - p[0], p[2] - p[1], p[3] - p[2]]) / h, a, b
        )
        rise = vd.norm(slope_f)
        valid = area > 0.0 and rise > 0.0
        if valid:
            centroid = (first * (q0 + q1 + q2) + second * (q0 + q2 + q3)) / (
                3.0 * area
            )
            normal = slope_f / rise
            ga = vd.dot(slope_a, normal)
            gb = rise - ga
            valid = ga > 0.0 and gb > 0.0
            if valid:
                g = ga * gb / rise
                pressure = p[0] + vd.dot(slope_a, centroid - x0)
                gap = -pressure / g
                stiffness = area * g
                valid = gap <= limit
    return valid, gap, centroid, normal, stiffness


@vd.func
def pair_item(
    hulls,
    sdfs,
    sdf,
    point_count,
    kind,
    size,
    hull,
    other_sdf,
    edges,
    rotation,
    origin,
    limit,
    slope_a,
    slope_b,
    item,
):
    """The candidate ids `[first, last)` of work item `item`: a hydroelastic pair's (`slope_a` and `slope_b` above 0)
    item is a cell of the field (`hydro_cell`) and its candidates the cell's tetrahedra, any other SDF pair's as
    `sdf_item`."""
    first = 0
    last = 0
    if slope_a > 0.0 and slope_b > 0.0:
        live, low, h, pa, pb = hydro_cell(
            hulls,
            sdfs,
            sdf,
            kind,
            size,
            hull,
            other_sdf,
            rotation,
            origin,
            slope_a,
            slope_b,
            limit,
            item,
        )
        if live:
            first = item * HYDRO_TETS
            last = first + HYDRO_TETS
    else:
        first, last = sdf_item(
            hulls,
            sdfs,
            sdf,
            point_count,
            kind,
            size,
            hull,
            other_sdf,
            edges,
            rotation,
            origin,
            limit,
            item,
        )
    return first, last


@vd.func
def pair_candidate(
    hulls,
    sdfs,
    sdf,
    point_count,
    kind,
    size,
    hull,
    other_sdf,
    edges,
    rotation,
    origin,
    limit,
    slope_a,
    slope_b,
    id,
):
    """Candidate `id` (`pair_item`) as `sdf_candidate` gives it, with its stiffness: a hydroelastic pair's is a
    patch's piece (`hydro_tet`), its witness the piece's centroid, any other's a point of stiffness 0."""
    valid = False
    distance = REAL(FAR)
    witness = REAL(0.0) * origin
    normal = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
    stiffness = REAL(0.0)
    if slope_a > 0.0 and slope_b > 0.0:
        live, low, h, pa, pb = hydro_cell(
            hulls,
            sdfs,
            sdf,
            kind,
            size,
            hull,
            other_sdf,
            rotation,
            origin,
            slope_a,
            slope_b,
            limit,
            id // HYDRO_TETS,
        )
        if live:
            valid, distance, witness, normal, stiffness = hydro_tet(
                low, h, pa, pb, id % HYDRO_TETS, limit
            )
    else:
        valid, distance, witness, normal = sdf_candidate(
            hulls,
            sdfs,
            sdf,
            point_count,
            kind,
            size,
            hull,
            other_sdf,
            edges,
            rotation,
            origin,
            limit,
            id,
        )
    return valid, distance, witness, normal, stiffness


@vd.kernel(workgroup_size=(1, 1, 1))
def sdf_grid(
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    contact_found: vd.TensorView[vd.u32, (1,), vd.write],
    groups: vd.TensorView[vd.u32, (3,), vd.write],
    capacity: vd.u32,
) -> None:
    """The SDF pairs the step found, and a workgroup of `sdf_contacts` for each that its `capacity` slots hold."""
    written = vd.i32(pair_counts[0])
    found = vd.u32(written - lower_bound(sorted_keys, written, vd.u32(SDF_KEY)))
    contact_found[0] = found
    groups[0] = vd.min(found, capacity)
    groups[1] = vd.u32(1)
    groups[2] = vd.u32(1)


@vd.func
def sdf_base(pair_counts, pair_capacity):
    """The first SDF slot, right past the written pairs' manifolds (`ContactBuffer`)."""
    return vd.min(vd.i32(pair_counts[0]), pair_capacity) * MANIFOLD_POINTS


@vd.kernel(workgroup_size=(LANES, 1, 1))
def clear_sdf_slots(
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    pair_capacity: vd.i32,
    count: vd.i32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Empties the SDF pairs' slots, of which `sdf_contacts` fills those of the pairs found."""
    slot = vd.i32(gid[0])
    if slot < count:
        vd.scatter(
            contact_slots, (sdf_base(pair_counts, pair_capacity) + slot,), -1
        )


@vd.kernel(workgroup_size=(SDF_LANES, 1, 1))
def sdf_contacts(
    shapes: ShapeRows,
    surfaces: SurfaceTriangles,
    hulls: HullTable,
    sdfs: SdfTable,
    materials: vd.TensorView[REAL, (vd.dyn, MAT_FIELDS), vd.read],
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    sorted_keys: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    contact_points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.write],
    pair_capacity: vd.i32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """The points of the SDF pair `block` in sorted order, a workgroup per pair slot. In the frame of the pair's
    field shape (A, or B when only B is one), its candidates (`sdf_candidate`) fall in bins by their normals, and
    each bin keeps four over all of its candidates, as `reduce` does but seeded away from the deepest: a sweep finds
    the deepest, a second the farthest from it across its normal, a third the farthest from that, and a fourth the
    two spanning the largest area on either side of the line between the two. Each sweep's lanes take work items
    (`sdf_item`) and keep their best per bin, which lane `b` reduces over the lanes for bin `b`; candidates are
    named by id and evaluated again where needed, so they are the same in every sweep. The launch
    runs a block per SDF pair found up to the slots' capacity.

    A pair whose shapes both have a pressure field (`MAT_PRESSURE_SLOPE`) and neither is a mesh triangle is
    hydroelastic: its candidates are the pieces of its contact patch (`pair_candidate`), on the finer field's grid
    when both shapes are fields. The sweeps choose its anchors among the pieces, then each piece adds its stiffness,
    and its stiffness times its centroid, gap and normal, to the nearest anchor of its bin, and each anchor's point is
    the stiffness-weighted mean of its pieces with their stiffness summed, so the points carry the patch's force and
    torque whatever the patch's resolution."""
    block = vd.i32(group[0])
    lane = vd.i32(local[0])
    # Per lane and bin its sweep's best, as (score, id) twice; an id of -1 is none.
    scores = vd.workgroup_storage(REAL, shape=(SDF_LANES * SDF_BINS, 4))
    # Per bin (`anchor_row`) the deepest id, the first spread id, the deepest's normal, the foot across it of the
    # deepest's witness, the first's once it is found, the line from the first's foot to the second's, then the
    # deepest's distance.
    anchors = vd.workgroup_storage(REAL, shape=(SDF_BINS, 12))
    # Per slot its anchor's witness and 1, or 0 for no anchor; then per lane and slot of one bin its pieces' sums.
    anchor_points = vd.workgroup_storage(REAL, shape=(SDF_SLOTS, 4))
    totals = vd.workgroup_storage(REAL, shape=(SDF_LANES * MANIFOLD_POINTS, 8))
    written = vd.workgroup_uniform(vd.i32(pair_counts[0]))
    slot_base = vd.workgroup_uniform(sdf_base(pair_counts, pair_capacity))
    start = vd.workgroup_uniform(
        lower_bound(sorted_keys, written, vd.u32(SDF_KEY))
    )
    live = start + block < written
    limit = MARGIN_SPEED * settings[SET_STEP]
    pair = -1
    flipped = False
    field_rotation = vd.tensor.eye(REAL, 3)
    field_center = vd.Vector([REAL(0.0), REAL(0.0), REAL(0.0)])
    sdf = 0
    point_count = 0
    kind = PLANE
    size = field_center
    hull = -1
    other_sdf = -1
    edges = 0
    rotation = field_rotation
    origin = field_center
    items = 0
    slope_a = REAL(0.0)
    slope_b = REAL(0.0)
    if live:
        pair = vd.i32(order[start + block])
        field_row = pairs[pair, 0]
        other = pairs[pair, 1]
        limit = speculative_limit(shapes, q, v, settings, field_row, other)
        if other >= 0:
            if shapes.kind[other] == SDF and shapes.kind[field_row] != SDF:
                field_row = pairs[pair, 1]
                other = pairs[pair, 0]
                flipped = True
            slope_a = materials[shapes.material[field_row], MAT_PRESSURE_SLOPE]
            slope_b = materials[shapes.material[other], MAT_PRESSURE_SLOPE]
            if slope_a > 0.0 and slope_b > 0.0 and shapes.kind[other] == SDF:
                if (
                    sdfs.frames[shapes.sdf[other]][3]
                    < sdfs.frames[shapes.sdf[field_row]][3]
                ):
                    field_row = other
                    other = pairs[pair, 0]
                    flipped = True
                    swap = slope_a
                    slope_a = slope_b
                    slope_b = swap
            if slope_a <= 0.0 or slope_b <= 0.0:
                slope_a = REAL(0.0)
                slope_b = REAL(0.0)
        sdf = shapes.sdf[field_row]
        point_count = sdfs.ranges[sdf, SDF_POINT_COUNT]
        field_rotation, field_center = shape_pose(shapes, q, field_row)
        kind = TRIANGLE
        other_rotation = field_rotation
        other_center = field_center
        if other >= 0:
            kind = shapes.kind[other]
            size = shapes.geometry[other][0:3]
            hull = shapes.hull[other]
            other_sdf = shapes.sdf[other]
            other_rotation, other_center = shape_pose(shapes, q, other)
        else:
            triangle = surfaces.geometry[-2 - other]
            size = triangle[0:3]
            other_rotation = quaternion_matrix(triangle[6:10])
            other_center = triangle[3:6]
            edges = surfaces.edges[-2 - other]
        # The other shape's axes and origin in the field shape's frame.
        rotation = transposed_product(field_rotation, other_rotation)
        origin = transposed_times(field_rotation, other_center - field_center)
        items = sdf_items(hulls, sdfs, sdf, kind, hull, other_sdf)
        if slope_a > 0.0:
            items = (
                sdfs.ranges[sdf, SDF_BRICKS]
                * sdfs.ranges[sdf, SDF_BRICKS + 1]
                * sdfs.ranges[sdf, SDF_BRICKS + 2]
                * BRICK_CELLS
            )
    hydro = slope_a > 0.0
    deepest = -1
    first_pick = -1
    second_pick = -1
    left = -1
    right = -1
    left_area = REAL(0.0)
    right_area = REAL(0.0)
    # Whether a hydroelastic pair keeps only its pieces of positive pressure. Its pressures balance past the overlap
    # too, as a surface between the two shapes that its gaps measure; once the shapes overlap, that surface only
    # flanks the overlap's rim (between a face and the other's side), so then the pair keeps its overlap alone.
    overlap = False
    pressed = -HYDRO_PRESSED * sdfs.frames[sdf][3]
    for sweep in vd.static(range(4)):
        if sweep == 1:
            if hydro:
                least = REAL(FAR)
                for bin in vd.static(range(SDF_BINS)):
                    least = vd.min(least, anchors[bin][11])
                overlap = least < pressed
            if lane < SDF_BINS:
                if overlap and anchors[lane][11] >= pressed:
                    deepest = -1
        best = vd.tensor.zeros(REAL, (SDF_BINS, 4))
        for bin in vd.static(range(SDF_BINS)):
            best = best.at[bin, 1].set(REAL(-1.0))
            best = best.at[bin, 3].set(REAL(-1.0))
            if sweep == 0:
                best = best.at[bin, 0].set(REAL(FAR))
        item = lane
        while item < items:
            first, last = pair_item(
                hulls,
                sdfs,
                sdf,
                point_count,
                kind,
                size,
                hull,
                other_sdf,
                edges,
                rotation,
                origin,
                limit,
                slope_a,
                slope_b,
                item,
            )
            candidate = first
            while candidate < last:
                valid, distance, witness, normal, stiffness = pair_candidate(
                    hulls,
                    sdfs,
                    sdf,
                    point_count,
                    kind,
                    size,
                    hull,
                    other_sdf,
                    edges,
                    rotation,
                    origin,
                    limit,
                    slope_a,
                    slope_b,
                    candidate,
                )
                if valid and (distance < pressed or not overlap):
                    which = normal_bin(normal)
                    if sweep == 0:
                        if distance < best[which, 0]:
                            best = best.at[which, 0].set(distance)
                            best = best.at[which, 1].set(REAL(candidate))
                    else:
                        anchor = anchors[which]
                        ready = anchor[1] >= 0.0
                        if sweep == 1:
                            ready = anchor[0] >= 0.0
                        if ready:
                            axis = anchor[2:5]
                            across = (
                                witness
                                - axis * vd.dot(axis, witness)
                                - anchor[5:8]
                            )
                            # As Jolt's `PruneContactPoints`, a point's spread counts by its depth, here how far
                            # within the margin it lies, so a face's corners win over the points above them.
                            depth = limit - distance
                            if sweep < 3:
                                value = vd.dot(across, across) * depth
                                if value > best[which, 0]:
                                    best = best.at[which, 0].set(value)
                                    best = best.at[which, 1].set(
                                        REAL(candidate)
                                    )
                            else:
                                value = (
                                    vd.dot(vd.cross(anchor[8:11], across), axis)
                                    * depth
                                )
                                if value > best[which, 0]:
                                    best = best.at[which, 0].set(value)
                                    best = best.at[which, 1].set(
                                        REAL(candidate)
                                    )
                                if value < best[which, 2]:
                                    best = best.at[which, 2].set(value)
                                    best = best.at[which, 3].set(
                                        REAL(candidate)
                                    )
                candidate += 1
            item += SDF_LANES
        for bin in vd.static(range(SDF_BINS)):
            scores[lane * SDF_BINS + bin] = vd.Vector(
                [best[bin, 0], best[bin, 1], best[bin, 2], best[bin, 3]]
            )
        vd.workgroup_barrier()
        if lane < SDF_BINS:
            # The lowest lane wins a tie, so the choice is the same on every device.
            pick = -1
            pick_score = REAL(0.5 * FAR)
            if sweep > 0:
                pick_score = REAL(0.0)
            other_pick = -1
            other_score = REAL(0.0)
            for i in range(SDF_LANES):
                entry = scores[i * SDF_BINS + lane]
                if sweep == 0:
                    if entry[1] >= 0.0 and entry[0] < pick_score:
                        pick = vd.i32(entry[1])
                        pick_score = entry[0]
                else:
                    if entry[1] >= 0.0 and entry[0] > pick_score:
                        pick = vd.i32(entry[1])
                        pick_score = entry[0]
                if sweep == 3:
                    if entry[3] >= 0.0 and entry[2] < other_score:
                        other_pick = vd.i32(entry[3])
                        other_score = entry[2]
            anchor = anchors[lane]
            axis = anchor[2:5]
            foot = anchor[5:8]
            if sweep == 0:
                axis = vd.Vector([REAL(0.0), REAL(0.0), REAL(1.0)])
                foot = REAL(0.0) * axis
            if pick >= 0 and sweep < 3:
                valid, distance, witness, normal, stiffness = pair_candidate(
                    hulls,
                    sdfs,
                    sdf,
                    point_count,
                    kind,
                    size,
                    hull,
                    other_sdf,
                    edges,
                    rotation,
                    origin,
                    limit,
                    slope_a,
                    slope_b,
                    pick,
                )
                if sweep == 0:
                    axis = normal
                foot = witness - axis * vd.dot(axis, witness)
            if sweep == 0:
                deepest = pick
                anchors[lane] = anchor_row(
                    pick, -1, axis, foot, REAL(0.0) * foot, pick_score
                )
            elif sweep == 1:
                first_pick = pick
                anchors[lane] = anchor_row(
                    deepest, pick, axis, foot, REAL(0.0) * foot, anchor[11]
                )
            elif sweep == 2:
                second_pick = pick
                line = REAL(0.0) * foot
                if pick >= 0:
                    line = foot - anchor[5:8]
                anchors[lane] = anchor_row(
                    deepest, first_pick, axis, anchor[5:8], line, anchor[11]
                )
            else:
                left = pick
                left_area = pick_score
                right = other_pick
                right_area = other_score
        vd.workgroup_barrier()
    if lane < SDF_BINS:
        # The spread points may include the deepest; it is kept besides them only when it lies clearly deeper, so a
        # face keeps its corners and a rounded contact its deepest point.
        if second_pick == deepest:
            second_pick = -1
        if left == deepest:
            left = -1
        if right == deepest:
            right = -1
        picks = vd.Vector([first_pick, second_pick, left, right])
        count = 0
        least = REAL(FAR)
        for k in vd.static(range(MANIFOLD_POINTS)):
            if picks[k] >= 0:
                count += 1
                valid, distance, witness, normal, stiffness = pair_candidate(
                    hulls,
                    sdfs,
                    sdf,
                    point_count,
                    kind,
                    size,
                    hull,
                    other_sdf,
                    edges,
                    rotation,
                    origin,
                    limit,
                    slope_a,
                    slope_b,
                    picks[k],
                )
                least = vd.min(least, distance)
        keep = False
        if deepest >= 0:
            valid, distance, witness, normal, stiffness = pair_candidate(
                hulls,
                sdfs,
                sdf,
                point_count,
                kind,
                size,
                hull,
                other_sdf,
                edges,
                rotation,
                origin,
                limit,
                slope_a,
                slope_b,
                deepest,
            )
            keep = (
                count < MANIFOLD_POINTS or distance < least - SDF_DEEPER * limit
            )
        if keep and count == MANIFOLD_POINTS:
            if left_area < -right_area:
                picks = picks.at[2].set(-1)
            else:
                picks = picks.at[3].set(-1)
        chosen = vd.Vector([-1, -1, -1, -1])
        kept = 0
        if keep:
            chosen = chosen.at[0].set(deepest)
            kept = 1
        for k in vd.static(range(MANIFOLD_POINTS)):
            if picks[k] >= 0:
                chosen = chosen.at[kept].set(picks[k])
                kept += 1
        for k in vd.static(range(MANIFOLD_POINTS)):
            slot = slot_base + block * SDF_SLOTS + lane * MANIFOLD_POINTS + k
            owner = -1
            anchor_point = vd.tensor.zeros(REAL, (4,))
            if live and chosen[k] >= 0:
                valid, distance, witness, normal, stiffness = pair_candidate(
                    hulls,
                    sdfs,
                    sdf,
                    point_count,
                    kind,
                    size,
                    hull,
                    other_sdf,
                    edges,
                    rotation,
                    origin,
                    limit,
                    slope_a,
                    slope_b,
                    chosen[k],
                )
                anchor_point = vd.Vector(
                    [witness[0], witness[1], witness[2], REAL(1.0)]
                )
                if not hydro:
                    owner = pair
                    witness_a, witness_b, world_normal = world_point(
                        field_rotation,
                        field_center,
                        witness,
                        normal,
                        distance,
                        flipped,
                    )
                    for e in vd.static(range(3)):
                        vd.scatter(contact_points, (slot, e), witness_a[e])
                        vd.scatter(contact_points, (slot, 3 + e), witness_b[e])
                        vd.scatter(
                            contact_points,
                            (slot, POINT_NORMAL + e),
                            world_normal[e],
                        )
                    vd.scatter(contact_points, (slot, 6), distance)
                    vd.scatter(
                        contact_points, (slot, POINT_STIFFNESS), REAL(0.0)
                    )
            anchor_points[lane * MANIFOLD_POINTS + k] = anchor_point
            if not hydro:
                vd.scatter(contact_slots, (slot,), owner)
    vd.workgroup_barrier()
    # Per slot its pieces' stiffness k and k times their centroid, gap and normal.
    sums = vd.tensor.zeros(REAL, (SDF_SLOTS, 8))
    if hydro:
        item = lane
        while item < items:
            first, last = pair_item(
                hulls,
                sdfs,
                sdf,
                point_count,
                kind,
                size,
                hull,
                other_sdf,
                edges,
                rotation,
                origin,
                limit,
                slope_a,
                slope_b,
                item,
            )
            candidate = first
            while candidate < last:
                valid, distance, witness, normal, stiffness = pair_candidate(
                    hulls,
                    sdfs,
                    sdf,
                    point_count,
                    kind,
                    size,
                    hull,
                    other_sdf,
                    edges,
                    rotation,
                    origin,
                    limit,
                    slope_a,
                    slope_b,
                    candidate,
                )
                if valid and (distance < pressed or not overlap):
                    which = normal_bin(normal)
                    # Every bin with a piece has an anchor, its deepest piece at least.
                    nearest = which * MANIFOLD_POINTS
                    nearest_reach = REAL(FAR)
                    for k in vd.static(range(MANIFOLD_POINTS)):
                        anchor = anchor_points[which * MANIFOLD_POINTS + k]
                        reach = vd.norm(anchor[0:3] - witness)
                        if anchor[3] > 0.0 and reach < nearest_reach:
                            nearest = which * MANIFOLD_POINTS + k
                            nearest_reach = reach
                    share = vd.Vector(
                        [
                            stiffness,
                            stiffness * witness[0],
                            stiffness * witness[1],
                            stiffness * witness[2],
                            stiffness * distance,
                            stiffness * normal[0],
                            stiffness * normal[1],
                            stiffness * normal[2],
                        ]
                    )
                    for e in vd.static(range(8)):
                        sums = sums.at[nearest, e].set(
                            sums[nearest, e] + share[e]
                        )
                candidate += 1
            item += SDF_LANES
    for bin in vd.static(range(SDF_BINS)):
        for k in vd.static(range(MANIFOLD_POINTS)):
            row = bin * MANIFOLD_POINTS + k
            totals[lane * MANIFOLD_POINTS + k] = vd.Vector(
                [
                    sums[row, 0],
                    sums[row, 1],
                    sums[row, 2],
                    sums[row, 3],
                    sums[row, 4],
                    sums[row, 5],
                    sums[row, 6],
                    sums[row, 7],
                ]
            )
        vd.workgroup_barrier()
        if hydro and lane < MANIFOLD_POINTS:
            # Lane order, so the sums are the same on every device.
            total = vd.tensor.zeros(REAL, (8,))
            for i in range(SDF_LANES):
                total += totals[i * MANIFOLD_POINTS + lane]
            slot = slot_base + block * SDF_SLOTS + bin * MANIFOLD_POINTS + lane
            owner = -1
            if total[0] > 0.0:
                owner = pair
                gap = total[4] / total[0]
                normal = unit(vd.Vector([total[5], total[6], total[7]]))
                # The two witnesses straddle the patch's mean point by half the gap each.
                witness = (
                    vd.Vector([total[1], total[2], total[3]]) / total[0]
                    + 0.5 * gap * normal
                )
                witness_a, witness_b, world_normal = world_point(
                    field_rotation, field_center, witness, normal, gap, flipped
                )
                for e in vd.static(range(3)):
                    vd.scatter(contact_points, (slot, e), witness_a[e])
                    vd.scatter(contact_points, (slot, 3 + e), witness_b[e])
                    vd.scatter(
                        contact_points,
                        (slot, POINT_NORMAL + e),
                        world_normal[e],
                    )
                vd.scatter(contact_points, (slot, 6), gap)
                vd.scatter(contact_points, (slot, POINT_STIFFNESS), total[0])
            vd.scatter(contact_slots, (slot,), owner)
        vd.workgroup_barrier()


def _groups(count: int) -> tuple[int, int, int]:
    return (max(-(-count // LANES), 1), 1, 1)


class NarrowPhase(vd.Module):
    """The contact points of the candidate pairs in a buffer of `pair_capacity` pairs (`ContactBuffer`), of which
    `sdf_capacity` SDF pairs get points. A `serial` narrowphase, for the CPU, sorts in one invocation."""

    def __init__(
        self,
        real,
        pair_capacity: int,
        sdf_capacity: int = 0,
        *,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.real = real
        self.precise = int(real == vd.f64)
        self.pair_capacity = int(pair_capacity)
        self.pair_limit = self.pair_capacity
        self.sdf_capacity = int(sdf_capacity)
        self.grid = _groups(self.pair_capacity)
        self.by_kind = lib.RadixSort(
            self.pair_capacity, KIND_BITS, serial=serial
        )

    def forward(
        self,
        shapes: ShapeRows,
        surfaces: SurfaceTriangles,
        hulls: HullTable,
        sdfs: SdfTable,
        tree: StaticTree,
        materials: vd.TensorView[REAL, (vd.dyn, MAT_FIELDS), vd.read],
        q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
        v: vd.TensorView[REAL, (vd.dyn, 6), vd.read],
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
        pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
        contact_counts: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
        contact_points: vd.TensorView[
            REAL, (vd.dyn, POINT_FIELDS), vd.read_write
        ],
        contact_found: vd.TensorView[vd.u32, (1,), vd.read_write],
    ) -> None:
        keys = vd.storage.zeros(dtype=vd.u32, shape=(self.pair_capacity,))
        values = vd.storage.zeros(dtype=vd.u32, shape=(self.pair_capacity,))
        sorted_keys = vd.storage.zeros(
            dtype=vd.u32, shape=(self.pair_capacity,)
        )
        order = vd.storage.zeros(dtype=vd.u32, shape=(self.pair_capacity,))
        pair_kinds(
            shapes,
            pairs,
            pair_counts,
            keys,
            values,
            self.pair_limit,
            grid=self.grid,
            specializations={REAL: self.real},
        )
        self.by_kind(keys, values, sorted_keys, order, self.pair_limit)
        pair_contacts(
            shapes,
            surfaces,
            hulls,
            q,
            v,
            settings,
            pairs,
            pair_counts,
            order,
            contact_counts,
            contact_slots,
            contact_points,
            grid=self.grid,
            specializations={REAL: self.real, PRECISE: self.precise},
        )
        merge_surfaces(
            tree.owners,
            pairs,
            pair_counts,
            contact_counts,
            contact_slots,
            contact_points,
            grid=self.grid,
            specializations={REAL: self.real},
        )
        if self.sdf_capacity > 0:
            sdf_slots = self.sdf_capacity * SDF_SLOTS
            clear_sdf_slots(
                pair_counts,
                contact_slots,
                self.pair_capacity,
                sdf_slots,
                grid=_groups(sdf_slots),
            )
            groups = vd.storage.zeros(dtype=vd.u32, shape=(3,))
            sdf_grid(
                pair_counts,
                sorted_keys,
                contact_found,
                groups,
                self.sdf_capacity,
                grid=(1, 1, 1),
            )
            sdf_contacts(
                shapes,
                surfaces,
                hulls,
                sdfs,
                materials,
                q,
                v,
                settings,
                pairs,
                pair_counts,
                sorted_keys,
                order,
                contact_slots,
                contact_points,
                self.pair_capacity,
                grid=groups,
                specializations={REAL: self.real, PRECISE: self.precise},
            )
