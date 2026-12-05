"""Batched scene queries against every shape kind (architecture.md 5, design.md "Scene queries").

A query moves a ray, or a sphere, capsule or box, from its pose along a direction up to a distance, and reports
the first shape of its world it meets: the shape's row (and a mesh triangle's), the distance, the point and the
surface normal there. A zero distance tests overlap at the pose. A query that starts touching or inside a shape meets
it at distance 0 with normal minus its direction.

Per target kind, in the target's frame:

- a ray takes closed forms: spheres and capsules, the slab test of boxes, cylinders, planes (solid below their z),
  two-sided triangles, Cyrus-Beck clipping against a hull's facet planes, and sphere tracing in an SDF's box;
- a sphere against a sphere or capsule is a ray against it grown by the radius;
- any other cast advances conservatively (Mirtich 1996) with the narrowphase's GJK on the cores, which never steps
  past the first touch; against a plane it is closed form, and in an SDF it traces with the query's bounding
  radius, exact for a sphere and early by at most the bounding slack for the others.

Each world's static tree and its dynamic shapes (`broadphase.ShapeIndex` at the current poses) are walked with the
query's segment, its box grown by the query's extent and clipped by the nearest hit so far. A query sees a shape
whose filter group meets its mask, except the body and the articulation row it ignores.
"""

from __future__ import annotations

from typing import Annotated

import numpy as np
import vernon_dsl as vd

from .bodies import BodyModel, BodyState
from .broadphase import (
    ALL_PAIRS_LIMIT,
    HIERARCHY,
    ShapeIndex,
    ShapeIndexing,
    ShapeRows,
    StaticTree,
    shape_extent,
)
from .kernels import SETTINGS
from .narrowphase import (
    HULL,
    PLANE,
    PRECISE,
    SDF,
    SDF_BRICKS,
    TRIANGLE,
    HullTable,
    SdfTable,
    SurfaceTriangles,
    core_support,
    gjk,
    margin,
    row3,
    sdf_sample,
    shape_pose,
    transposed_product,
    unit,
)
from .sdf import BRICK
from .spatial import REAL, column, quaternion_matrix, transposed_times

LANES = 64
# Query kinds: a ray, else the shape kind it moves. Kernels read literals, as `ShapeKind` numbers them.
RAY = -1
SPHERE = 0
CAPSULE = 1
BOX = 2
CYLINDER = 3
MESH = 5
FAR = 1e30
# A direction component this small is parallel to the slab or face it crosses.
PARALLEL = 1e-12
CAST_ITERATIONS = 64
SDF_MARCH = 256
# Sphere tracing stops this many field cells from the surface.
SDF_HIT = 1e-3
# 1 compiles only rays (the height scan); 0 every query kind.
RAYS = vd.specialization("RAYS", vd.i32)


@vd.params
class QueryRows:
    """Per query its world, its kind (`RAY` or the shape kind of a sphere, capsule or box), its pose and size as a
    shape's geometry (size, origin, rotation w, x, y, z; a ray's size is unused), its direction and distance, and
    its filter: the groups it sees, then the body and the articulation row whose shapes it passes, -1 for none."""

    world: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    kind: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    geometry: vd.TensorView[REAL, (vd.dyn, 10), vd.read]
    # The direction, any length, then the distance; a zero distance tests overlap.
    casts: vd.TensorView[REAL, (vd.dyn, 4), vd.read]
    filters: vd.TensorView[vd.i32, (vd.dyn, 3), vd.read]


@vd.params
class QueryHits:
    # Per query the shape row it meets, -1 for none, then the mesh triangle when the row is a mesh, else -1.
    rows: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write]
    # The distance it moves to the hit, the query's distance for none, then the hit point and the normal of the
    # surface it meets there, along world axes.
    values: vd.TensorView[REAL, (vd.dyn, 7), vd.write]


# ---- rays in a shape's frame -----------------------------------------------------------------------------------------
#
# Each returns whether the ray o + t d, t >= 0, meets the shape, the t where it enters and the outward normal there;
# from inside, t = 0 and the normal is -d.


@vd.func
def ray_sphere(radius, o, d):
    hit = False
    t = REAL(0.0)
    normal = -d
    c = vd.dot(o, o) - radius * radius
    if c <= 0.0:
        hit = True
    else:
        b = vd.dot(o, d)
        a = vd.dot(d, d)
        disc = b * b - a * c
        if b < 0.0 and disc >= 0.0:
            # c / (-b + sqrt) is -b - sqrt over a without the cancellation of a far origin
            t = c / (-b + vd.sqrt(disc))
            hit = True
            normal = unit(o + t * d)
    return hit, t, normal


@vd.func
def ray_side(radius, half, o, d):
    """Where the ray enters the side of the z-axis cylinder of `radius` between z = -half and half, from outside its
    infinite extension."""
    hit = False
    t = REAL(0.0)
    normal = -d
    a = d[0] * d[0] + d[1] * d[1]
    b = o[0] * d[0] + o[1] * d[1]
    c = o[0] * o[0] + o[1] * o[1] - radius * radius
    disc = b * b - a * c
    if c > 0.0 and b < 0.0 and a > PARALLEL and disc >= 0.0:
        s = c / (-b + vd.sqrt(disc))
        z = o[2] + s * d[2]
        if vd.abs(z) <= half:
            hit = True
            t = s
            normal = unit(
                vd.Vector([o[0] + s * d[0], o[1] + s * d[1], 0.0 * z])
            )
    return hit, t, normal


@vd.func
def ray_capsule(radius, half, o, d):
    axis = vd.Vector([0.0 * o[0], 0.0 * o[0], vd.clamp(o[2], -half, half)])
    hit = False
    t = REAL(0.0)
    normal = -d
    if vd.dot(o - axis, o - axis) <= radius * radius:
        hit = True
    else:
        hit, t, normal = ray_side(radius, half, o, d)
        for end in vd.static(range(2)):
            center = vd.Vector(
                [0.0 * o[0], 0.0 * o[0], (2.0 * end - 1.0) * half]
            )
            cap_hit, cap_t, cap_normal = ray_sphere(radius, o - center, d)
            if cap_hit and (not hit or cap_t < t):
                hit = True
                t = cap_t
                normal = cap_normal
    return hit, t, normal


@vd.func
def slab(low, high, o, d, limit):
    """The span [enter, leave] of the segment o + t d, 0 <= t <= limit, inside the box, enter > leave for none, and
    the axis and side of the face it enters by."""
    enter = REAL(0.0)
    leave = limit
    axis = -1
    side = REAL(0.0)
    for e in vd.static(range(3)):
        if vd.abs(d[e]) < PARALLEL:
            if o[e] < low[e] or o[e] > high[e]:
                leave = REAL(-1.0)
        else:
            to_low = (low[e] - o[e]) / d[e]
            to_high = (high[e] - o[e]) / d[e]
            near = vd.min(to_low, to_high)
            far = vd.max(to_low, to_high)
            face = REAL(-1.0)
            if d[e] < 0.0:
                face = REAL(1.0)
            if near > enter:
                enter = near
                axis = e
                side = face
            leave = vd.min(leave, far)
    return enter, leave, axis, side


@vd.func
def ray_box(half, o, d):
    hit = False
    t = REAL(0.0)
    normal = -d
    if vd.all(vd.abs(o) <= half):
        hit = True
    else:
        enter, leave, axis, side = slab(-half, half, o, d, REAL(FAR))
        if enter <= leave and axis >= 0:
            hit = True
            t = enter
            normal = 0.0 * o
            if axis == 0:
                normal = vd.Vector([side, 0.0 * side, 0.0 * side])
            elif axis == 1:
                normal = vd.Vector([0.0 * side, side, 0.0 * side])
            else:
                normal = vd.Vector([0.0 * side, 0.0 * side, side])
    return hit, t, normal


@vd.func
def ray_cylinder(radius, half, o, d):
    hit = False
    t = REAL(0.0)
    normal = -d
    if o[0] * o[0] + o[1] * o[1] <= radius * radius and vd.abs(o[2]) <= half:
        hit = True
    else:
        hit, t, normal = ray_side(radius, half, o, d)
        if vd.abs(d[2]) > PARALLEL:
            for end in vd.static(range(2)):
                face = 2.0 * end - 1.0
                if face * o[2] > half:
                    s = (face * half - o[2]) / d[2]
                    x = o[0] + s * d[0]
                    y = o[1] + s * d[1]
                    if s >= 0.0 and x * x + y * y <= radius * radius:
                        if not hit or s < t:
                            hit = True
                            t = s
                            normal = vd.Vector([0.0 * x, 0.0 * x, REAL(face)])
    return hit, t, normal


@vd.func
def ray_plane(o, d):
    hit = False
    t = REAL(0.0)
    normal = -d
    if o[2] <= 0.0:
        hit = True
    elif d[2] < -PARALLEL:
        hit = True
        t = -o[2] / d[2]
        normal = vd.Vector([0.0 * t, 0.0 * t, REAL(1.0)])
    return hit, t, normal


@vd.func
def ray_triangle(size, o, d):
    """A triangle with corners 0, (size[0], 0, 0) and (size[1], size[2], 0), from either side."""
    hit = False
    t = REAL(0.0)
    normal = -d
    if vd.abs(d[2]) > PARALLEL and vd.abs(size[0] * size[2]) > PARALLEL:
        s = -o[2] / d[2]
        if s >= 0.0:
            x = o[0] + s * d[0]
            y = o[1] + s * d[1]
            v = y / size[2]
            u = (x - v * size[1]) / size[0]
            if u >= 0.0 and v >= 0.0 and u + v <= 1.0:
                hit = True
                t = s
                up = REAL(1.0)
                if d[2] > 0.0:
                    up = REAL(-1.0)
                normal = vd.Vector([0.0 * x, 0.0 * x, up])
    return hit, t, normal


@vd.func
def ray_hull(hulls, hull, o, d):
    """Cyrus-Beck: the ray enters at the last facet plane it crosses inward and must do so before it leaves by any."""
    first = hulls.ranges[hull, 2]
    enter = REAL(-FAR)
    leave = REAL(FAR)
    normal = -d
    outside = False
    missed = False
    for i in range(hulls.ranges[hull, 3]):
        f = first + i
        n = hulls.normals[f]
        gap = vd.dot(n, o - hulls.points[hulls.facets[f, 0]])
        rate = vd.dot(n, d)
        if gap > 0.0:
            outside = True
        if vd.abs(rate) < PARALLEL:
            if gap > 0.0:
                missed = True
        else:
            s = -gap / rate
            if rate < 0.0:
                if s > enter:
                    enter = s
                    normal = n
            else:
                leave = vd.min(leave, s)
        if missed:
            break
    hit = False
    t = REAL(0.0)
    if not outside:
        hit = True
        normal = -d
    elif not missed and enter <= leave and enter >= 0.0:
        hit = True
        t = enter
    return hit, t, normal


@vd.func
def march_sdf(sdfs, sdf, o, d, radius, limit):
    """Sphere tracing (Hart 1996) of the ray against field `sdf` grown by `radius`, from where it enters the field's
    box grown as much; past the box the field is no lower bound, inside it each step is."""
    frame = sdfs.frames[sdf]
    h = frame[3]
    cells = vd.Vector(
        [
            REAL(sdfs.ranges[sdf, SDF_BRICKS] * BRICK),
            REAL(sdfs.ranges[sdf, SDF_BRICKS + 1] * BRICK),
            REAL(sdfs.ranges[sdf, SDF_BRICKS + 2] * BRICK),
        ]
    )
    low = frame[0:3] - radius
    high = frame[0:3] + cells * h + radius
    enter, leave, _axis, _side = slab(low, high, o, d, limit)
    hit = False
    t = enter
    normal = -d
    if enter <= leave:
        tolerance = SDF_HIT * h
        for _step in range(SDF_MARCH):
            distance, gradient = sdf_sample(sdfs, sdf, o + t * d)
            gap = distance - radius
            if gap <= tolerance:
                hit = True
                if t > 0.0 or gap >= 0.0:
                    normal = unit(gradient)
                break
            t = t + gap
            if t > leave:
                break
    return hit, t, normal


@vd.func
def ray_shape(hulls, sdfs, kind, size, hull, sdf, o, d, limit):
    hit = False
    t = REAL(0.0)
    normal = -d
    if kind == SPHERE:
        hit, t, normal = ray_sphere(size[0], o, d)
    elif kind == CAPSULE:
        hit, t, normal = ray_capsule(size[0], size[1], o, d)
    elif kind == BOX:
        hit, t, normal = ray_box(size, o, d)
    elif kind == CYLINDER:
        hit, t, normal = ray_cylinder(size[0], size[1], o, d)
    elif kind == PLANE:
        hit, t, normal = ray_plane(o, d)
    elif kind == TRIANGLE:
        hit, t, normal = ray_triangle(size, o, d)
    elif kind == HULL:
        hit, t, normal = ray_hull(hulls, hull, o, d)
    elif kind == SDF:
        hit, t, normal = march_sdf(sdfs, sdf, o, d, 0.0 * t, limit)
    return hit and t <= limit, t, normal


# ---- casts -----------------------------------------------------------------------------------------------------------


@vd.func
def cast_tolerance():
    """The gap, relative to the size of A - B, at which conservative advancement calls the cores touching."""
    tolerance = REAL(1e-9)
    if PRECISE == 0:
        tolerance = REAL(1e-5)
    return tolerance


@vd.func
def cast_convex(
    hulls, kind, size, b_kind, b_size, b_hull, rotation, origin, d, limit
):
    """Conservative advancement of A, in its own frame, along `d` against B posed by `rotation` and `origin`: each
    step moves A by the margin-reduced gap over its approach speed along the nearest points' normal, which no point
    of A can cover sooner. The hit's normal points from B toward A, its point lies on B's surface."""
    grown = margin(kind, size) + margin(b_kind, b_size)
    b_margin = margin(b_kind, b_size)
    t = REAL(0.0)
    hit = False
    normal = -d
    point = origin
    for _step in range(CAST_ITERATIONS):
        sa, sb, weight, _count, overlap, scale = gjk(
            hulls,
            kind,
            size,
            0,
            t * d,
            b_kind,
            b_size,
            b_hull,
            rotation,
            origin,
        )
        on_a = (
            weight[0] * row3(sa, 0)
            + weight[1] * row3(sa, 1)
            + weight[2] * row3(sa, 2)
            + weight[3] * row3(sa, 3)
        )
        on_b = (
            weight[0] * row3(sb, 0)
            + weight[1] * row3(sb, 1)
            + weight[2] * row3(sb, 2)
            + weight[3] * row3(sb, 3)
        )
        if overlap:
            hit = True
            point = on_b
            break
        between = on_a - on_b
        toward = unit(between)
        gap = vd.norm(between) - grown
        if gap <= cast_tolerance() * vd.max(scale, 1.0):
            hit = True
            normal = toward
            point = on_b + b_margin * toward
            break
        approach = -vd.dot(d, toward)
        if approach <= PARALLEL:
            break
        t = t + gap / approach
        if t > limit:
            break
    if t <= 0.0:
        normal = -d
    return hit and t <= limit, t, normal, point


@vd.func
def cast_plane(
    hulls, kind, size, rotation, origin, plane_rotation, plane_origin, d, limit
):
    """A cast against the solid below a plane's z, along world axes: the query's lowest point along the plane's
    normal reaches it first."""
    up = column(plane_rotation, 2)
    lowest = (
        core_support(hulls, kind, size, 0, rotation, origin, -up)
        - margin(kind, size) * up
    )
    height = vd.dot(up, lowest - plane_origin)
    hit = False
    t = REAL(0.0)
    normal = -d
    if height <= 0.0:
        hit = True
    else:
        rate = vd.dot(up, d)
        if rate < -PARALLEL:
            t = -height / rate
            hit = t <= limit
            normal = up
    return hit, t, normal, lowest + t * d


@vd.func
def bounding_radius(kind, size):
    radius = size[0]
    if kind == CAPSULE:
        radius = size[0] + size[1]
    elif kind == BOX:
        radius = vd.norm(size)
    return radius


@vd.func
def query_target(
    shapes,
    q,
    surfaces,
    hulls,
    sdfs,
    row,
    triangle,
    kind,
    size,
    rotation,
    origin,
    d,
    limit,
):
    """Whether the query meets shape `row` (its `triangle` when a mesh's) within `limit`, the distance, and the point
    and normal along world axes."""
    target_kind = shapes.kind[row]
    target_size = shapes.geometry[row][0:3]
    hull = shapes.hull[row]
    sdf = shapes.sdf[row]
    b_rotation, b_origin = shape_pose(shapes, q, row)
    if triangle >= 0:
        geometry = surfaces.geometry[triangle]
        target_kind = TRIANGLE
        target_size = geometry[0:3]
        b_rotation = quaternion_matrix(geometry[6:10])
        b_origin = geometry[3:6]
    hit = False
    t = REAL(0.0)
    normal = -d
    point = origin
    local_origin = transposed_times(b_rotation, origin - b_origin)
    local_d = transposed_times(b_rotation, d)
    if RAYS == 1:
        hit, t, point, normal = ray_target(
            hulls,
            sdfs,
            target_kind,
            target_size,
            hull,
            sdf,
            b_rotation,
            local_origin,
            local_d,
            origin,
            d,
            limit,
        )
    else:
        hit, t, point, normal = cast_target(
            hulls,
            sdfs,
            target_kind,
            target_size,
            hull,
            sdf,
            b_rotation,
            b_origin,
            local_origin,
            local_d,
            kind,
            size,
            rotation,
            origin,
            d,
            limit,
        )
    return hit, t, point, normal


@vd.func
def ray_target(
    hulls,
    sdfs,
    target_kind,
    target_size,
    hull,
    sdf,
    b_rotation,
    local_origin,
    local_d,
    origin,
    d,
    limit,
):
    local_normal = -local_d
    hit, t, local_normal = ray_shape(
        hulls,
        sdfs,
        target_kind,
        target_size,
        hull,
        sdf,
        local_origin,
        local_d,
        limit,
    )
    return hit, t, origin + t * d, b_rotation @ local_normal


@vd.func
def cast_target(
    hulls,
    sdfs,
    target_kind,
    target_size,
    hull,
    sdf,
    b_rotation,
    b_origin,
    local_origin,
    local_d,
    kind,
    size,
    rotation,
    origin,
    d,
    limit,
):
    hit = False
    t = REAL(0.0)
    normal = -d
    point = origin
    if kind == RAY:
        hit, t, point, normal = ray_target(
            hulls,
            sdfs,
            target_kind,
            target_size,
            hull,
            sdf,
            b_rotation,
            local_origin,
            local_d,
            origin,
            d,
            limit,
        )
    elif target_kind == PLANE:
        hit, t, normal, point = cast_plane(
            hulls, kind, size, rotation, origin, b_rotation, b_origin, d, limit
        )
    elif target_kind == SDF:
        radius = bounding_radius(kind, size)
        local_normal = -local_d
        hit, t, local_normal = march_sdf(
            sdfs, sdf, local_origin, local_d, radius, limit
        )
        normal = b_rotation @ local_normal
        point = origin + t * d - radius * normal
    elif kind == SPHERE and target_kind <= CAPSULE:
        grown = target_size + vd.Vector([size[0], 0.0 * size[0], 0.0 * size[0]])
        local_normal = -local_d
        hit, t, local_normal = ray_shape(
            hulls,
            sdfs,
            target_kind,
            grown,
            hull,
            sdf,
            local_origin,
            local_d,
            limit,
        )
        normal = b_rotation @ local_normal
        point = origin + t * d - size[0] * normal
    elif target_kind != MESH:
        local_normal = -d
        local_point = origin
        hit, t, local_normal, local_point = cast_convex(
            hulls,
            kind,
            size,
            target_kind,
            target_size,
            hull,
            transposed_product(rotation, b_rotation),
            transposed_times(rotation, b_origin - origin),
            transposed_times(rotation, d),
            limit,
        )
        normal = rotation @ local_normal
        point = rotation @ local_point + origin
    return hit, t, point, normal


@vd.func
def sees(shapes, link, row, mask, body, articulation):
    """Whether a query with filter (mask, body, articulation) sees shape `row`."""
    owner = shapes.body[row]
    group = shapes.filter[row]
    seen = (group[0] & mask) != 0
    if owner >= 0:
        seen = seen and owner != body
        if articulation >= 0:
            seen = seen and link[owner, 0] != articulation
    return seen


@vd.func
def consider(
    shapes,
    link,
    q,
    surfaces,
    hulls,
    sdfs,
    row,
    triangle,
    kind,
    size,
    rotation,
    origin,
    d,
    rule,
    best,
    found,
    point,
    normal,
):
    """The nearest hit so far, `best` and `found` (shape row and triangle, -1 for none), with shape `row` tested."""
    if sees(shapes, link, row, rule[0], rule[1], rule[2]):
        hit, t, at, toward = query_target(
            shapes,
            q,
            surfaces,
            hulls,
            sdfs,
            row,
            triangle,
            kind,
            size,
            rotation,
            origin,
            d,
            best,
        )
        if hit and (t < best or found[0] < 0):
            best = t
            found = vd.Vector([row, triangle])
            point = at
            normal = toward
    return best, found, point, normal


@vd.func
def cast_world(
    shapes,
    link,
    q,
    surfaces,
    hulls,
    sdfs,
    tree,
    index,
    world,
    kind,
    size,
    rotation,
    origin,
    d,
    limit,
    rule,
):
    """The first shape of `world` the query meets within `limit`: the distance (`limit` for none), the shape row and
    triangle (-1 for none), the point and the normal. `d` is a unit direction or zero."""
    extent = 0.0 * origin
    if RAYS == 0:
        if kind != RAY:
            extent, _reach = shape_extent(kind, size, rotation)
    best = limit
    found = vd.Vector([-1, -1])
    point = origin
    normal = -d
    root = tree.roots[world]
    node = root[0]
    while node < root[1]:
        link_entry = tree.links[node]
        box = tree.bounds[node]
        enter, leave, _axis, _side = slab(
            box[0:3] - extent, box[3:6] + extent, origin, d, best
        )
        if enter <= leave:
            leaf = link_entry[1]
            if leaf != -1:
                row = leaf
                triangle = -1
                if leaf < -1:
                    triangle = -2 - leaf
                    row = tree.owners[triangle]
                best, found, point, normal = consider(
                    shapes,
                    link,
                    q,
                    surfaces,
                    hulls,
                    sdfs,
                    row,
                    triangle,
                    kind,
                    size,
                    rotation,
                    origin,
                    d,
                    rule,
                    best,
                    found,
                    point,
                    normal,
                )
            node += 1
        else:
            node = link_entry[0]
    span = index.ranges[world]
    start = span[0]
    end = span[1]
    count = end - start
    tree_world = False
    if HIERARCHY == 1:
        tree_world = count > ALL_PAIRS_LIMIT
    if tree_world:
        node = 0
        leaf = False
        while True:
            last = node
            box = index.bounds[vd.i32(index.order[start + node])]
            if not leaf:
                last = index.spans[start + node][1]
                box = index.nodes[start + node]
            enter, leave, _axis, _side = slab(
                box[0:3] - extent, box[3:6] + extent, origin, d, best
            )
            descend = False
            if enter <= leave:
                if leaf:
                    best, found, point, normal = consider(
                        shapes,
                        link,
                        q,
                        surfaces,
                        hulls,
                        sdfs,
                        vd.i32(index.order[start + node]),
                        -1,
                        kind,
                        size,
                        rotation,
                        origin,
                        d,
                        rule,
                        best,
                        found,
                        point,
                        normal,
                    )
                else:
                    descend = True
            if descend:
                child = index.children[start + node][0]
                leaf = child < 0
                node = child
                if leaf:
                    node = -child - 1
            else:
                if last == count - 1:
                    break
                node = last + 1
                leaf = True
                if node < count - 1:
                    if index.spans[start + node][0] == node:
                        leaf = False
    else:
        for p in range(start, end):
            row = vd.i32(index.order[p])
            box = index.bounds[row]
            enter, leave, _axis, _side = slab(
                box[0:3] - extent, box[3:6] + extent, origin, d, best
            )
            if enter <= leave:
                best, found, point, normal = consider(
                    shapes,
                    link,
                    q,
                    surfaces,
                    hulls,
                    sdfs,
                    row,
                    -1,
                    kind,
                    size,
                    rotation,
                    origin,
                    d,
                    rule,
                    best,
                    found,
                    point,
                    normal,
                )
    return best, found, point, normal


@vd.kernel(workgroup_size=(LANES, 1, 1))
def answer_queries(
    queries: QueryRows,
    hits: QueryHits,
    shapes: ShapeRows,
    state: BodyState,
    model: BodyModel,
    surfaces: SurfaceTriangles,
    hulls: HullTable,
    sdfs: SdfTable,
    tree: StaticTree,
    index: ShapeIndex,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        geometry = queries.geometry[i]
        cast = queries.casts[i]
        d = unit(cast[0:3])
        best, found, point, normal = cast_world(
            shapes,
            model.link,
            state.q,
            surfaces,
            hulls,
            sdfs,
            tree,
            index,
            queries.world[i],
            queries.kind[i],
            geometry[0:3],
            quaternion_matrix(geometry[6:10]),
            geometry[3:6],
            d,
            vd.max(cast[3], 0.0),
            queries.filters[i],
        )
        hits.rows[i] = found
        vd.scatter(hits.values, (i, 0), best)
        for e in vd.static(range(3)):
            vd.scatter(hits.values, (i, 1 + e), point[e])
            vd.scatter(hits.values, (i, 4 + e), normal[e])


def query_rows(real, worlds, kinds, geometry, casts, filters) -> QueryRows:
    """Device rows of a batch of queries, as `QueryRows` lays them out."""
    dtype = np.float64 if real == vd.f64 else np.float32
    return QueryRows(
        world=vd.storage.from_numpy(
            np.ascontiguousarray(worlds, dtype=np.int32)
        ),
        kind=vd.storage.from_numpy(np.ascontiguousarray(kinds, dtype=np.int32)),
        geometry=vd.storage.from_numpy(
            np.ascontiguousarray(np.reshape(geometry, (-1, 10)), dtype=dtype)
        ),
        casts=vd.storage.from_numpy(
            np.ascontiguousarray(np.reshape(casts, (-1, 4)), dtype=dtype)
        ),
        filters=vd.storage.from_numpy(
            np.ascontiguousarray(np.reshape(filters, (-1, 3)), dtype=np.int32)
        ),
    )


def query_hits(real, count: int) -> QueryHits:
    return QueryHits(
        rows=vd.storage.zeros(dtype=vd.i32, shape=(count, 2)),
        values=vd.storage.zeros(dtype=real, shape=(count, 7)),
    )


class SceneQueries(vd.Module):
    """The answers to the first `query_count` queries against a scene whose shape pool holds `shape_capacity` rows
    across `worlds`, over an index of its shapes at their current poses (`ShapeIndexing`, unswept). `query_groups`
    is the query count over `LANES`, rounded up."""

    def __init__(
        self,
        real,
        shape_capacity: int,
        worlds: int,
        *,
        hierarchy: bool = False,
        serial: bool = False,
    ) -> None:
        super().__init__()
        self.real = real
        self.capacity = int(shape_capacity)
        self.worlds = int(worlds)
        self.index = ShapeIndexing(
            real,
            shape_capacity,
            worlds,
            hierarchy=hierarchy,
            serial=serial,
            swept=False,
        )
        self.specializations = {
            REAL: real,
            PRECISE: int(real == vd.f64),
            HIERARCHY: int(bool(hierarchy)),
            RAYS: 0,
        }

    @staticmethod
    def for_scene(
        scene, hierarchy: bool | None = None, serial: bool = False
    ) -> SceneQueries:
        """Queries for the scene's current capacities; build them again after they change."""
        return SceneQueries(
            scene.real,
            scene.shapes.capacity,
            scene.worlds,
            hierarchy=scene.broadphase(hierarchy).hierarchy,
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
        settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
        queries: QueryRows,
        hits: QueryHits,
        shape_rows: vd.u32,
        query_count: vd.u32,
        query_groups: vd.u32,
    ) -> None:
        index = ShapeIndex(
            keys=vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,)),
            order=vd.storage.zeros(dtype=vd.u32, shape=(self.capacity,)),
            ranges=vd.storage.zeros(dtype=vd.i32, shape=(self.worlds, 2)),
            bounds=vd.storage.zeros(dtype=self.real, shape=(self.capacity, 6)),
            children=vd.storage.zeros(dtype=vd.i32, shape=(self.capacity, 2)),
            spans=vd.storage.zeros(dtype=vd.i32, shape=(self.capacity, 2)),
            nodes=vd.storage.zeros(dtype=self.real, shape=(self.capacity, 6)),
        )
        self.index(shapes, state.q, state.v, settings, index, shape_rows)
        answer_queries(
            queries,
            hits,
            shapes,
            state,
            model,
            surfaces,
            hulls,
            sdfs,
            tree,
            index,
            query_count,
            grid=(query_groups, 1, 1),
            specializations=self.specializations,
        )
