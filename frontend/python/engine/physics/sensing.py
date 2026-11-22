"""The articulations' contact forces and height scans in a scene, read after `islands.ContactStep`'s substeps.

`kernels.sense` writes each row's link poses, velocities and IMUs; these kernels add what needs the scene: per link
the force of its proxy's cones, and per ray the static ground under it (design.md "Sensors").
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .broadphase import PLANE_REACH, ShapeRows, StaticTree
from .kernels import (
    CONE_SIZE,
    LINKS,
    SET_STEP,
    SETTINGS,
    SensorLayout,
    Sensors,
)
from .narrowphase import SurfaceTriangles, lower_bound
from .spatial import REAL, column, quaternion_matrix
from .template import ShapeKind

LANES = 64
PLANE = int(ShapeKind.PLANE)
# A ray that meets no static shape reads this height.
MISS = -PLANE_REACH
# A triangle or plane this close to vertical is parallel to the ray.
PARALLEL = 1e-9


@vd.kernel(workgroup_size=(LANES, 1, 1))
def link_contact_forces(
    link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
    frames: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read],
    incidence_order: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    incidence: vd.TensorView[vd.u32, (vd.dyn,), vd.read],
    entries: vd.TensorView[vd.u32, (1,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    sensors: Sensors,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Per row and link the force of the last substep's cones on its proxy, along world axes: each cone's normal and
    tangent impulses over the substep, toward A on side A and away from it on side B. A torsional or rolling row
    is a moment, not a force, and is left out."""
    i = gid[0]
    if i < count:
        w = vd.i32(i) // LINKS
        link = vd.i32(i) % LINKS
        body = link_rows[w, link]
        force = vd.tensor.zeros(REAL, (3,))
        if body >= 0:
            live = vd.i32(entries[0])
            first = lower_bound(incidence_order, live, vd.u32(body))
            last = lower_bound(incidence_order, live, vd.u32(body + 1))
            for entry in range(first, last):
                code = vd.i32(incidence[entry])
                slot = code // 2
                push = vd.tensor.zeros(REAL, (3,))
                for e in vd.static(range(3)):
                    push = push + impulses[slot, e] * vd.Vector(
                        [
                            frames[slot, 3 * e],
                            frames[slot, 3 * e + 1],
                            frames[slot, 3 * e + 2],
                        ]
                    )
                if code % 2 == 1:
                    push = -push
                force = force + push
        h = settings[SET_STEP]
        for k in vd.static(range(3)):
            vd.scatter(sensors.contact_forces, (w, link, k), force[k] / h)


@vd.func
def scan_origin(layout, sensors, w, k):
    """Row `w`'s ray `k`'s origin along world axes: its offset turned by the heading of the link the scan follows,
    from that link's pose as `sense` wrote it."""
    pose = sensors.link_poses[w, layout.ray_links[w]]
    # The heading is the yaw of the link's x axis, atan2 of its rotation's (1, 0) and (0, 0) entries.
    yaw = vd.atan2(
        2.0 * (pose[3] * pose[6] + pose[4] * pose[5]),
        1.0 - 2.0 * (pose[5] * pose[5] + pose[6] * pose[6]),
    )
    cosine = vd.cos(yaw)
    sine = vd.sin(yaw)
    offset = layout.rays[w, k]
    return vd.Vector(
        [
            pose[0] + cosine * offset[0] - sine * offset[1],
            pose[1] + sine * offset[0] + cosine * offset[1],
            pose[2] + offset[2],
        ]
    )


@vd.func
def triangle_depth(geometry, origin):
    """How far below `origin` the downward ray meets a triangle (`SurfaceTriangles.geometry`), negative for a miss:
    the triangle's barycentric coordinates at the origin's x and y."""
    rotation = quaternion_matrix(geometry[6:10])
    corner = geometry[3:6]
    first = column(rotation, 0) * geometry[0]
    third = (
        column(rotation, 0) * geometry[1] + column(rotation, 1) * geometry[2]
    )
    across = origin - corner
    determinant = first[0] * third[1] - first[1] * third[0]
    depth = REAL(-1.0)
    if vd.abs(determinant) > PARALLEL:
        u = (across[0] * third[1] - across[1] * third[0]) / determinant
        t = (first[0] * across[1] - first[1] * across[0]) / determinant
        if u >= 0.0 and t >= 0.0 and u + t <= 1.0:
            depth = across[2] - u * first[2] - t * third[2]
    return depth


@vd.func
def plane_depth(geometry, origin):
    """How far below `origin` the downward ray enters a plane's solid, 0 inside it, negative for a miss."""
    normal = column(quaternion_matrix(geometry[6:10]), 2)
    above = vd.dot(normal, origin - geometry[3:6])
    depth = REAL(-1.0)
    if above <= 0.0:
        depth = REAL(0.0)
    elif normal[2] > PARALLEL:
        depth = above / normal[2]
    return depth


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cast_rays(
    layout: SensorLayout,
    sensors: Sensors,
    worlds: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
    shapes: ShapeRows,
    surfaces: SurfaceTriangles,
    tree: StaticTree,
    rays: vd.u32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Per row and ray the height where its downward ray first meets its world's static planes and mesh triangles,
    by the world's static tree, from the link poses `kernels.sense` wrote; `MISS` past them all. A static primitive,
    hull or field is not ground the scan sees."""
    i = gid[0]
    if i < count:
        w = vd.i32(i) // vd.i32(rays)
        k = vd.i32(i) % vd.i32(rays)
        if k < layout.counts[w, 1]:
            origin = scan_origin(layout, sensors, w, k)
            root = tree.roots[worlds[link_rows[w, 0]]]
            best = REAL(PLANE_REACH)
            node = root[0]
            while node < root[1]:
                link = tree.links[node]
                box = tree.bounds[node]
                if (
                    box[0] <= origin[0]
                    and origin[0] <= box[3]
                    and box[1] <= origin[1]
                    and origin[1] <= box[4]
                    and box[2] <= origin[2]
                    and origin[2] - best <= box[5]
                ):
                    leaf = link[1]
                    depth = REAL(-1.0)
                    if leaf < -1:
                        depth = triangle_depth(
                            surfaces.geometry[-2 - leaf], origin
                        )
                    elif leaf >= 0:
                        if shapes.kind[leaf] == PLANE:
                            depth = plane_depth(shapes.geometry[leaf], origin)
                    if depth >= 0.0 and depth < best:
                        best = depth
                    node += 1
                else:
                    node = link[0]
            height = REAL(MISS)
            if best < PLANE_REACH:
                height = origin[2] - best
            vd.scatter(sensors.heights, (w, k), height)
