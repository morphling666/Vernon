"""The articulations' contact forces and height scans in a scene, read after `islands.ContactStep`'s substeps.

`kernels.sense` writes each row's link poses, velocities and IMUs; these kernels add what needs the scene: per link
the force of its proxy's cones, and per ray the first shape under it (design.md "Sensors", "Scene queries").
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .broadphase import PLANE_REACH, ShapeIndex, ShapeRows, StaticTree
from .kernels import (
    CONE_SIZE,
    LINKS,
    SET_STEP,
    SETTINGS,
    SensorLayout,
    Sensors,
)
from .narrowphase import (
    POINT_FIELDS,
    HullTable,
    SdfTable,
    SurfaceTriangles,
    lower_bound,
)
from .queries import RAY, cast_world
from .spatial import REAL

LANES = 64
# A ray that meets no shape reads this height.
MISS = -PLANE_REACH
# A reported contact point's fields (`ContactReport.values`).
REPORT_FIELDS = 9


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


@vd.params
class ContactReport:
    """The contact points of the last substep that touch, between two shapes of which one reports its contacts
    (`ShapeRows.report`), in no particular order."""

    # The points found, which may pass the rows; the points past them are dropped.
    count: vd.TensorView[vd.u32, (1,), vd.read_write]
    # Per point its pair's shape rows: a, then b, or b's triangle leaf (`broadphase.triangle_leaf`) on a mesh.
    shapes: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write]
    # Per point where it is, the normal pushing a away from b, and the force on a over the substep, along world axes.
    values: vd.TensorView[REAL, (vd.dyn, REPORT_FIELDS), vd.write]


@vd.kernel(workgroup_size=(1, 1, 1))
def clear_report(report: ContactReport) -> None:
    report.count[0] = vd.u32(0)


@vd.kernel(workgroup_size=(LANES, 1, 1))
def report_contacts(
    shapes: ShapeRows,
    owners: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    pairs: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pair_counts: vd.TensorView[vd.u32, (2,), vd.read],
    contact_slots: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    contact_points: vd.TensorView[REAL, (vd.dyn, POINT_FIELDS), vd.read],
    frames: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read],
    impulses: vd.TensorView[REAL, (vd.dyn, CONE_SIZE), vd.read],
    live: vd.TensorView[vd.u32, (1,), vd.read],
    settings: vd.TensorView[REAL, (SETTINGS,), vd.read],
    report: ContactReport,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Live slot `c`'s point into the report when it touches, pressed by its normal impulse or at no gap, and either
    shape reports. Its force is the cone's normal and tangent impulses over the substep, as `link_contact_forces`
    takes them."""
    c = gid[0]
    if c < live[0]:
        slot = vd.i32(c)
        pair = contact_slots[slot]
        # A stale slot names a pair past the written ones (`ContactBuffer`).
        if pair >= 0 and pair < vd.i32(pair_counts[0]):
            a = pairs[pair, 0]
            leaf = pairs[pair, 1]
            b = leaf
            if b < -1:
                b = owners[-2 - b]
            record = contact_points[slot]
            touches = impulses[slot, 0] > 0.0 or record[6] <= 0.0
            if touches and (shapes.report[a] != 0 or shapes.report[b] != 0):
                at = vd.atomic_add(report.count, 0, vd.u32(1))
                if at < vd.u32(report.shapes.shape[0]):
                    row = vd.i32(at)
                    h = settings[SET_STEP]
                    vd.scatter(report.shapes, (row, 0), a)
                    vd.scatter(report.shapes, (row, 1), leaf)
                    for k in vd.static(range(3)):
                        force = REAL(0.0)
                        for e in vd.static(range(3)):
                            force = (
                                force
                                + impulses[slot, e] * frames[slot, 3 * e + k]
                            )
                        vd.scatter(
                            report.values,
                            (row, k),
                            0.5 * (record[k] + record[3 + k]),
                        )
                        vd.scatter(report.values, (row, 3 + k), frames[slot, k])
                        vd.scatter(report.values, (row, 6 + k), force / h)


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


@vd.kernel(workgroup_size=(LANES, 1, 1))
def cast_rays(
    layout: SensorLayout,
    sensors: Sensors,
    worlds: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    link: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    link_rows: vd.TensorView[vd.i32, (vd.dyn, LINKS), vd.read],
    shapes: ShapeRows,
    q: vd.TensorView[REAL, (vd.dyn, 7), vd.read],
    surfaces: SurfaceTriangles,
    hulls: HullTable,
    sdfs: SdfTable,
    tree: StaticTree,
    index: ShapeIndex,
    rows: vd.u32,
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    local: Annotated[
        vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")
    ],
) -> None:
    """A workgroup per row, its lanes striding the row's rays: the height where each ray, cast down from the link
    poses `kernels.sense` wrote, first meets a shape of the row's world other than the row's own links
    (`queries.cast_world` over `index` at the step's end poses); `MISS` past them all. The grid does not depend on
    the rays' capacity, so the layout may grow without a recook."""
    if group[0] < rows:
        w = vd.i32(group[0])
        down = vd.Vector([REAL(0.0), REAL(0.0), REAL(-1.0)])
        rule = vd.Vector([-1, -1, w])
        for k in range(vd.i32(local[0]), layout.counts[w, 1], LANES):
            origin = scan_origin(layout, sensors, w, k)
            best, found, _point, _normal = cast_world(
                shapes,
                link,
                q,
                surfaces,
                hulls,
                sdfs,
                tree,
                index,
                worlds[link_rows[w, 0]],
                RAY,
                0.0 * origin,
                vd.tensor.eye(REAL, 3),
                origin,
                down,
                REAL(PLANE_REACH),
                rule,
            )
            height = REAL(MISS)
            if found[0] >= 0:
                height = origin[2] - best
            vd.scatter(sensors.heights, (w, k), height)
