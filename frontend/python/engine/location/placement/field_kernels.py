"""Nearest segments of sets of segments to points, as VernonDSL CPU kernels.

Points are grouped into buckets of nearby points. For each bucket a first
pass keeps the segments that may be nearest to some point of it, those
within a spread of it, and for a signed set the edges a ray toward +x from
it may cross. A second pass reads them per point:

- `nearest`: the least offset distance and its segment, negated inside a
  signed set's rings (even-odd crossings);
- `blended`: a quantity linear along polylines, blended by distance among
  the polylines that meet the nearest one.

The kernels run in a CPU session of their own, so they neither need nor
disturb the session a renderer may have selected.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Annotated

import numpy as np
import vernon_dsl as vd

# Cells per side of a leaf grid's bucket.
_GRID_BUCKET = 16
# Meters per side of a bucket of scattered points.
_SCATTER_BUCKET_M = 8.0
WORKGROUP = 64
# Out of reach a distance reads this, and infinite once read back. Passed as
# a parameter rather than written as a literal: kernels round unsuffixed
# float literals to f32, and some releases fail to print this one.
_FAR = 1.0e30
# How far `blended` looks for the nearest polyline: everywhere it is read.
_BLEND_REACH_M = 1.0e6


@vd.func
def _along(
    px: vd.f64,
    py: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
) -> vd.f64:
    """The parameter of the point of segment a..b nearest p."""
    abx = bx - ax
    aby = by - ay
    return vd.clamp(
        ((px - ax) * abx + (py - ay) * aby)
        / vd.max(abx * abx + aby * aby, 1.0e-12),
        0.0,
        1.0,
    )


@vd.func
def _gap(
    px: vd.f64,
    py: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
    t: vd.f64,
) -> vd.f64:
    gx = px - ax - (bx - ax) * t
    gy = py - ay - (by - ay) * t
    return vd.sqrt(gx * gx + gy * gy)


@vd.func
def _offset_distance(
    px: vd.f64,
    py: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
    offset: vd.f64,
) -> vd.f64:
    t = _along(px, py, ax, ay, bx, by)
    return _gap(px, py, ax, ay, bx, by, t) - offset


@vd.func
def _box_bound(
    x0: vd.f64,
    y0: vd.f64,
    x1: vd.f64,
    y1: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
    offset: vd.f64,
) -> vd.f64:
    """The most the distance to a segment reaches over a box: it is convex,
    so the most is at a corner."""
    return vd.max(
        vd.max(
            _offset_distance(x0, y0, ax, ay, bx, by, offset),
            _offset_distance(x0, y1, ax, ay, bx, by, offset),
        ),
        vd.max(
            _offset_distance(x1, y0, ax, ay, bx, by, offset),
            _offset_distance(x1, y1, ax, ay, bx, by, offset),
        ),
    )


@vd.func
def _keeps_near(
    x0: vd.f64,
    y0: vd.f64,
    x1: vd.f64,
    y1: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
    offset: vd.f64,
    within: vd.f64,
) -> bool:
    """Whether the segment may lie within `within` of some point of the box."""
    half = 0.5 * vd.sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0))
    center = _offset_distance(
        0.5 * (x0 + x1), 0.5 * (y0 + y1), ax, ay, bx, by, offset
    )
    return center - half <= within


@vd.func
def _may_cross(
    x0: vd.f64,
    y0: vd.f64,
    y1: vd.f64,
    ax: vd.f64,
    ay: vd.f64,
    bx: vd.f64,
    by: vd.f64,
) -> bool:
    return (
        vd.max(ay, by) >= y0 and vd.min(ay, by) <= y1 and vd.max(ax, bx) >= x0
    )


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _cull_count(
    boxes: vd.TensorView[vd.f64, (vd.dyn, 4), vd.read],
    candidates: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pool: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    ends: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    offsets: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    within: vd.TensorView[vd.f64, (vd.dyn,), vd.write],
    counts: vd.TensorView[vd.i32, (vd.dyn, 2), vd.write],
    buckets: vd.u32,
    reach: vd.f64,
    spread: vd.f64,
    signed: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    b = gid[0]
    if b < buckets:
        x0 = boxes[b, 0]
        y0 = boxes[b, 1]
        x1 = boxes[b, 2]
        y1 = boxes[b, 3]
        # The least bound over the segments bounds the nearest's distance
        # from every point of the box.
        bound = reach
        for k in range(candidates[b, 0], candidates[b, 1]):
            s = pool[k]
            bound = vd.min(
                bound,
                _box_bound(
                    x0,
                    y0,
                    x1,
                    y1,
                    starts[s, 0],
                    starts[s, 1],
                    ends[s, 0],
                    ends[s, 1],
                    offsets[s],
                ),
            )
        keep = vd.max(bound, spread)
        near = 0
        crossing = 0
        for k in range(candidates[b, 0], candidates[b, 1]):
            s = pool[k]
            ax = starts[s, 0]
            ay = starts[s, 1]
            bx = ends[s, 0]
            by = ends[s, 1]
            if _keeps_near(x0, y0, x1, y1, ax, ay, bx, by, offsets[s], keep):
                near += 1
            if signed != 0:
                if _may_cross(x0, y0, y1, ax, ay, bx, by):
                    crossing += 1
        within[b] = keep
        counts[b, 0] = near
        counts[b, 1] = crossing


# Each bucket fills its own range of `near` and `cross`, from `first`; the
# compiler cannot prove the ranges apart, so each store is an atomic add into
# zeroed storage, which adds to every element once.
@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _cull_fill(
    boxes: vd.TensorView[vd.f64, (vd.dyn, 4), vd.read],
    candidates: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    pool: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    ends: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    offsets: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    within: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    first: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    near: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    cross: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    buckets: vd.u32,
    signed: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    b = gid[0]
    if b < buckets:
        x0 = boxes[b, 0]
        y0 = boxes[b, 1]
        x1 = boxes[b, 2]
        y1 = boxes[b, 3]
        keep = within[b]
        at_near = first[b, 0]
        at_cross = first[b, 1]
        for k in range(candidates[b, 0], candidates[b, 1]):
            s = pool[k]
            ax = starts[s, 0]
            ay = starts[s, 1]
            bx = ends[s, 0]
            by = ends[s, 1]
            if _keeps_near(x0, y0, x1, y1, ax, ay, bx, by, offsets[s], keep):
                vd.atomic_add(near, at_near, s)
                at_near += 1
            if signed != 0:
                if _may_cross(x0, y0, y1, ax, ay, bx, by):
                    vd.atomic_add(cross, at_cross, s)
                    at_cross += 1


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _distance(
    points: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    bucket_of: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    ends: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    offsets: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    first: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    near: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    cross: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    distance: vd.TensorView[vd.f64, (vd.dyn,), vd.write],
    nearest: vd.TensorView[vd.i32, (vd.dyn,), vd.write],
    count: vd.u32,
    reach: vd.f64,
    far: vd.f64,
    signed: vd.u32,
    keep_segments: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        px = points[i, 0]
        py = points[i, 1]
        b = bucket_of[i]
        best = far
        segment = -1
        for k in range(first[b, 0], first[b + 1, 0]):
            s = near[k]
            d = _offset_distance(
                px,
                py,
                starts[s, 0],
                starts[s, 1],
                ends[s, 0],
                ends[s, 1],
                offsets[s],
            )
            if d < best:
                best = d
                segment = s
        if best > reach:
            best = far
            segment = -1
        if signed != 0:
            inside = False
            for k in range(first[b, 1], first[b + 1, 1]):
                e = cross[k]
                xj = starts[e, 0]
                yj = starts[e, 1]
                xi = ends[e, 0]
                yi = ends[e, 1]
                if (yj > py) != (yi > py):
                    if px < (xi - xj) * (py - yj) / (yi - yj) + xj:
                        inside = not inside
            if inside:
                best = -best
        distance[i] = best
        if keep_segments != 0:
            nearest[i] = segment


@vd.func
def _blend_weight(d: vd.f64, radius: vd.f64, core: vd.f64) -> vd.f64:
    fade = vd.max(1.0 - d / radius, 0.0)
    return fade * fade / ((d + core) * (d + core))


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _blend(
    points: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    bucket_of: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    starts: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    ends: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    values: vd.TensorView[vd.f64, (vd.dyn, 2), vd.read],
    owner: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    meets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    meets_of: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    first: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read],
    near: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    out: vd.TensorView[vd.f64, (vd.dyn,), vd.write],
    count: vd.u32,
    radius: vd.f64,
    core: vd.f64,
    far: vd.f64,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        px = points[i, 0]
        py = points[i, 1]
        b = bucket_of[i]
        best = far
        nearest_value = 0.0
        primary = -1
        for k in range(first[b, 0], first[b + 1, 0]):
            s = near[k]
            ax = starts[s, 0]
            ay = starts[s, 1]
            bx = ends[s, 0]
            by = ends[s, 1]
            t = _along(px, py, ax, ay, bx, by)
            d = _gap(px, py, ax, ay, bx, by, t)
            if d < best:
                best = d
                nearest_value = values[s, 0] + (values[s, 1] - values[s, 0]) * t
                primary = owner[s]
        # Each polyline counts once, at its nearest segment; a bucket's
        # segments come grouped by polyline, so a run is one polyline.
        meets_base = meets_of[b, 0] + primary * meets_of[b, 1]
        total = 0.0
        weighted = 0.0
        run = -1
        run_d = far
        run_value = 0.0
        for k in range(first[b, 0], first[b + 1, 0]):
            s = near[k]
            if owner[s] != run:
                if run >= 0 and meets[meets_base + run] != 0:
                    w = _blend_weight(run_d, radius, core)
                    total += w
                    weighted += w * run_value
                run = owner[s]
                run_d = far
            ax = starts[s, 0]
            ay = starts[s, 1]
            bx = ends[s, 0]
            by = ends[s, 1]
            t = _along(px, py, ax, ay, bx, by)
            d = _gap(px, py, ax, ay, bx, by, t)
            if d < run_d:
                run_d = d
                run_value = values[s, 0] + (values[s, 1] - values[s, 0]) * t
        if run >= 0 and meets[meets_base + run] != 0:
            w = _blend_weight(run_d, radius, core)
            total += w
            weighted += w * run_value
        if total > 0.0:
            out[i] = weighted / total
        else:
            out[i] = nearest_value


@dataclass(frozen=True)
class Segments:
    """Segments `starts` to `ends`, each read `offsets` nearer than it is: a
    road's or waterway's half width, 0 for a ring's edges."""

    starts: np.ndarray
    ends: np.ndarray
    offsets: np.ndarray
    lo: np.ndarray = field(init=False, repr=False, compare=False)
    hi: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        starts = np.asarray(self.starts, np.float64).reshape(-1, 2)
        ends = np.asarray(self.ends, np.float64).reshape(-1, 2)
        offsets = np.asarray(self.offsets, np.float64).reshape(-1)
        object.__setattr__(self, "starts", starts)
        object.__setattr__(self, "ends", ends)
        object.__setattr__(self, "offsets", offsets)
        object.__setattr__(
            self, "lo", np.minimum(starts, ends) - offsets[:, None]
        )
        object.__setattr__(
            self, "hi", np.maximum(starts, ends) + offsets[:, None]
        )

    def __len__(self) -> int:
        return self.starts.shape[0]

    def candidates(self, lo: np.ndarray, hi: np.ndarray, reach: float, signed):
        """The segments that may be within `reach` of the box `lo`..`hi`,
        and for a signed set also those a ray toward +x from it may cross,
        in their order."""
        keep = np.all(self.hi >= lo - reach, axis=1) & np.all(
            self.lo <= hi + reach, axis=1
        )
        if signed:
            keep |= (
                (self.hi[:, 1] >= lo[1])
                & (self.lo[:, 1] <= hi[1])
                & (self.hi[:, 0] >= lo[0])
            )
        return np.nonzero(keep)[0]


@dataclass(frozen=True)
class Polylines:
    """A quantity linear along polylines: `values` (S, 2) at each segment's
    start and end, `owner` (S,) its polyline, whose segments must be
    consecutive, and `meets` (P, P) which polylines blend with which."""

    segments: Segments
    values: np.ndarray
    owner: np.ndarray
    meets: np.ndarray
    flat_meets: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self):
        owner = np.asarray(self.owner, np.int32)
        if np.any(np.diff(owner) < 0):
            raise ValueError("a polyline's segments must be consecutive")
        object.__setattr__(self, "owner", owner)
        object.__setattr__(
            self, "flat_meets", np.asarray(self.meets, np.int32).ravel()
        )


@dataclass(frozen=True)
class Buckets:
    """Points reordered so each bucket's are together, `bucket_of` per
    point, with each bucket's box `boxes` (x0, y0, x1, y1) and `order`, the
    original index of each reordered point."""

    points: np.ndarray
    bucket_of: np.ndarray
    boxes: np.ndarray
    order: np.ndarray

    @staticmethod
    def grid(cells: np.ndarray, resolution: int) -> Buckets:
        """A leaf's cell centers, u fastest, in square blocks of cells."""
        side = max(1, resolution // _GRID_BUCKET)
        block = resolution // side
        order = _grid_order(resolution, side)
        points = np.ascontiguousarray(cells.reshape(-1, 2)[order])
        blocks = points.reshape(side * side, block * block, 2)
        boxes = np.concatenate([blocks.min(axis=1), blocks.max(axis=1)], axis=1)
        bucket_of = np.repeat(
            np.arange(side * side, dtype=np.int32), block * block
        )
        return Buckets(points, bucket_of, boxes, order)

    @staticmethod
    def scatter(points: np.ndarray) -> Buckets:
        """Any points, in squares of `_SCATTER_BUCKET_M`."""
        points = np.asarray(points, np.float64).reshape(-1, 2)
        if points.shape[0] == 0:
            return Buckets(
                points,
                np.zeros(0, np.int32),
                np.zeros((0, 4)),
                np.zeros(0, int),
            )
        cell = np.floor(
            (points - points.min(axis=0)) / _SCATTER_BUCKET_M
        ).astype(np.int64)
        key = cell[:, 0] * (int(cell[:, 1].max()) + 1) + cell[:, 1]
        order = np.argsort(key, kind="stable")
        key = key[order]
        sorted_points = np.ascontiguousarray(points[order])
        change = key[1:] != key[:-1]
        heads = np.flatnonzero(np.r_[True, change])
        bucket_of = np.r_[0, np.cumsum(change)].astype(np.int32)
        boxes = np.concatenate(
            [
                np.minimum.reduceat(sorted_points, heads, axis=0),
                np.maximum.reduceat(sorted_points, heads, axis=0),
            ],
            axis=1,
        )
        return Buckets(sorted_points, bucket_of, boxes, order)

    def restore(self, values: np.ndarray) -> np.ndarray:
        """`values` per reordered point, back in the points' order."""
        out = np.empty_like(values)
        out[self.order] = values
        return out


_GRID_ORDERS: dict[tuple[int, int], np.ndarray] = {}


def _grid_order(resolution: int, side: int) -> np.ndarray:
    key = (resolution, side)
    if key not in _GRID_ORDERS:
        block = resolution // side
        _GRID_ORDERS[key] = (
            np.arange(resolution * resolution)
            .reshape(side, block, side, block)
            .transpose(0, 2, 1, 3)
            .ravel()
        )
    return _GRID_ORDERS[key]


@dataclass(frozen=True)
class Nearest:
    """Per point its least offset distance to a set within reach, negative
    inside a signed set's rings, infinite beyond reach; and the segment
    attaining it, -1 beyond reach, None where not asked for."""

    distance: np.ndarray
    segment: np.ndarray | None


def nearest(
    queries: list[tuple[Buckets, Segments]],
    reach: float,
    signed: bool,
    segments: bool = True,
) -> list[Nearest]:
    """Each query's points' nearest segments of its set, all queries in one
    pass of the kernels: they may share a set or each have their own, like
    a partition's leaves. Without `segments`, only the distances: a launch
    pays for every element of its outputs."""
    if not queries or all(b.points.shape[0] == 0 for b, _ in queries):
        return [_no_nearest(b.points.shape[0]) for b, _ in queries]
    batch = _Batch(
        [b for b, _ in queries], [s for _, s in queries], reach, signed
    )
    flag = np.uint32(1 if signed else 0)
    with session():
        culled = batch.cull(spread=-_FAR)
        n = batch.points.shape[0]
        distance = vd.storage.zeros(dtype=vd.f64, shape=(n,))
        segment = vd.storage.zeros(dtype=vd.i32, shape=(n if segments else 1,))
        _distance(
            vd.storage.from_numpy(batch.points),
            vd.storage.from_numpy(batch.bucket_of),
            culled.starts,
            culled.ends,
            culled.offsets,
            culled.first,
            culled.near,
            culled.cross,
            distance,
            segment,
            np.uint32(n),
            np.float64(reach),
            np.float64(_FAR),
            flag,
            np.uint32(1 if segments else 0),
            grid=groups(n),
        )
        out = distance.to_numpy()
        index = segment.to_numpy() if segments else None
    out[np.abs(out) >= _FAR] *= np.inf
    results = []
    for q, (buckets, _) in enumerate(queries):
        span = batch.point_span(q)
        local = None
        if index is not None:
            local = buckets.restore(
                np.where(index[span] >= 0, index[span] - batch.set_base[q], -1)
            )
        results.append(Nearest(buckets.restore(out[span]), local))
    return results


def blended(
    queries: list[tuple[Buckets, Polylines]], radius: float, core: float
) -> list[np.ndarray]:
    """Each query's polylines' quantity at its points: on the nearest
    polyline its value there, blended with the polylines meeting it within
    `radius` by weights (1 - d / radius)^2 / (d + core)^2, each at its
    nearest point, so the quantity is continuous where they meet."""
    if not queries or all(b.points.shape[0] == 0 for b, _ in queries):
        return [np.zeros(b.points.shape[0]) for b, _ in queries]
    # Polylines and their segments are one to one, so both are laid out in
    # the same order.
    lines, line_index = _distinct([p for _, p in queries])
    batch = _Batch(
        [b for b, _ in queries],
        [p.segments for _, p in queries],
        _BLEND_REACH_M,
        False,
    )
    value_of = np.concatenate([p.values for p in lines] + [np.zeros((1, 2))])
    owner = np.concatenate([p.owner for p in lines] + [np.zeros(1, np.int32)])
    meets = np.concatenate([p.flat_meets for p in lines])
    meets_base = np.cumsum([0] + [p.flat_meets.shape[0] for p in lines])
    meets_of = np.concatenate(
        [
            np.tile(
                [meets_base[line_index[q]], p.meets.shape[0]],
                (buckets.boxes.shape[0], 1),
            )
            for q, (buckets, p) in enumerate(queries)
        ]
    ).astype(np.int32)
    with session():
        culled = batch.cull(spread=radius)
        n = batch.points.shape[0]
        out = vd.storage.zeros(dtype=vd.f64, shape=(n,))
        put = vd.storage.from_numpy
        _blend(
            put(batch.points),
            put(batch.bucket_of),
            culled.starts,
            culled.ends,
            put(value_of),
            put(owner),
            put(_nonempty(meets, np.int32)),
            put(meets_of),
            culled.first,
            culled.near,
            out,
            np.uint32(n),
            np.float64(radius),
            np.float64(core),
            np.float64(_FAR),
            grid=groups(n),
        )
        values = out.to_numpy()
    return [
        buckets.restore(values[batch.point_span(q)])
        for q, (buckets, _) in enumerate(queries)
    ]


@dataclass
class _Culled:
    starts: object
    ends: object
    offsets: object
    first: object
    near: object
    cross: object


class _Batch:
    """Queries' points, buckets and candidate segments laid end to end."""

    def __init__(self, buckets, sets, reach, signed):
        self.reach, self.signed = reach, signed
        self.distinct_sets, self.set_index = _distinct(sets)
        base = np.cumsum([0] + [len(s) for s in self.distinct_sets])
        self.set_base = [base[i] for i in self.set_index]
        boxes, candidates, pool, points, bucket_of = [], [], [], [], []
        self._point_at = [0]
        pool_size = bucket_base = 0
        for q, (bucket, segments) in enumerate(zip(buckets, sets, strict=True)):
            count = bucket.boxes.shape[0]
            mine = (
                segments.candidates(
                    bucket.boxes[:, :2].min(axis=0),
                    bucket.boxes[:, 2:].max(axis=0),
                    reach,
                    signed,
                )
                if count and len(segments)
                else np.zeros(0, np.int64)
            )
            pool.append(mine + self.set_base[q])
            candidates.append(
                np.tile([pool_size, pool_size + mine.shape[0]], (count, 1))
            )
            pool_size += mine.shape[0]
            boxes.append(bucket.boxes)
            points.append(bucket.points)
            bucket_of.append(bucket.bucket_of + bucket_base)
            bucket_base += count
            self._point_at.append(self._point_at[-1] + bucket.points.shape[0])
        self.boxes = np.concatenate(boxes)
        self.candidates = np.concatenate(candidates).astype(np.int32)
        self.pool = _nonempty(np.concatenate(pool).astype(np.int32), np.int32)
        self.points = np.concatenate(points)
        self.bucket_of = np.concatenate(bucket_of).astype(np.int32)

    def point_span(self, query: int) -> slice:
        return slice(self._point_at[query], self._point_at[query + 1])

    def cull(self, spread: float) -> _Culled:
        """Each bucket's segments that may be nearest to or within `spread`
        of its points, and for a signed set the edges a ray may cross."""
        sets = self.distinct_sets
        put = vd.storage.from_numpy
        starts = put(
            np.concatenate([s.starts for s in sets] + [np.zeros((1, 2))])
        )
        ends = put(np.concatenate([s.ends for s in sets] + [np.zeros((1, 2))]))
        offsets = put(np.concatenate([s.offsets for s in sets] + [np.zeros(1)]))
        buckets = self.boxes.shape[0]
        flag = np.uint32(1 if self.signed else 0)
        boxes, candidates, pool = (
            put(self.boxes),
            put(self.candidates),
            put(self.pool),
        )
        within = vd.storage.zeros(dtype=vd.f64, shape=(buckets,))
        counts = vd.storage.zeros(dtype=vd.i32, shape=(buckets, 2))
        _cull_count(
            boxes,
            candidates,
            pool,
            starts,
            ends,
            offsets,
            within,
            counts,
            np.uint32(buckets),
            np.float64(self.reach),
            np.float64(spread),
            flag,
            grid=groups(buckets),
        )
        first = np.zeros((buckets + 1, 2), np.int32)
        np.cumsum(counts.to_numpy(), axis=0, out=first[1:])
        first_view = put(first)
        near = vd.storage.zeros(dtype=vd.i32, shape=(max(1, first[-1, 0]),))
        cross = vd.storage.zeros(dtype=vd.i32, shape=(max(1, first[-1, 1]),))
        _cull_fill(
            boxes,
            candidates,
            pool,
            starts,
            ends,
            offsets,
            within,
            first_view,
            near,
            cross,
            np.uint32(buckets),
            flag,
            grid=groups(buckets),
        )
        return _Culled(starts, ends, offsets, first_view, near, cross)


def _distinct(items) -> tuple[list, list[int]]:
    """`items` without repeats, by identity, and each item's place among
    them."""
    seen: dict[int, int] = {}
    out, index = [], []
    for item in items:
        if id(item) not in seen:
            seen[id(item)] = len(out)
            out.append(item)
        index.append(seen[id(item)])
    return out, index


def groups(count: int) -> tuple[int, int, int]:
    """The grid launching one invocation per item of `count`."""
    return ((count + WORKGROUP - 1) // WORKGROUP, 1, 1)


def _nonempty(values: np.ndarray, dtype) -> np.ndarray:
    return values if values.shape[0] else np.zeros(1, dtype)


def _no_nearest(count: int) -> Nearest:
    return Nearest(np.full(count, np.inf), np.full(count, -1, np.int32))


_SESSION: vd.RuntimeSession | None = None


def session() -> vd.RuntimeSession:
    """The CPU session the placement kernels run in."""
    global _SESSION
    if _SESSION is None:
        _SESSION = vd.RuntimeSession(arch=vd.cpu)
    return _SESSION


def warm() -> None:
    """Compiles the kernels now rather than at their first use."""
    points = Buckets.scatter(np.zeros((1, 2)))
    square = Segments(
        np.array([[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]),
        np.array([[1.0, -1.0], [1.0, 1.0], [-1.0, 1.0], [-1.0, -1.0]]),
        np.zeros(4),
    )
    nearest([(points, square)], 1.0, True)
    lines = Polylines(square, np.zeros((4, 2)), np.zeros(4), np.ones((1, 1)))
    blended([(points, lines)], 1.0, 0.5)
