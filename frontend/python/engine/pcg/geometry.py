"""Vectorized planar geometry in chart meters."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from scipy.spatial import cKDTree

_BLOCK = 1 << 20
_EDGES_PER_BUCKET = 4


def ring_bounds(ring: np.ndarray) -> np.ndarray:
    return np.concatenate([ring.min(axis=0), ring.max(axis=0)])


def points_in_ring(points: np.ndarray, ring: np.ndarray) -> np.ndarray:
    """Even-odd containment; `ring` may be open or closed."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    inside = np.zeros(points.shape[0], dtype=np.bool_)
    if points.shape[0] == 0 or ring.shape[0] < 3:
        return inside
    a = ring
    b = np.roll(ring, -1, axis=0)
    step = max(1, _BLOCK // max(1, a.shape[0]))
    for start in range(0, points.shape[0], step):
        p = points[start : start + step, None, :]
        ay, by = a[None, :, 1], b[None, :, 1]
        crosses = (ay > p[..., 1]) != (by > p[..., 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            x_at = a[None, :, 0] + (p[..., 1] - ay) * (
                (b[None, :, 0] - a[None, :, 0]) / (by - ay)
            )
        hits = crosses & (p[..., 0] < x_at)
        inside[start : start + step] = (np.count_nonzero(hits, axis=1) & 1) == 1
    return inside


def ring_edges(rings: Sequence[np.ndarray]):
    """Closed boundary edges of every ring with >= 3 vertices, batched.

    Returns `(ids, start, count, a, b)`: input index per kept ring, and its
    edges `a[start:start+count] -> b[...]`; None when no ring qualifies.
    """
    ids = [i for i, r in enumerate(rings) if len(r) >= 3]
    if not ids:
        return None
    parts = [np.asarray(rings[i], dtype=np.float64).reshape(-1, 2) for i in ids]
    n = np.array([p.shape[0] for p in parts], dtype=np.int64)
    points = np.concatenate(parts)
    first = np.concatenate([[0], np.cumsum(n)[:-1]])
    last = first + n - 1
    closed = np.all(points[first] == points[last], axis=1)
    count = np.where(closed, n - 1, n)
    start = np.concatenate([[0], np.cumsum(count)[:-1]])
    local = np.arange(int(count.sum())) - np.repeat(start, count)
    ring = np.repeat(np.arange(len(ids)), count)
    src = first[ring] + local
    dst = np.where(local + 1 < n[ring], src + 1, first[ring])
    a, b = points[src], points[dst]
    # A closed ring's last edge ends on its duplicated first vertex.
    return np.asarray(ids, np.int64), start, count, a, b


def rasterize_rings(
    rings: Sequence[np.ndarray],
    origin: np.ndarray,
    step: float,
    shape: tuple[int, int],
) -> np.ndarray:
    """Union of rings sampled at cell centers `origin + (i + 0.5) * step`.

    Exact scanline fill with the same half-open crossing rule as
    `points_in_ring`, so it equals testing every center, at a cost
    proportional to edges x rows instead of points x edges.
    """
    nx, ny = shape
    out = np.zeros((nx, ny), dtype=np.bool_)
    edges = ring_edges(rings)
    if edges is None:
        return out
    _, start, count, a, b = edges
    # Centers computed exactly as callers sampling points would, so every
    # comparison below is the same float comparison `points_in_ring` makes.
    xs = origin[0] + (np.arange(nx) + 0.5) * step
    ys = origin[1] + (np.arange(ny) + 0.5) * step
    ring = np.repeat(np.arange(start.size), count)
    # Edge (a, b) crosses row y iff min(ay, by) <= y < max(ay, by).
    j0 = np.searchsorted(ys, np.minimum(a[:, 1], b[:, 1]), side="left")
    j1 = np.searchsorted(ys, np.maximum(a[:, 1], b[:, 1]), side="left")
    rows = j1 - j0
    if rows.sum() == 0:
        return out
    edge = np.repeat(np.arange(a.shape[0]), rows)
    j = j0[edge] + (
        np.arange(edge.size) - np.repeat(np.cumsum(rows) - rows, rows)
    )
    y = ys[j]
    ea, eb = a[edge], b[edge]
    x = ea[:, 0] + (y - ea[:, 1]) * (
        (eb[:, 0] - ea[:, 0]) / (eb[:, 1] - ea[:, 1])
    )
    order = np.lexsort((x, j, ring[edge]))
    x, j, r = x[order], j[order], ring[edge][order]
    group = np.ones(x.size, np.bool_)
    group[1:] = (j[1:] != j[:-1]) | (r[1:] != r[:-1])
    group_start = np.maximum.accumulate(np.where(group, np.arange(x.size), 0))
    is_start = ((np.arange(x.size) - group_start) & 1) == 0
    # Inside iff an odd number of crossings lies strictly right of the
    # center, i.e. center x in [x_2k, x_2k+1).
    x0, x1, row = x[is_start], x[~is_start], j[is_start]
    i0 = np.searchsorted(xs, x0, side="left")
    i1 = np.searchsorted(xs, x1, side="left")
    span = i1 > i0
    diff = np.zeros((ny, nx + 1), dtype=np.int64)
    np.add.at(diff, (row[span], i0[span]), 1)
    np.add.at(diff, (row[span], i1[span]), -1)
    return (np.cumsum(diff[:, :nx], axis=1) > 0).T


class RingSet:
    """Static rings with batched even-odd containment queries.

    Candidate (point, ring) pairs come from per-size-class kd-trees over
    ring bbox centers, so tiny buildings and city-sized parks both prefilter
    tightly; the crossing test then runs over all (pair, edge) rows at once.
    Ring indices refer to the input sequence (rings with < 3 vertices never
    contain anything).
    """

    def __init__(self, rings: Sequence[np.ndarray]):
        self._n = len(rings)
        self._classes: list[tuple[cKDTree, np.ndarray, float]] = []
        edges = ring_edges(rings)
        if edges is None:
            self._ids = np.zeros(0, np.int64)
            return
        self._ids, self._start, self._count, self._a, self._b = edges
        self._lo = np.minimum.reduceat(self._a, self._start, axis=0)
        self._hi = np.maximum.reduceat(self._a, self._start, axis=0)
        self._build_buckets()
        center = 0.5 * (self._lo + self._hi)
        half = 0.5 * np.linalg.norm(self._hi - self._lo, axis=1)
        size_class = np.ceil(np.log2(np.maximum(half, 1.0))).astype(np.int64)
        for c in np.unique(size_class):
            members = np.flatnonzero(size_class == c)
            self._classes.append(
                (cKDTree(center[members]), members, float(2.0**c) * 1.0001)
            )

    def __len__(self) -> int:
        return self._n

    def _bucket(self, ring: np.ndarray, y: np.ndarray) -> np.ndarray:
        # Monotone in y (IEEE subtraction and division by a positive
        # constant are), which makes the edge filter conservative.
        b = np.floor((y - self._lo[ring, 1]) / self._bucket_h[ring])
        return np.clip(b, 0, self._n_buckets[ring] - 1).astype(np.int64)

    def _build_buckets(self) -> None:
        """Per ring, horizontal bands listing the edges whose y-range
        overlaps them, so a point tests only edges near its row."""
        ring = np.repeat(np.arange(self._count.size), self._count)
        n_buckets = np.maximum(1, self._count // _EDGES_PER_BUCKET)
        height = self._hi[:, 1] - self._lo[:, 1]
        n_buckets = np.where(height > 0.0, n_buckets, 1)
        self._n_buckets = n_buckets
        self._bucket_h = np.where(height > 0.0, height / n_buckets, 1.0)
        self._bucket_base = np.concatenate([[0], np.cumsum(n_buckets)[:-1]])
        y0 = np.minimum(self._a[:, 1], self._b[:, 1])
        y1 = np.maximum(self._a[:, 1], self._b[:, 1])
        # Horizontal edges never cross a row; they need no bucket.
        live = np.flatnonzero(y1 > y0)
        b0 = self._bucket(ring[live], y0[live])
        b1 = self._bucket(ring[live], y1[live])
        span = b1 - b0 + 1
        entry_edge = np.repeat(live, span)
        local = np.arange(entry_edge.size) - np.repeat(
            np.cumsum(span) - span, span
        )
        bucket = (
            self._bucket_base[ring[entry_edge]] + np.repeat(b0, span) + local
        )
        order = np.argsort(bucket, kind="stable")
        self._bucket_edges = entry_edge[order]
        total = int(n_buckets.sum())
        self._bucket_offset = np.concatenate(
            [[0], np.cumsum(np.bincount(bucket, minlength=total))]
        )

    def _pairs(self, points: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        p_parts, r_parts = [], []
        for ring_tree, members, radius in self._classes:
            lists = ring_tree.query_ball_point(points, radius)
            counts = np.fromiter((len(x) for x in lists), np.int64, len(lists))
            total = int(counts.sum())
            if total == 0:
                continue
            p_parts.append(np.repeat(np.arange(points.shape[0]), counts))
            r_parts.append(
                members[
                    np.fromiter((i for x in lists for i in x), np.int64, total)
                ]
            )
        if not p_parts:
            return np.zeros(0, np.int64), np.zeros(0, np.int64)
        p, r = np.concatenate(p_parts), np.concatenate(r_parts)
        pt = points[p]
        inside_box = np.all((pt >= self._lo[r]) & (pt <= self._hi[r]), axis=1)
        return p[inside_box], r[inside_box]

    def first(self, points: np.ndarray) -> np.ndarray:
        """Index of the first ring containing each point, or -1."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        out = np.full(points.shape[0], np.iinfo(np.int64).max, np.int64)
        if points.shape[0] == 0 or not self._classes:
            return np.full(points.shape[0], -1, np.int64)
        p, r = self._pairs(points)
        if p.size:
            g = self._bucket_base[r] + self._bucket(r, points[p, 1])
            first_edge = self._bucket_offset[g]
            edges = self._bucket_offset[g + 1] - first_edge
            # Blocks bound the (pair, edge) expansion for very large rings.
            bounds = np.searchsorted(
                np.cumsum(edges), np.arange(_BLOCK, int(edges.sum()), _BLOCK)
            )
            for lo, hi in zip(
                np.r_[0, bounds], np.r_[bounds, p.size], strict=True
            ):
                if hi > lo:
                    s = slice(lo, hi)
                    hit = self._inside(points, p[s], first_edge[s], edges[s])
                    np.minimum.at(out, p[s][hit], self._ids[r[s][hit]])
        return np.where(out == np.iinfo(np.int64).max, -1, out)

    def _inside(
        self,
        points: np.ndarray,
        p: np.ndarray,
        first_edge: np.ndarray,
        counts: np.ndarray,
    ) -> np.ndarray:
        row = np.repeat(np.arange(p.size), counts)
        local = np.arange(row.size) - np.repeat(
            np.cumsum(counts) - counts, counts
        )
        edge = self._bucket_edges[first_edge[row] + local]
        a, b = self._a[edge], self._b[edge]
        pt = points[p][row]
        crosses = (a[:, 1] > pt[:, 1]) != (b[:, 1] > pt[:, 1])
        with np.errstate(divide="ignore", invalid="ignore"):
            x_at = a[:, 0] + (pt[:, 1] - a[:, 1]) * (
                (b[:, 0] - a[:, 0]) / (b[:, 1] - a[:, 1])
            )
        hits = crosses & (pt[:, 0] < x_at)
        return (np.bincount(row[hits], minlength=p.size) & 1) == 1


def points_in_any_ring(
    points: np.ndarray, rings: Sequence[np.ndarray] | RingSet
) -> np.ndarray:
    """Index of the first ring containing each point, or -1.

    Pass a prebuilt `RingSet` when querying the same rings repeatedly.
    """
    ring_set = rings if isinstance(rings, RingSet) else RingSet(rings)
    return ring_set.first(points)


def ring_area_centroid(ring: np.ndarray) -> tuple[float, np.ndarray]:
    """Unsigned area and area centroid; falls back to the vertex mean."""
    x, y = ring[:, 0], ring[:, 1]
    xn, yn = np.roll(x, -1), np.roll(y, -1)
    cross = x * yn - xn * y
    signed = 0.5 * float(cross.sum())
    if abs(signed) < 1e-9:
        return 0.0, ring.mean(axis=0)
    cx = float(((x + xn) * cross).sum()) / (6.0 * signed)
    cy = float(((y + yn) * cross).sum()) / (6.0 * signed)
    return abs(signed), np.array([cx, cy])


def ring_segments(ring: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Boundary segments of a ring, closing it if needed."""
    if ring.shape[0] >= 2 and np.array_equal(ring[0], ring[-1]):
        return ring[:-1], ring[1:]
    return ring, np.roll(ring, -1, axis=0)


def polyline_segments(line: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return line[:-1], line[1:]


class SegmentSet:
    """Static segment soup with radius-bounded nearest-distance queries.

    Segments are indexed as pieces of at most `piece_m` so the candidate
    search radius stays `radius + piece_m / 2` no matter how long the input
    segments are; queries still report original segment indices.
    """

    def __init__(
        self,
        a: np.ndarray,
        b: np.ndarray,
        tag: np.ndarray | None = None,
        piece_m: float = 10.0,
    ):
        a = np.asarray(a, dtype=np.float64).reshape(-1, 2)
        b = np.asarray(b, dtype=np.float64).reshape(-1, 2)
        keep = np.any(a != b, axis=1)
        self.a, self.b = a[keep], b[keep]
        self.tag = (
            np.zeros(self.a.shape[0], dtype=np.int64)
            if tag is None
            else np.asarray(tag, dtype=np.int64)[keep]
        )
        length = np.linalg.norm(self.b - self.a, axis=1)
        pieces = np.maximum(1, np.ceil(length / piece_m).astype(np.int64))
        self._piece_seg = np.repeat(np.arange(self.a.shape[0]), pieces)
        offset = np.arange(self._piece_seg.shape[0]) - np.repeat(
            np.cumsum(pieces) - pieces, pieces
        )
        n = pieces[self._piece_seg]
        t0, t1 = offset / n, (offset + 1) / n
        seg_a, seg_b = self.a[self._piece_seg], self.b[self._piece_seg]
        self._pa = seg_a + t0[:, None] * (seg_b - seg_a)
        self._pb = seg_a + t1[:, None] * (seg_b - seg_a)
        self._half = (
            0.5 * float((length / pieces).max()) if self.a.shape[0] else 0.0
        )
        self._tree = (
            cKDTree(0.5 * (self._pa + self._pb)) if self.a.shape[0] else None
        )

    def __len__(self) -> int:
        return self.a.shape[0]

    def pairs(
        self, points: np.ndarray, radius: float
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(point index, segment index, distance) for every point and
        segment piece that may lie within `radius` of it, a superset of
        those that do; a segment repeats once per piece."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        none = np.zeros(0, np.int64)
        if self._tree is None or points.shape[0] == 0:
            return none, none, np.zeros(0)
        reach = radius + self._half
        # Cheap rejection first: most query points have no piece in reach.
        near, _ = self._tree.query(points, distance_upper_bound=reach)
        active = np.flatnonzero(np.isfinite(near))
        if active.size == 0:
            return none, none, np.zeros(0)
        lists = self._tree.query_ball_point(points[active], reach)
        counts = np.fromiter((len(x) for x in lists), np.int64, len(lists))
        p_idx = np.repeat(active, counts)
        piece = np.fromiter(
            (s for x in lists for s in x), np.int64, int(counts.sum())
        )
        d = point_segment_distance(
            points[p_idx], self._pa[piece], self._pb[piece]
        )
        return p_idx, self._piece_seg[piece], d

    def nearest(
        self, points: np.ndarray, radius: float
    ) -> tuple[np.ndarray, np.ndarray]:
        """(distance, segment index) per point; inf / -1 beyond `radius`."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        dist = np.full(points.shape[0], np.inf)
        index = np.full(points.shape[0], -1, dtype=np.int64)
        p_idx, s_idx, d = self.pairs(points, radius)
        if p_idx.size == 0:
            return dist, index
        order = np.lexsort((s_idx, d, p_idx))
        first = np.ones(order.shape[0], dtype=np.bool_)
        first[1:] = p_idx[order][1:] != p_idx[order][:-1]
        best = order[first]
        within = d[best] <= radius
        dist[p_idx[best][within]] = d[best][within]
        index[p_idx[best][within]] = s_idx[best][within]
        return dist, index


class BufferedSegments:
    """Segments that each carry a buffer radius (e.g. carriageway half-width).

    Every segment within reach of a point is tested against its own radius:
    the nearest segment alone would miss a farther one whose larger radius
    still covers the point. One index serves all radii, searched out to the
    largest.
    """

    def __init__(self, a: np.ndarray, b: np.ndarray, radius: np.ndarray):
        a = np.asarray(a, dtype=np.float64).reshape(-1, 2)
        b = np.asarray(b, dtype=np.float64).reshape(-1, 2)
        radius = np.broadcast_to(np.asarray(radius, np.float64), (a.shape[0],))
        self._segments = SegmentSet(a, b, tag=np.arange(a.shape[0]))
        self._radius = radius[self._segments.tag]
        self._max = float(self._radius.max()) if self._radius.size else 0.0

    def __len__(self) -> int:
        return len(self._segments)

    def covers(self, points: np.ndarray, extra: float = 0.0) -> np.ndarray:
        """Points within `radius + extra` of any segment."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        hit = np.zeros(points.shape[0], dtype=np.bool_)
        p, s, d = self._segments.pairs(points, self._max + extra)
        hit[p[d <= self._radius[s] + extra]] = True
        return hit

    def clearance(self, points: np.ndarray, cap: float) -> np.ndarray:
        """min(distance - radius) over segments, capped at `cap`."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        out = np.full(points.shape[0], float(cap))
        p, s, d = self._segments.pairs(points, cap + self._max)
        np.minimum.at(out, p, d - self._radius[s])
        return out


def closest_on_segments(
    p: np.ndarray, a: np.ndarray, b: np.ndarray
) -> np.ndarray:
    """Row-wise closest point to `p[i]` on segment `(a[i], b[i])`."""
    ab = b - a
    denom = np.einsum("ij,ij->i", ab, ab)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.einsum("ij,ij->i", p - a, ab) / denom
    t = np.where(denom > 0.0, np.clip(t, 0.0, 1.0), 0.0)
    return a + t[:, None] * ab


def point_segment_distance(
    p: np.ndarray, a: np.ndarray, b: np.ndarray
) -> np.ndarray:
    return np.linalg.norm(p - closest_on_segments(p, a, b), axis=1)


def points_ring_distance(points: np.ndarray, ring: np.ndarray) -> np.ndarray:
    """Distance from each point to a ring's area (0 inside)."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    a, b = ring_segments(ring)
    n, m = points.shape[0], a.shape[0]
    p = np.repeat(points, m, axis=0)
    d = point_segment_distance(p, np.tile(a, (n, 1)), np.tile(b, (n, 1)))
    d = d.reshape(n, m).min(axis=1) if n else np.zeros(0)
    return np.where(points_in_ring(points, ring), 0.0, d)


def ring_distance(ring_a: np.ndarray, ring_b: np.ndarray) -> float:
    """Distance between two polygons whose edges do not cross, e.g. grid
    cells (0 when one contains a vertex of the other)."""
    return float(
        min(
            points_ring_distance(ring_a, ring_b).min(),
            points_ring_distance(ring_b, ring_a).min(),
        )
    )


def sample_polyline(
    line: np.ndarray, step: float
) -> tuple[np.ndarray, np.ndarray]:
    """Points every ~`step` meters along a line and the length each covers."""
    a, b = polyline_segments(line)
    return sample_segments(a, b, step)


def sample_segments(
    a: np.ndarray, b: np.ndarray, step: float
) -> tuple[np.ndarray, np.ndarray]:
    """Points every ~`step` meters along segments and the length each covers."""
    length = np.linalg.norm(b - a, axis=1)
    counts = np.maximum(1, np.ceil(length / step).astype(np.int64))
    seg = np.repeat(np.arange(a.shape[0]), counts)
    offset = np.arange(seg.shape[0]) - np.repeat(
        np.cumsum(counts) - counts, counts
    )
    t = (offset + 0.5) / counts[seg]
    points = a[seg] + t[:, None] * (b[seg] - a[seg])
    return points, (length / counts)[seg]
