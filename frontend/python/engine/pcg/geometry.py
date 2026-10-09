"""Vectorized planar geometry in chart meters."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np
from scipy.spatial import cKDTree

_BLOCK = 1 << 20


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


def points_in_any_ring(
    points: np.ndarray, rings: Sequence[np.ndarray]
) -> np.ndarray:
    """Index of the first ring containing each point, or -1."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    owner = np.full(points.shape[0], -1, dtype=np.int64)
    # Points sorted by x turn each ring's bbox test into a searchsorted strip.
    order = np.argsort(points[:, 0], kind="stable")
    xs = points[order, 0]
    for index, ring in enumerate(rings):
        lo, hi = ring.min(axis=0), ring.max(axis=0)
        start = np.searchsorted(xs, lo[0], side="left")
        stop = np.searchsorted(xs, hi[0], side="right")
        strip = order[start:stop]
        y = points[strip, 1]
        candidates = strip[(owner[strip] < 0) & (y >= lo[1]) & (y <= hi[1])]
        if candidates.size:
            hit = points_in_ring(points[candidates], ring)
            owner[candidates[hit]] = index
    return owner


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

    def nearest(
        self, points: np.ndarray, radius: float
    ) -> tuple[np.ndarray, np.ndarray]:
        """(distance, segment index) per point; inf / -1 beyond `radius`."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 2)
        dist = np.full(points.shape[0], np.inf)
        index = np.full(points.shape[0], -1, dtype=np.int64)
        if self._tree is None or points.shape[0] == 0:
            return dist, index
        reach = radius + self._half
        # Cheap rejection first: most query points have no piece in reach.
        near, _ = self._tree.query(points, distance_upper_bound=reach)
        active = np.flatnonzero(np.isfinite(near))
        if active.size == 0:
            return dist, index
        lists = self._tree.query_ball_point(points[active], reach)
        counts = np.fromiter((len(x) for x in lists), np.int64, len(lists))
        p_idx = np.repeat(active, counts)
        piece = np.fromiter(
            (s for x in lists for s in x), np.int64, int(counts.sum())
        )
        d = point_segment_distance(
            points[p_idx], self._pa[piece], self._pb[piece]
        )
        s_idx = self._piece_seg[piece]
        order = np.lexsort((s_idx, d, p_idx))
        first = np.ones(order.shape[0], dtype=np.bool_)
        first[1:] = p_idx[order][1:] != p_idx[order][:-1]
        best = order[first]
        within = d[best] <= radius
        dist[p_idx[best][within]] = d[best][within]
        index[p_idx[best][within]] = s_idx[best][within]
        return dist, index


def point_segment_distance(
    p: np.ndarray, a: np.ndarray, b: np.ndarray
) -> np.ndarray:
    ab = b - a
    denom = np.einsum("ij,ij->i", ab, ab)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = np.einsum("ij,ij->i", p - a, ab) / denom
    t = np.where(denom > 0.0, np.clip(t, 0.0, 1.0), 0.0)
    closest = a + t[:, None] * ab
    return np.linalg.norm(p - closest, axis=1)


def sample_polyline(
    line: np.ndarray, step: float
) -> tuple[np.ndarray, np.ndarray]:
    """Points every ~`step` meters along a line and the length each covers."""
    a, b = polyline_segments(line)
    length = np.linalg.norm(b - a, axis=1)
    counts = np.maximum(1, np.ceil(length / step).astype(np.int64))
    seg = np.repeat(np.arange(a.shape[0]), counts)
    offset = np.arange(seg.shape[0]) - np.repeat(
        np.cumsum(counts) - counts, counts
    )
    t = (offset + 0.5) / counts[seg]
    points = a[seg] + t[:, None] * (b[seg] - a[seg])
    return points, (length / counts)[seg]
