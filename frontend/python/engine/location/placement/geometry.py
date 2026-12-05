from __future__ import annotations

import math

import numpy as np
from scipy.spatial import cKDTree


def _ring_boundary_segments(
    rings: list[np.ndarray],
) -> tuple[np.ndarray, np.ndarray]:
    starts: list[np.ndarray] = []
    ends: list[np.ndarray] = []
    for ring in rings:
        if ring.shape[0] < 2:
            continue
        starts.append(ring)
        ends.append(np.roll(ring, -1, axis=0))
    if not starts:
        empty = np.zeros((0, 2), dtype=np.float64)
        return empty, empty
    return np.vstack(starts), np.vstack(ends)


def _points_in_polygon(points: np.ndarray, polygon: np.ndarray) -> np.ndarray:
    """Vectorized ray-casting point-in-polygon for one ring.

    points: (N, 2), polygon: (M, 2). Returns bool (N,).
    """
    if points.shape[0] == 0 or polygon.shape[0] < 3:
        return np.zeros(points.shape[0], dtype=bool)
    x = points[:, 0]
    y = points[:, 1]
    inside = np.zeros(points.shape[0], dtype=bool)
    x_j = polygon[:, 0]
    y_j = polygon[:, 1]
    x_i = np.concatenate((x_j[1:], x_j[:1]))
    y_i = np.concatenate((y_j[1:], y_j[:1]))
    if points.shape[0] <= 16:
        px = x[:, None]
        py = y[:, None]
        cond = ((y_j[None, :] > py) != (y_i[None, :] > py)) & (
            px
            < (x_i[None, :] - x_j[None, :])
            * (py - y_j[None, :])
            / (y_i[None, :] - y_j[None, :] + 1e-18)
            + x_j[None, :]
        )
        return np.bitwise_xor.reduce(cond, axis=1)
    for k in range(polygon.shape[0]):
        xi, yi = x_i[k], y_i[k]
        xj, yj = x_j[k], y_j[k]
        cond = ((yj > y) != (yi > y)) & (
            x < (xi - xj) * (y - yj) / (yi - yj + 1e-18) + xj
        )
        inside ^= cond
    return inside


def _bbox_of(rings: list[np.ndarray]) -> tuple[float, float, float, float]:
    pts = np.vstack([r for r in rings if r.shape[0] > 0])
    return (
        float(pts[:, 0].min()),
        float(pts[:, 1].min()),
        float(pts[:, 0].max()),
        float(pts[:, 1].max()),
    )


def _ring_area_centroid(ring: np.ndarray) -> tuple[float, np.ndarray]:
    """Signed-area shoelace -> (absolute area m^2, area-weighted centroid).

    Falls back to the vertex mean for degenerate (near-zero-area) rings so a
    sliver polygon still yields a usable point.
    """
    if ring.shape[0] < 3:
        c = ring.mean(axis=0) if ring.shape[0] else np.zeros(2)
        return 0.0, c
    x = ring[:, 0]
    y = ring[:, 1]
    x1 = np.roll(x, -1)
    y1 = np.roll(y, -1)
    cross = x * y1 - x1 * y
    area2 = cross.sum()
    if abs(area2) < 1e-9:
        return 0.0, ring.mean(axis=0)
    cx = ((x + x1) * cross).sum() / (3.0 * area2)
    cy = ((y + y1) * cross).sum() / (3.0 * area2)
    return abs(area2) * 0.5, np.array([cx, cy], dtype=np.float64)


def _convex_hull(points: np.ndarray) -> np.ndarray:
    """Andrew's monotone-chain convex hull. Returns CCW hull vertices (K,2)."""
    pts = np.unique(points, axis=0)
    if pts.shape[0] <= 2:
        return pts
    order = np.lexsort((pts[:, 1], pts[:, 0]))
    pts = pts[order]

    def _cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: list[np.ndarray] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    upper: list[np.ndarray] = []
    for p in pts[::-1]:
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], dtype=np.float64)


def _min_area_rect(
    ring: np.ndarray,
) -> tuple[np.ndarray, float, float, float]:
    """Oriented bounding box of a footprint via rotating calipers.

    Returns (center (2,), length, width, yaw) where yaw is the rotation of
    the box's long axis from +east (radians). Used to turn an OSM building
    footprint into an extruded box mesh that follows the real orientation.
    """
    hull = _convex_hull(ring)
    if hull.shape[0] < 3:
        min_xy = ring.min(axis=0)
        max_xy = ring.max(axis=0)
        size = max_xy - min_xy
        return (min_xy + max_xy) * 0.5, float(size[0]), float(size[1]), 0.0

    best = None  # (area, center, length, width, yaw)
    edges = np.roll(hull, -1, axis=0) - hull
    for i in range(hull.shape[0]):
        ex, ey = edges[i]
        length = math.hypot(ex, ey)
        if length < 1e-9:
            continue
        ux, uy = ex / length, ey / length  # edge direction (box long axis)
        # Project all hull points onto the edge frame (u, perpendicular v).
        proj_u = hull[:, 0] * ux + hull[:, 1] * uy
        proj_v = -hull[:, 0] * uy + hull[:, 1] * ux
        min_u, max_u = proj_u.min(), proj_u.max()
        min_v, max_v = proj_v.min(), proj_v.max()
        du, dv = max_u - min_u, max_v - min_v
        area = du * dv
        if best is None or area < best[0]:
            cu = (min_u + max_u) * 0.5
            cv = (min_v + max_v) * 0.5
            center = np.array(
                [cu * ux - cv * uy, cu * uy + cv * ux], dtype=np.float64
            )
            best = (area, center, du, dv, math.atan2(uy, ux))

    _, center, du, dv, yaw = best
    return center, float(du), float(dv), float(yaw)


def _jittered_grid(
    bbox: tuple[float, float, float, float],
    spacing: float,
    rng: np.random.Generator,
) -> np.ndarray:
    min_e, min_n, max_e, max_n = bbox
    if spacing <= 0.0:
        raise ValueError("spacing must be positive")
    es = np.arange(min_e, max_e + spacing, spacing)
    ns = np.arange(min_n, max_n + spacing, spacing)
    if es.size == 0 or ns.size == 0:
        return np.zeros((0, 2), dtype=np.float64)
    grid_e, grid_n = np.meshgrid(es, ns)
    pts = np.stack([grid_e.ravel(), grid_n.ravel()], axis=1)
    jitter = (rng.random(pts.shape) - 0.5) * spacing
    return pts + jitter


def _cluster_anchors(
    outer_ring: np.ndarray,
    area: float,
    centroid: np.ndarray,
    cluster_radius: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Deterministic focal anchors for one semantic polygon."""
    anchors: list[np.ndarray] = []
    if _points_in_polygon(centroid.reshape(1, 2), outer_ring)[0]:
        anchors.append(centroid)

    min_e, min_n, max_e, max_n = _bbox_of([outer_ring])
    width = max_e - min_e
    height = max_n - min_n
    longest_extent = max(width, height)
    area_count = area / 3_200.0
    corridor_count = longest_extent / 45.0
    anchor_count = int(np.clip(max(area_count, corridor_count), 1.0, 36.0))
    if len(anchors) >= anchor_count:
        return np.stack(anchors)

    shortest_extent = max(min(width, height), 1.0)
    candidate_spacing = max(
        10.0, min(cluster_radius * 0.75, shortest_extent * 0.5)
    )
    candidates = _jittered_grid(
        (min_e, min_n, max_e, max_n), candidate_spacing, rng
    )
    candidates = candidates[_points_in_polygon(candidates, outer_ring)]
    if candidates.shape[0] == 0:
        return np.stack(anchors) if anchors else centroid.reshape(1, 2)

    while len(anchors) < anchor_count and candidates.shape[0] > 0:
        if anchors:
            current = np.stack(anchors)
            dist = np.linalg.norm(
                candidates[:, None, :] - current[None, :, :], axis=2
            ).min(axis=1)
            idx = int(np.argmax(dist))
        else:
            idx = int(rng.integers(0, candidates.shape[0]))
        anchors.append(candidates[idx])
        candidates = np.delete(candidates, idx, axis=0)

    return np.stack(anchors)


def _clustered_candidates(
    outer_ring: np.ndarray,
    spacing: float,
    keep_prob: float,
    rng: np.random.Generator,
) -> np.ndarray:
    """Generate themed-cluster candidates instead of polygon-wide scatter."""
    area, centroid = _ring_area_centroid(outer_ring)
    if area <= 0.0:
        return np.zeros((0, 2), dtype=np.float64)

    cluster_radius = float(
        np.clip(math.sqrt(area / math.pi) * 0.55, spacing * 3.0, 30.0)
    )
    anchors = _cluster_anchors(outer_ring, area, centroid, cluster_radius, rng)
    target_per_anchor = int(
        np.clip((cluster_radius / spacing) * 8.0 * keep_prob, 5.0, 64.0)
    )
    points: list[np.ndarray] = []
    for anchor in anchors:
        anchor_points: list[np.ndarray] = [anchor.copy()]
        ring_idx = 0
        while len(anchor_points) < target_per_anchor:
            ring_idx += 1
            radius = min(cluster_radius, spacing * (1.35 * ring_idx))
            count = max(3, int(round(2.0 * math.pi * radius / spacing)))
            if count % 2 == 0:
                count += 1
            angle_offset = float(rng.uniform(0.0, 2.0 * math.pi))
            angles = angle_offset + np.linspace(
                0.0, 2.0 * math.pi, count, endpoint=False
            )
            radial_jitter = rng.uniform(-0.2, 0.2, size=count) * spacing
            radii = np.clip(radius + radial_jitter, spacing, cluster_radius)
            ring = anchor + np.stack(
                [np.cos(angles) * radii, np.sin(angles) * radii], axis=1
            )
            inside = _points_in_polygon(ring, outer_ring)
            anchor_points.extend(ring[inside])
            if radius >= cluster_radius:
                break
        points.extend(anchor_points[:target_per_anchor])

    if not points:
        return np.zeros((0, 2), dtype=np.float64)
    return np.asarray(points, dtype=np.float64)


def _point_segment_distances(
    points: np.ndarray, a: np.ndarray, b: np.ndarray
) -> np.ndarray:
    """(N, S) distances from each point to each segment a->b. Unchunked:
    callers keep N * S small."""
    ab = b - a
    ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18
    ap = points[:, None, :] - a[None, :, :]
    t = np.clip(np.einsum("nsj,sj->ns", ap, ab) / ab_len2, 0.0, 1.0)
    d = ap - t[:, :, None] * ab[None, :, :]
    return np.sqrt(np.einsum("nsj,nsj->ns", d, d))


def _ring_parity(
    points: np.ndarray, a: np.ndarray, b: np.ndarray, offsets: np.ndarray
) -> np.ndarray:
    """(N, R) point-in-ring flags for R rings whose edges a->b are
    concatenated, ring r starting at edge `offsets[r]`. Same crossing rule as
    `_points_in_polygon`, so both agree on boundary points."""
    px = points[:, :1]
    py = points[:, 1:]
    xj, yj = a[:, 0], a[:, 1]
    xi, yi = b[:, 0], b[:, 1]
    cond = ((yj > py) != (yi > py)) & (
        px < (xi - xj) * (py - yj) / (yi - yj + 1e-18) + xj
    )
    return np.bitwise_xor.reduceat(cond, offsets, axis=1)


# Segments are split into pieces at most this long before the radius query,
# so a long straight road does not pull in every point of the tile.
_NEAR_PIECE_M = 16.0


def _points_near_segments(
    points: np.ndarray,
    a: np.ndarray,
    b: np.ndarray,
    buffers: np.ndarray,
    *,
    tree: cKDTree | None = None,
) -> np.ndarray:
    """Bool (N,): point within `buffers[s]` of some segment a[s]->b[s].

    kd-tree over the points, one radius query per (split) segment, exact
    distance on the candidates: O(S log N + pairs) instead of O(N * S).
    Pass `tree` (built over `points`) to reuse it across calls.
    """
    near = np.zeros(points.shape[0], dtype=bool)
    if points.shape[0] == 0 or a.shape[0] == 0:
        return near
    lengths = np.linalg.norm(b - a, axis=1)
    pieces = np.maximum(np.ceil(lengths / _NEAR_PIECE_M), 1).astype(np.int64)
    seg = np.repeat(np.arange(a.shape[0]), pieces)
    first = np.cumsum(pieces) - pieces
    k = np.arange(seg.shape[0]) - np.repeat(first, pieces)
    t0 = (k / pieces[seg])[:, None]
    t1 = ((k + 1) / pieces[seg])[:, None]
    ab = b[seg] - a[seg]
    pa = a[seg] + t0 * ab
    pb = a[seg] + t1 * ab
    buf = buffers[seg]
    reach = 0.5 * np.linalg.norm(pb - pa, axis=1) + buf
    tree = cKDTree(points) if tree is None else tree
    hits = tree.query_ball_point(0.5 * (pa + pb), reach)
    counts = np.fromiter(map(len, hits), dtype=np.int64, count=len(hits))
    if counts.sum() == 0:
        return near
    idx = np.concatenate([np.asarray(h, dtype=np.int64) for h in hits])
    piece = np.repeat(np.arange(len(hits)), counts)
    ap = points[idx] - pa[piece]
    ab = pb[piece] - pa[piece]
    t = np.clip(
        np.einsum("ij,ij->i", ap, ab) / (np.einsum("ij,ij->i", ab, ab) + 1e-18),
        0.0,
        1.0,
    )
    d = ap - t[:, None] * ab
    inside = np.einsum("ij,ij->i", d, d) <= buf[piece] ** 2
    near[idx[inside]] = True
    return near


def _segment_distances(points: np.ndarray, a: np.ndarray, b: np.ndarray):
    """Min distance from each point (N,2) to a set of segments a->b (S,2).

    Returned shape (N,). Chunked over points to bound memory.
    """
    if points.shape[0] == 0 or a.shape[0] == 0:
        return np.full(points.shape[0], np.inf)
    ab = b - a  # (S, 2)
    ab_len2 = np.einsum("ij,ij->i", ab, ab) + 1e-18  # (S,)
    out = np.empty(points.shape[0], dtype=np.float64)
    chunk = max(1, 4_000_000 // max(1, a.shape[0]))
    for start in range(0, points.shape[0], chunk):
        p = points[start : start + chunk]  # (n, 2)
        ap = p[:, None, :] - a[None, :, :]  # (n, S, 2)
        t = np.einsum("nsj,sj->ns", ap, ab) / ab_len2[None, :]
        t = np.clip(t, 0.0, 1.0)
        proj = a[None, :, :] + t[:, :, None] * ab[None, :, :]
        d = np.linalg.norm(p[:, None, :] - proj, axis=2)  # (n, S)
        out[start : start + chunk] = d.min(axis=1)
    return out
