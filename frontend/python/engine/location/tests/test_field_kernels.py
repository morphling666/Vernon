"""The field kernels against brute force: nearest offset distances, their
signs inside rings, and quantities blended along polylines."""

import numpy as np
import pytest
import shapely
from engine.location.placement.field_kernels import (
    Buckets,
    Polylines,
    Segments,
    blended,
    nearest,
)

REACH = 30.0


def _distances(points, segments):
    """(n, s) offset distances, by brute force."""
    a, b = segments.starts, segments.ends
    ab = b - a
    ap = points[:, None, :] - a
    t = np.clip(
        np.einsum("nsd,sd->ns", ap, ab)
        / np.maximum(np.einsum("sd,sd->s", ab, ab), 1e-12),
        0.0,
        1.0,
    )
    gap = ap - ab * t[..., None]
    return np.linalg.norm(gap, axis=2) - segments.offsets, t


def _random_segments(rng, count, span=100.0):
    starts = rng.uniform(0.0, span, (count, 2))
    ends = starts + rng.normal(0.0, 8.0, (count, 2))
    return Segments(starts, ends, rng.uniform(0.0, 3.0, count))


def _grid(origin, resolution=64, step=0.6):
    u, v = np.meshgrid(
        np.arange(resolution), np.arange(resolution), indexing="xy"
    )
    return np.column_stack([u.ravel(), v.ravel()]) * step + origin


def test_nearest_is_the_least_offset_distance_within_reach():
    rng = np.random.default_rng(3)
    segments = _random_segments(rng, 60)
    points = rng.uniform(-40.0, 140.0, (3000, 2))
    (found,) = nearest([(Buckets.scatter(points), segments)], REACH, False)
    d, _ = _distances(points, segments)
    best = d.min(axis=1)
    expected = np.where(best > REACH, np.inf, best)
    np.testing.assert_allclose(found.distance, expected, atol=1e-9)
    within = np.isfinite(expected)
    np.testing.assert_allclose(
        d[within, found.segment[within]], best[within], atol=1e-9
    )
    assert np.all(found.segment[~within] == -1)
    assert np.any(within) and np.any(~within)


def test_leaf_grids_and_scattered_points_read_the_same():
    rng = np.random.default_rng(5)
    segments = _random_segments(rng, 40, span=40.0)
    cells = _grid([0.0, 0.0])
    (grid,) = nearest([(Buckets.grid(cells, 64), segments)], REACH, False)
    (scatter,) = nearest([(Buckets.scatter(cells), segments)], REACH, False)
    np.testing.assert_array_equal(grid.distance, scatter.distance)


def test_queries_in_one_pass_read_as_each_alone():
    rng = np.random.default_rng(7)
    shared = _random_segments(rng, 30)
    own = _random_segments(rng, 20)
    first = Buckets.scatter(rng.uniform(0.0, 100.0, (500, 2)))
    second = Buckets.scatter(rng.uniform(0.0, 100.0, (700, 2)))
    together = nearest(
        [(first, shared), (second, own), (second, shared)], REACH, False
    )
    for query, out in zip(
        [(first, shared), (second, own), (second, shared)],
        together,
        strict=True,
    ):
        (alone,) = nearest([query], REACH, False)
        np.testing.assert_array_equal(out.distance, alone.distance)
        np.testing.assert_array_equal(out.segment, alone.segment)


def test_signed_sets_are_negative_inside_their_rings():
    # A square lake with an island, and a far wide lake whose middle lies
    # beyond reach of its shore.
    lake = shapely.Polygon(
        [(0, 0), (50, 0), (50, 50), (0, 50)], [[(20, 20), (30, 20), (25, 30)]]
    )
    wide = shapely.box(200.0, -200.0, 600.0, 200.0)
    rings = [np.asarray(r.coords) for r in shapely.get_rings([lake, wide])]
    edges = Segments(
        np.vstack([r[:-1] for r in rings]),
        np.vstack([r[1:] for r in rings]),
        np.zeros(sum(r.shape[0] - 1 for r in rings)),
    )
    rng = np.random.default_rng(11)
    points = np.vstack(
        [rng.uniform(-20.0, 70.0, (4000, 2)), [[400.0, 0.0], [700.0, 0.0]]]
    )
    (found,) = nearest([(Buckets.scatter(points), edges)], REACH, True)
    inside = shapely.contains_xy(
        shapely.union(lake, wide), points[:, 0], points[:, 1]
    )
    distance = shapely.distance(
        shapely.boundary(shapely.union(lake, wide)), shapely.points(points)
    )
    expected = np.where(distance > REACH, np.inf, distance)
    expected = np.where(inside, -expected, expected)
    np.testing.assert_allclose(found.distance, expected, atol=1e-9)
    assert found.distance[-2] == -np.inf
    assert found.distance[-1] == np.inf


def _blend_by_hand(points, lines, radius, core):
    d, t = _distances(points, lines.segments)
    values = lines.values[:, 0] + (lines.values[:, 1] - lines.values[:, 0]) * t
    nearest_segment = d.argmin(axis=1)
    rows = np.arange(points.shape[0])
    primary = lines.owner[nearest_segment]
    total = np.zeros(points.shape[0])
    weighted = np.zeros(points.shape[0])
    for line in np.unique(lines.owner):
        mine = np.flatnonzero(lines.owner == line)
        at = mine[d[:, mine].argmin(axis=1)]
        dist = d[rows, at]
        fade = np.maximum(1.0 - dist / radius, 0.0) ** 2
        w = np.where(lines.meets[primary, line], fade / (dist + core) ** 2, 0.0)
        total += w
        weighted += w * values[rows, at]
    return np.where(
        total > 0.0,
        weighted / np.maximum(total, 1e-300),
        values[rows, nearest_segment],
    )


def test_blended_weighs_the_polylines_meeting_the_nearest():
    rng = np.random.default_rng(13)
    starts, ends, values, owner = [], [], [], []
    for line in range(6):
        points = np.cumsum(rng.normal(0.0, 6.0, (8, 2)), axis=0) + rng.uniform(
            0.0, 60.0, 2
        )
        lift = rng.uniform(0.0, 5.0, 8)
        starts.append(points[:-1])
        ends.append(points[1:])
        values.append(np.column_stack([lift[:-1], lift[1:]]))
        owner.append(np.full(7, line))
    meets = rng.random((6, 6)) < 0.5
    meets = meets | meets.T | np.eye(6, dtype=bool)
    lines = Polylines(
        Segments(np.vstack(starts), np.vstack(ends), np.zeros(42)),
        np.vstack(values),
        np.concatenate(owner),
        meets,
    )
    points = rng.uniform(-20.0, 80.0, (2500, 2))
    (found,) = blended([(Buckets.scatter(points), lines)], 16.0, 0.5)
    np.testing.assert_allclose(
        found, _blend_by_hand(points, lines, 16.0, 0.5), atol=1e-9
    )


def test_a_polylines_segments_must_be_consecutive():
    segments = Segments(np.zeros((3, 2)), np.ones((3, 2)), np.zeros(3))
    with pytest.raises(ValueError):
        Polylines(segments, np.zeros((3, 2)), [0, 1, 0], np.eye(2, dtype=bool))
