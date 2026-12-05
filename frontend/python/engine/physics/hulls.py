"""Convex hulls cooked on the host for the narrowphase (design.md "Narrowphase").

A hull is its extreme points and its facets: the hull's triangles joined across edges into flat polygons, as
`geometry::ConvexHull` builds them, each ccw seen from outside with its outward normal. The narrowphase's supporting
face holds at most `FACE` corners, so a facet with more keeps that many spread evenly along its loop, a polygon
inscribed in it.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .narrowphase import FACE

# Faces join into a facet while their points lie this close to its first face's plane, relative to the hull's size,
# as `ConvexHull::buildFacets`.
FLAT = 1e-5
# `validate`'s tolerance relative to the hull's size, as `ConvexHull::validate`.
TOLERANCE = 1e-4


@dataclass(frozen=True)
class Hull:
    """A convex polytope in its own frame."""

    # (n, 3) its extreme points.
    points: np.ndarray
    # (f, FACE) per facet its corners' points ccw seen from outside, -1 past its count.
    facets: np.ndarray
    # (f,) per facet its corners, 3 to FACE.
    counts: np.ndarray
    # (f, 3) per facet its outward unit normal.
    normals: np.ndarray

    @property
    def extent(self) -> np.ndarray:
        """Half the box about the hull's origin that holds it."""
        return np.abs(self.points).max(axis=0)

    def validate(self) -> None:
        """Every facet has 3 to `FACE` corners naming points, then -1, a unit outward normal, and corners on its
        plane in ccw order; every point lies on or below every facet's plane."""
        points, facets, counts, normals = (
            self.points,
            self.facets,
            self.counts,
            self.normals,
        )
        if points.shape[0] < 4 or normals.shape[0] < 4:
            raise AssertionError(
                "a hull has at least four points and four facets"
            )
        if facets.shape != (normals.shape[0], FACE) or counts.shape != (
            normals.shape[0],
        ):
            raise AssertionError("a hull's facet arrays disagree in shape")
        if np.any(counts < 3) or np.any(counts > FACE):
            raise AssertionError(
                f"a hull facet has fewer than 3 or more than {FACE} corners"
            )
        used = np.arange(FACE)[None, :] < counts[:, None]
        if np.any(facets[~used] != -1) or np.any(
            (facets[used] < 0) | (facets[used] >= points.shape[0])
        ):
            raise AssertionError(
                "a hull facet names a point the hull does not have"
            )
        if np.any(np.abs(np.linalg.norm(normals, axis=1) - 1.0) > 1e-9):
            raise AssertionError("a hull facet's normal is not a unit vector")
        tolerance = TOLERANCE * max(float(np.ptp(points, axis=0).max()), 1.0)
        origins = points[facets[:, 0]]
        heights = np.einsum(
            "fi,pfi->pf", normals, points[:, None, :] - origins[None, :, :]
        )
        if np.any(heights > tolerance):
            raise AssertionError("a hull point lies outside a facet")
        corners = points[np.where(used, facets, 0)]
        offsets = np.einsum(
            "fi,fki->fk", normals, corners - origins[:, None, :]
        )
        if np.any(np.abs(offsets[used]) > tolerance):
            raise AssertionError("a hull facet is not flat")
        following = np.where(
            used, np.roll(np.where(used, facets, -1), -1, axis=1), -1
        )
        following[np.arange(counts.size), counts - 1] = facets[:, 0]
        newell = (
            np.cross(corners, points[np.where(used, following, 0)])
            * used[..., None]
        )
        if np.any(np.einsum("fi,fi->f", newell.sum(axis=1), normals) <= 0.0):
            raise AssertionError(
                "a hull facet's corners do not run ccw about its normal"
            )


def cook_hull(points) -> Hull:
    """The convex hull of `points` in their frame."""
    # The Program cooker imports this module without scipy; only the host cooks hulls.
    from scipy.spatial import ConvexHull, QhullError

    given = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if given.shape[0] < 4 or not np.all(np.isfinite(given)):
        raise ValueError("a hull needs at least four finite points")
    try:
        qhull = ConvexHull(given)
    except QhullError as error:
        raise ValueError("a hull's points span no volume") from error
    triangles = qhull.simplices.copy()
    planes = qhull.equations
    turn = np.cross(
        given[triangles[:, 1]] - given[triangles[:, 0]],
        given[triangles[:, 2]] - given[triangles[:, 0]],
    )
    backwards = np.einsum("ti,ti->t", turn, planes[:, 0:3]) < 0.0
    triangles[backwards] = triangles[backwards][:, [0, 2, 1]]

    # Union-find over neighboring triangles; the kept root is the smaller, so a facet's plane is its first face's.
    tolerance = FLAT * max(float(np.ptp(given, axis=0).max()), 1.0)
    root = np.arange(triangles.shape[0])
    members = [[t] for t in range(triangles.shape[0])]

    def find(t: int) -> int:
        while root[t] != t:
            root[t] = root[root[t]]
            t = int(root[t])
        return t

    for t, neighbors in enumerate(qhull.neighbors):
        for other in neighbors:
            if other <= t:
                continue
            a, b = find(t), find(int(other))
            kept, joined = min(a, b), max(a, b)
            if a == b:
                continue
            corners = given[triangles[members[joined]].reshape(-1)]
            if np.all(
                np.abs(corners @ planes[kept, 0:3] + planes[kept, 3])
                <= tolerance
            ):
                root[joined] = kept
                members[kept].extend(members[joined])
                members[joined] = []

    roots = [t for t in range(triangles.shape[0]) if find(t) == t]
    keep = np.unique(triangles)
    renumber = np.full(given.shape[0], -1, dtype=np.int64)
    renumber[keep] = np.arange(keep.size)
    facets = np.full((len(roots), FACE), -1, dtype=np.int32)
    counts = np.zeros(len(roots), dtype=np.int32)
    for f, top in enumerate(roots):
        edges = {
            (int(tri[k]), int(tri[(k + 1) % 3]))
            for tri in triangles[sorted(members[top])]
            for k in range(3)
        }
        following = {
            start: end for start, end in edges if (end, start) not in edges
        }
        start = min(following)
        loop = [start]
        while following[loop[-1]] != start and len(loop) <= len(following):
            loop.append(following[loop[-1]])
        if len(loop) > FACE:
            loop = [loop[i] for i in (np.arange(FACE) * len(loop)) // FACE]
        facets[f, : len(loop)] = renumber[loop]
        counts[f] = len(loop)
    hull = Hull(given[keep], facets, counts, planes[roots, 0:3].copy())
    hull.validate()
    return hull
