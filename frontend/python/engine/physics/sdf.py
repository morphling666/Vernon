"""Signed distance fields cooked on the host, sparse in bricks (design.md "Signed distance fields").

A field covers a box from `low` of `bricks * BRICK` cells of size `h` along each axis. A coarse grid holds the
distance at every brick corner; a brick holds the distance at each of its `(BRICK + 1)^3` cell corners, and exists
only where the surface or the band around it may pass. A point in a brick samples the brick trilinearly, a point
elsewhere the coarse grid, and a point outside the box the box's nearest point plus its distance to it. Fine and
coarse samples are both exact distances, so a brick's corners equal the coarse grid's there and neighboring bricks
agree on their shared faces; between a brick and a brickless neighbor the field jumps by the coarse grid's
interpolation error, which only happens farther than the band from the surface.

Distances are negative inside. They are cooked from a watertight triangle mesh: the unsigned distance to the closest
triangle, signed by the generalized winding number (Jacobson et al. 2013), which stays robust where a mesh's
pseudo-normals are not (slivers, near-duplicate vertices). Its magnitude decides, so either orientation of a
consistently oriented mesh cooks the same field.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

# Cells per brick edge.
BRICK = 8
SAMPLES = BRICK + 1
BRICK_SAMPLES = SAMPLES**3
# Cells along the longest axis of a field's surface by default.
RESOLUTION = 64
# Surface points a contact tests after one bound test of theirs.
POINT_CHUNK = 32
# Pairs of a sample chunk and the triangles evaluated at once, bounding the cooker's scratch.
_CHUNK = 1 << 21


@dataclass(frozen=True)
class SparseSdf:
    """A signed distance field in its shape's frame."""

    # The box's lowest corner and its cell size.
    low: np.ndarray
    h: float
    # Bricks along x, y and z.
    bricks: np.ndarray
    # (bz + 1, by + 1, bx + 1) the distance at each brick corner.
    coarse: np.ndarray
    # (bz, by, bx) per brick its row in `samples`, -1 for none.
    index: np.ndarray
    # (n, SAMPLES, SAMPLES, SAMPLES) per brick its distance at each cell corner, indexed z, y, x.
    samples: np.ndarray
    # How far from the surface every point lies in a brick.
    band: float

    @property
    def high(self) -> np.ndarray:
        return self.low + self.bricks * BRICK * self.h

    def sample(self, points) -> tuple[np.ndarray, np.ndarray]:
        """The distance at each point and its gradient, as the kernels sample them."""
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        cells = self.bricks * BRICK
        u = (points - self.low) / self.h
        clamped = np.clip(u, 0.0, cells)
        away = (u - clamped) * self.h
        brick = np.minimum(
            np.floor(clamped / BRICK).astype(np.int64), self.bricks - 1
        )
        rows = self.index[brick[:, 2], brick[:, 1], brick[:, 0]]
        fine = rows >= 0
        distance = np.empty(len(points))
        gradient = np.empty((len(points), 3))
        if np.any(fine):
            local = clamped[fine] - brick[fine] * BRICK
            distance[fine], gradient[fine] = _trilinear(
                self.samples[rows[fine]], local, self.h
            )
        if np.any(~fine):
            coarse = np.broadcast_to(
                self.coarse, (int(np.sum(~fine)), *self.coarse.shape)
            )
            distance[~fine], gradient[~fine] = _trilinear(
                coarse, clamped[~fine] / BRICK, self.h * BRICK
            )
        outside = np.linalg.norm(away, axis=1)
        beyond = outside > 0.0
        distance[beyond] += outside[beyond]
        gradient[beyond] = away[beyond] / outside[beyond, None]
        return distance, gradient

    def validate(self) -> None:
        """Every brick row is named by one brick, the arrays match the box's extents, every sample is finite, and the
        fine samples agree with the coarse grid at brick corners and with their neighbors on shared faces."""
        bx, by, bz = (int(n) for n in self.bricks)
        if min(bx, by, bz) < 1 or not self.h > 0.0 or not self.band >= 0.0:
            raise AssertionError(
                "a field has at least one brick per axis, a positive cell and a band"
            )
        if self.coarse.shape != (
            bz + 1,
            by + 1,
            bx + 1,
        ) or self.index.shape != (bz, by, bx):
            raise AssertionError(
                "the coarse grid or the brick index does not match the bricks"
            )
        if self.samples.shape[1:] != (SAMPLES, SAMPLES, SAMPLES):
            raise AssertionError("a brick does not hold (BRICK + 1)^3 samples")
        named = self.index[self.index >= 0]
        if (
            np.any(self.index < -1)
            or len(named) != len(self.samples)
            or len(np.unique(named)) != len(named)
        ):
            raise AssertionError(
                "the brick index does not name each brick row once"
            )
        if named.size and (named.min() < 0 or named.max() >= len(self.samples)):
            raise AssertionError("the brick index names a row past the bricks")
        if not (
            np.all(np.isfinite(self.coarse))
            and np.all(np.isfinite(self.samples))
        ):
            raise AssertionError("a field holds a sample that is not finite")
        tolerance = 1e-9 * max(self.h * BRICK * max(bx, by, bz), 1.0)
        for z, y, x in zip(*np.nonzero(self.index >= 0), strict=True):
            brick = self.samples[self.index[z, y, x]]
            corners = brick[::BRICK, ::BRICK, ::BRICK]
            if (
                np.max(
                    np.abs(
                        corners - self.coarse[z : z + 2, y : y + 2, x : x + 2]
                    )
                )
                > tolerance
            ):
                raise AssertionError(
                    f"brick {(x, y, z)} differs from the coarse grid at its corners"
                )
            for axis, (dz, dy, dx) in enumerate(
                ((0, 0, 1), (0, 1, 0), (1, 0, 0))
            ):
                nz, ny, nx = z + dz, y + dy, x + dx
                if (
                    nz >= bz
                    or ny >= by
                    or nx >= bx
                    or self.index[nz, ny, nx] < 0
                ):
                    continue
                neighbor = self.samples[self.index[nz, ny, nx]]
                face = np.take(brick, BRICK, axis=2 - axis)
                shared = np.take(neighbor, 0, axis=2 - axis)
                if np.max(np.abs(face - shared)) > tolerance:
                    raise AssertionError(
                        f"brick {(x, y, z)} differs from its neighbor on their shared face"
                    )


def _trilinear(
    grids: np.ndarray, at: np.ndarray, cell: float
) -> tuple[np.ndarray, np.ndarray]:
    """Per point its grid (z, y, x) sampled at `at` (x, y, z) in cells, and the gradient over cells of `cell`."""
    extent = np.array([grids.shape[3], grids.shape[2], grids.shape[1]]) - 1
    corner = np.clip(np.floor(at).astype(np.int64), 0, extent - 1)
    t = at - corner
    n = np.arange(len(at))
    value = np.zeros(len(at))
    slope = np.zeros((len(at), 3))
    for dz in (0, 1):
        for dy in (0, 1):
            for dx in (0, 1):
                v = grids[
                    n, corner[:, 2] + dz, corner[:, 1] + dy, corner[:, 0] + dx
                ]
                wx = t[:, 0] if dx else 1.0 - t[:, 0]
                wy = t[:, 1] if dy else 1.0 - t[:, 1]
                wz = t[:, 2] if dz else 1.0 - t[:, 2]
                value += v * wx * wy * wz
                slope[:, 0] += v * (1.0 if dx else -1.0) * wy * wz
                slope[:, 1] += v * wx * (1.0 if dy else -1.0) * wz
                slope[:, 2] += v * wx * wy * (1.0 if dz else -1.0)
    return value, slope / cell


def _closest_points(
    p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray
) -> np.ndarray:
    """Per point (n, 1, 3) and triangle (1, t, 3) the triangle's closest point, by Ericson's Voronoi regions."""
    ab, ac = b - a, c - a
    ap, bp, cp = p - a, p - b, p - c
    d1, d2 = np.sum(ab * ap, axis=-1), np.sum(ac * ap, axis=-1)
    d3, d4 = np.sum(ab * bp, axis=-1), np.sum(ac * bp, axis=-1)
    d5, d6 = np.sum(ab * cp, axis=-1), np.sum(ac * cp, axis=-1)
    va, vb, vc = d3 * d6 - d5 * d4, d5 * d2 - d1 * d6, d1 * d4 - d3 * d2
    with np.errstate(divide="ignore", invalid="ignore"):
        denominator = va + vb + vc
        result = (
            a
            + ab * (vb / denominator)[..., None]
            + ac * (vc / denominator)[..., None]
        )
        # The regions in reverse of Ericson's order of early returns, so a later one overrides an earlier one.
        on_bc = (va <= 0.0) & (d4 - d3 >= 0.0) & (d5 - d6 >= 0.0)
        w = (d4 - d3) / ((d4 - d3) + (d5 - d6))
        result = np.where(on_bc[..., None], b + (c - b) * w[..., None], result)
        on_ac = (vb <= 0.0) & (d2 >= 0.0) & (d6 <= 0.0)
        result = np.where(
            on_ac[..., None], a + ac * (d2 / (d2 - d6))[..., None], result
        )
        result = np.where(((d6 >= 0.0) & (d5 <= d6))[..., None], c, result)
        on_ab = (vc <= 0.0) & (d1 >= 0.0) & (d3 <= 0.0)
        result = np.where(
            on_ab[..., None], a + ab * (d1 / (d1 - d3))[..., None], result
        )
        result = np.where(((d3 >= 0.0) & (d4 <= d3))[..., None], b, result)
        result = np.where(((d1 <= 0.0) & (d2 <= 0.0))[..., None], a, result)
    return result


def _solid_angles(
    p: np.ndarray, a: np.ndarray, b: np.ndarray, c: np.ndarray
) -> np.ndarray:
    """Per point and triangle the signed solid angle it subtends (Van Oosterom and Strackee 1983)."""
    x, y, z = a - p, b - p, c - p
    lx, ly, lz = (
        np.linalg.norm(x, axis=-1),
        np.linalg.norm(y, axis=-1),
        np.linalg.norm(z, axis=-1),
    )
    numerator = np.sum(x * np.cross(y, z), axis=-1)
    denominator = (
        lx * ly * lz
        + np.sum(x * y, axis=-1) * lz
        + np.sum(x * z, axis=-1) * ly
        + np.sum(y * z, axis=-1) * lx
    )
    return 2.0 * np.arctan2(numerator, denominator)


def signed_distances(points, vertices, faces) -> np.ndarray:
    """The signed distance from each point to the closed mesh (vertices, faces ccw seen from outside)."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    corners = np.asarray(vertices, dtype=np.float64)[
        np.asarray(faces, dtype=np.int64)
    ]
    area = np.linalg.norm(
        np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]),
        axis=1,
    )
    corners = corners[area > 0.0]
    a, b, c = (corners[None, :, k] for k in range(3))
    chunk = max(1, _CHUNK // max(len(corners), 1))
    distances = np.empty(len(points))
    for start in range(0, len(points), chunk):
        p = points[start : start + chunk, None, :]
        closest = _closest_points(p, a, b, c)
        unsigned = np.sqrt(np.min(np.sum((closest - p) ** 2, axis=-1), axis=1))
        winding = np.sum(_solid_angles(p, a, b, c), axis=1) / (4.0 * np.pi)
        distances[start : start + chunk] = np.where(
            np.abs(winding) > 0.5, -unsigned, unsigned
        )
    return distances


def cook_sdf(
    vertices, faces, *, resolution: int = RESOLUTION, band: float | None = None
) -> SparseSdf:
    """The field of a watertight mesh, of `resolution` cells along its longest axis, with bricks wherever a point lies
    within `band` of the surface (two cells by default)."""
    vertices = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    faces = np.asarray(faces, dtype=np.int64).reshape(-1, 3)
    if len(faces) == 0 or not np.all(np.isfinite(vertices)):
        raise ValueError(
            "a field is cooked from a mesh with faces and finite vertices"
        )
    if resolution < BRICK:
        raise ValueError(
            f"a field has at least {BRICK} cells along its longest axis"
        )
    lower, upper = vertices.min(axis=0), vertices.max(axis=0)
    h = float(np.max(upper - lower)) / resolution
    if not h > 0.0:
        raise ValueError("a field is cooked from a mesh with volume")
    band = 2.0 * h if band is None else float(band)
    if band < 0.0:
        raise ValueError("a field's band is not negative")
    # The box holds the band and one more cell around the surface, in whole bricks.
    reach = band + h
    bricks = np.maximum(
        np.ceil((upper - lower + 2.0 * reach) / (BRICK * h)).astype(np.int64), 1
    )
    low = (lower + upper) / 2.0 - bricks * BRICK * h / 2.0
    span = BRICK * h

    zs, ys, xs = np.meshgrid(
        *(np.arange(n + 1) for n in bricks[::-1]), indexing="ij"
    )
    corners = low + np.stack([xs, ys, zs], axis=-1).reshape(-1, 3) * span
    coarse = signed_distances(corners, vertices, faces).reshape(
        bricks[2] + 1, bricks[1] + 1, bricks[0] + 1
    )

    # A point of a brick lies within the band only if the brick's center does within the band and half its diagonal.
    zc, yc, xc = np.meshgrid(
        *(np.arange(n) for n in bricks[::-1]), indexing="ij"
    )
    centers = (
        low + (np.stack([xc, yc, zc], axis=-1).reshape(-1, 3) + 0.5) * span
    )
    near = (
        np.abs(signed_distances(centers, vertices, faces))
        <= band + span * np.sqrt(3.0) / 2.0
    )
    index = np.full(int(np.prod(bricks)), -1, dtype=np.int32)
    index[near] = np.arange(int(np.sum(near)), dtype=np.int32)
    index = index.reshape(bricks[2], bricks[1], bricks[0])

    offsets = (
        np.stack(
            np.meshgrid(*(np.arange(SAMPLES),) * 3, indexing="ij"), axis=-1
        ).reshape(-1, 3)[:, ::-1]
        * h
    )
    origins = low + np.stack([xc, yc, zc], axis=-1).reshape(-1, 3)[near] * span
    points = (origins[:, None, :] + offsets[None, :, :]).reshape(-1, 3)
    samples = signed_distances(points, vertices, faces).reshape(
        -1, SAMPLES, SAMPLES, SAMPLES
    )
    return SparseSdf(
        low=low,
        h=h,
        bricks=bricks,
        coarse=coarse,
        index=index,
        samples=samples,
        band=band,
    )


@dataclass(frozen=True)
class SdfShape:
    """A collision shape of a closed mesh: its field, and points on its surface that other shapes' distances test."""

    field: SparseSdf
    # (n, 3) surface points, ordered so each run of `POINT_CHUNK` lies close together.
    points: np.ndarray
    # Per run of `POINT_CHUNK` points its bounding sphere's center and radius.
    chunks: np.ndarray
    # The half box about the shape's origin that holds the mesh.
    extent: np.ndarray

    def validate(self) -> None:
        """The field is valid, and every point lies in its chunk's sphere, in the extent, and within a cell of the
        field's zero level."""
        self.field.validate()
        if (
            self.points.ndim != 2
            or self.points.shape[1] != 3
            or len(self.points) == 0
        ):
            raise AssertionError("a shape has surface points")
        if len(self.chunks) != -(-len(self.points) // POINT_CHUNK):
            raise AssertionError("a shape's chunks do not cover its points")
        run = np.arange(len(self.points)) // POINT_CHUNK
        reach = np.linalg.norm(self.points - self.chunks[run, 0:3], axis=1)
        if np.any(reach > self.chunks[run, 3] * (1.0 + 1e-12) + 1e-12):
            raise AssertionError(
                "a surface point lies outside its chunk's sphere"
            )
        if np.any(np.abs(self.points) > self.extent * (1.0 + 1e-12) + 1e-12):
            raise AssertionError(
                "a surface point lies outside the shape's extent"
            )
        distance, _ = self.field.sample(self.points)
        if np.max(np.abs(distance)) > self.field.h:
            raise AssertionError(
                "a surface point lies off the field's zero level by more than a cell"
            )


def _morton(keys: np.ndarray) -> np.ndarray:
    """Per row of non-negative integer keys (x, y, z) below 2^21 the Z-order code of its bits."""
    code = np.zeros(len(keys), dtype=np.uint64)
    keys = keys.astype(np.uint64)
    for bit in range(21):
        for axis in range(3):
            code |= (
                (keys[:, axis] >> np.uint64(bit)) & np.uint64(1)
            ) << np.uint64(3 * bit + axis)
    return code


def surface_points(vertices, faces, spacing: float) -> np.ndarray:
    """Points on a mesh about `spacing` apart: every vertex a face uses, so corners are kept, then per cube of side
    `spacing` that holds no such vertex the first of a denser sampling of the triangles at half the spacing; ordered
    along a Z curve over those cubes."""
    vertices = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)
    faces = np.asarray(faces, dtype=np.int64).reshape(-1, 3)
    corners = vertices[np.unique(faces)]
    triangles = vertices[faces]
    longest = np.max(
        np.linalg.norm(triangles - np.roll(triangles, 1, axis=1), axis=2),
        axis=1,
    )
    steps = np.maximum(np.ceil(longest / (0.5 * spacing)).astype(np.int64), 1)
    candidates = [np.zeros((0, 3))]
    for n in np.unique(steps):
        i, j = np.meshgrid(np.arange(n + 1), np.arange(n + 1), indexing="ij")
        inside = i + j <= n
        weights = (
            np.stack([n - i[inside] - j[inside], i[inside], j[inside]], axis=1)
            / n
        )
        candidates.append(
            np.einsum("kc,tcd->tkd", weights, triangles[steps == n]).reshape(
                -1, 3
            )
        )
    candidates = np.concatenate(candidates)
    every = np.concatenate([corners, candidates])
    low = every.min(axis=0)
    keys = np.floor((every - low) / spacing).astype(np.int64)
    _, first, inverse = np.unique(
        keys, axis=0, return_index=True, return_inverse=True
    )
    inverse = inverse.reshape(-1)
    own = first[inverse] == np.arange(len(every))
    keep = np.concatenate(
        [np.ones(len(corners), dtype=bool), own[len(corners) :]]
    )
    points, kept_keys = every[keep], keys[keep]
    return points[np.argsort(_morton(kept_keys), kind="stable")]


def pack_sdfs(shapes: list[SdfShape]) -> dict[str, np.ndarray]:
    """The arrays of `narrowphase.SdfTable` for `shapes` in order, one placeholder row each when there are none."""
    frames = np.zeros((max(len(shapes), 1), 5))
    ranges = np.zeros((max(len(shapes), 1), 8), dtype=np.int32)
    samples, index, points, chunks = (
        [np.zeros(1)],
        [np.full(1, -1, dtype=np.int32)],
        [],
        [],
    )
    sample_start = index_start = point_start = chunk_start = 0
    for number, shape in enumerate(shapes):
        field = shape.field
        frames[number] = [*field.low, field.h, field.band]
        coarse = field.coarse.reshape(-1)
        rows = field.index.reshape(-1)
        bricks_start = sample_start + len(coarse)
        ranges[number] = [
            *field.bricks,
            sample_start,
            index_start,
            point_start,
            len(shape.points),
            chunk_start,
        ]
        samples += [coarse, field.samples.reshape(-1)]
        index.append(
            np.where(rows >= 0, bricks_start + rows * BRICK_SAMPLES, -1).astype(
                np.int32
            )
        )
        points.append(shape.points)
        chunks.append(shape.chunks)
        sample_start = bricks_start + field.samples.size
        index_start += len(rows)
        point_start += len(shape.points)
        chunk_start += len(shape.chunks)
    if shapes:
        samples, index = samples[1:], index[1:]
    return {
        "frames": frames,
        "ranges": ranges,
        "samples": np.concatenate(samples),
        "index": np.concatenate(index),
        "points": np.concatenate(points) if points else np.zeros((1, 3)),
        "chunks": np.concatenate(chunks) if chunks else np.zeros((1, 4)),
    }


def cook_sdf_shape(
    vertices,
    faces,
    *,
    resolution: int = RESOLUTION,
    band: float | None = None,
    spacing: float | None = None,
) -> SdfShape:
    """The field of a closed mesh (`cook_sdf`) with surface points `spacing` apart, two cells by default."""
    field = cook_sdf(vertices, faces, resolution=resolution, band=band)
    spacing = 2.0 * field.h if spacing is None else float(spacing)
    if not spacing > 0.0:
        raise ValueError("a shape's surface points have a positive spacing")
    points = surface_points(vertices, faces, spacing)
    runs = [
        points[start : start + POINT_CHUNK]
        for start in range(0, len(points), POINT_CHUNK)
    ]
    centers = np.array(
        [(run.min(axis=0) + run.max(axis=0)) / 2.0 for run in runs]
    )
    radii = np.array(
        [
            np.max(np.linalg.norm(run - center, axis=1))
            for run, center in zip(runs, centers, strict=True)
        ]
    )
    used = np.asarray(vertices, dtype=np.float64).reshape(-1, 3)[
        np.unique(np.asarray(faces).reshape(-1))
    ]
    extent = np.max(np.abs(used), axis=0)
    return SdfShape(
        field=field,
        points=points,
        chunks=np.column_stack([centers, radii]),
        extent=extent,
    )
