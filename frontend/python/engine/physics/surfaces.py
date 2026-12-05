"""Static surfaces cooked into triangles on the host (design.md "Narrowphase").

A triangle mesh or heightmap becomes triangles as `geometry::TriangleMesh` and `geometry::Heightmap` build them, each
with its active edges: a contact on an inactive edge or vertex takes the triangle's normal, since the surface there is
flat or concave. A triangle is stored as a shape row of kind `TRIANGLE`: its frame has its first corner as origin, x
along its first edge and z along its normal, so its size is (first edge's length, third corner's x, third corner's y).
"""

from __future__ import annotations

import numpy as np

# scipy is imported where it is used: the Program cooker imports this module without it, and only the host cooks
# surfaces.

# `geometry::edgeActive`: an edge is active where the surface turns convexly by more than acos(0.996).
MAX_FLAT_COSINE = 0.996
# `utils::epsilon<float>()`, since the geometry library's surfaces are single precision.
EPSILON = 1e-6


def _normals(corners: np.ndarray) -> np.ndarray:
    n = np.cross(
        corners[..., 1, :] - corners[..., 0, :],
        corners[..., 2, :] - corners[..., 0, :],
    )
    length = np.linalg.norm(n, axis=-1, keepdims=True)
    return np.divide(n, length, out=np.zeros_like(n), where=length > 0.0)


def _edge_active(normal, a, b, across, neighbor_normal) -> np.ndarray:
    scale = np.maximum(
        np.maximum(
            np.linalg.norm(b - a, axis=-1), np.linalg.norm(across - a, axis=-1)
        ),
        EPSILON,
    )
    convex = np.einsum("...i,...i->...", normal, across - a) < -EPSILON * scale
    return convex & (
        np.einsum("...i,...i->...", normal, neighbor_normal) < MAX_FLAT_COSINE
    )


def heightmap_triangles(heights, cell) -> tuple[np.ndarray, np.ndarray]:
    """The triangles of a heightmap in its own frame, in face order, and their active edge bits (bit i for the edge
    from corner i to corner i + 1). Heights are rows along y and columns along x, centered on the origin; each cell
    splits along its diagonal from (row, col + 1) to (row + 1, col)."""
    h = np.asarray(heights, dtype=np.float64)
    if h.ndim != 2 or h.shape[0] < 2 or h.shape[1] < 2:
        raise ValueError("a heightmap has at least two rows and two columns")
    cell = np.asarray(cell, dtype=np.float64).reshape(2)
    if not np.all(cell > 0.0):
        raise ValueError("a heightmap's cells have positive sizes")
    rows, cols = h.shape
    x = np.arange(cols) * cell[0] - cell[0] * (cols - 1) / 2.0
    y = np.arange(rows) * cell[1] - cell[1] * (rows - 1) / 2.0
    vertices = np.stack(np.broadcast_arrays(x[None, :], y[:, None], h), axis=-1)
    # Corners as (row, col) offsets from each cell's lowest corner: triangle 0, then triangle 1.
    offsets = (((0, 0), (0, 1), (1, 0)), ((1, 1), (1, 0), (0, 1)))
    corners = np.stack(
        [
            np.stack(
                [
                    vertices[r : r + rows - 1, c : c + cols - 1]
                    for r, c in offsets[half]
                ],
                axis=-2,
            )
            for half in range(2)
        ],
        axis=2,
    )
    normals = _normals(corners)
    active = np.zeros((rows - 1, cols - 1, 2), dtype=np.int32)
    for half in range(2):
        other = 1 - half
        step = -1 if half == 0 else 1
        # Edge 0 borders the cell a row away, edge 1 is the shared diagonal, edge 2 borders the cell a column away.
        for edge, (dr, dc) in enumerate(((step, 0), (0, 0), (0, step))):
            r = np.arange(rows - 1)[:, None] + dr
            c = np.arange(cols - 1)[None, :] + dc
            inside = (r >= 0) & (c >= 0) & (r < rows - 1) & (c < cols - 1)
            rc, cc = np.clip(r, 0, rows - 2), np.clip(c, 0, cols - 2)
            neighbor = corners[rc, cc, other]
            bits = _edge_active(
                normals[:, :, half],
                corners[:, :, half, edge],
                corners[:, :, half, (edge + 1) % 3],
                neighbor[..., (edge + 2) % 3, :],
                normals[rc, cc, other],
            )
            active[:, :, half] |= np.where(~inside | bits, 1 << edge, 0)
    return corners.reshape(-1, 3, 3), active.reshape(-1)


def mesh_triangles(positions, triangles) -> tuple[np.ndarray, np.ndarray]:
    """The triangles of a mesh, corners ccw about their normals, and their active edge bits: an edge two triangles
    share is active by its turn, and a border or an edge more triangles share is active."""
    positions = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
    indices = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
    if indices.size and (
        indices.min() < 0 or indices.max() >= positions.shape[0]
    ):
        raise ValueError("a mesh triangle names a point the mesh does not have")
    corners = positions[indices]
    normals = _normals(corners)
    count = indices.shape[0]
    active = np.full(count, 0b111, dtype=np.int32)
    ends = np.stack([indices, np.roll(indices, -1, axis=1)], axis=-1).reshape(
        -1, 2
    )
    keys = np.sort(ends, axis=1)
    _, inverse, shared = np.unique(
        keys, axis=0, return_inverse=True, return_counts=True
    )
    inverse = inverse.reshape(-1)
    sides = np.flatnonzero(shared[inverse] == 2)
    sides = sides[np.argsort(inverse[sides], kind="stable")]
    first, second = sides[0::2], sides[1::2]
    for side, other in ((first, second), (second, first)):
        triangle, edge = side // 3, side % 3
        neighbor, neighbor_edge = other // 3, other % 3
        flat = ~_edge_active(
            normals[triangle],
            corners[triangle, edge],
            corners[triangle, (edge + 1) % 3],
            corners[neighbor, (neighbor_edge + 2) % 3],
            normals[neighbor],
        )
        np.bitwise_and.at(active, triangle[flat], ~(1 << edge[flat]))
    return corners, active


def placed(corners: np.ndarray, position, rotation) -> np.ndarray:
    """Corners moved from the surface's frame by its pose, `rotation` a quaternion (w, x, y, z)."""
    from scipy.spatial.transform import Rotation

    w, x, y, z = np.asarray(rotation, dtype=np.float64) / np.linalg.norm(
        rotation
    )
    turn = Rotation.from_quat([x, y, z, w]).as_matrix()
    return corners @ turn.T + np.asarray(position, dtype=np.float64)


def triangle_rows(corners: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Per triangle with an area its shape geometry (size, origin, rotation w, x, y, z), and which triangles those
    are; a degenerate triangle has no normal and never touches anything."""
    from scipy.spatial.transform import Rotation

    first = corners[:, 1] - corners[:, 0]
    third = corners[:, 2] - corners[:, 0]
    n = np.cross(first, third)
    area = np.linalg.norm(n, axis=1)
    length = np.linalg.norm(first, axis=1)
    kept = np.flatnonzero(
        (area > 1e-12 * np.maximum(length, 1.0) ** 2) & (length > 0.0)
    )
    if kept.size == 0:
        return np.zeros((0, 10)), kept
    ex = first[kept] / length[kept, None]
    ez = n[kept] / area[kept, None]
    ey = np.cross(ez, ex)
    frames = np.stack([ex, ey, ez], axis=-1)
    xyzw = Rotation.from_matrix(frames).as_quat()
    size = np.stack(
        [
            length[kept],
            np.einsum("ij,ij->i", third[kept], ex),
            np.einsum("ij,ij->i", third[kept], ey),
        ],
        axis=1,
    )
    geometry = np.concatenate(
        [size, corners[kept, 0], xyzw[:, 3:4], xyzw[:, 0:3]], axis=1
    )
    return geometry, kept


def plane_rotation(normal) -> np.ndarray:
    """A rotation (w, x, y, z) taking local z to `normal`."""
    from scipy.spatial.transform import Rotation

    n = np.asarray(normal, dtype=np.float64)
    if not np.linalg.norm(n) > 0.0:
        raise ValueError("a plane has a nonzero normal")
    n = n / np.linalg.norm(n)
    turn, _ = Rotation.align_vectors([n], [[0.0, 0.0, 1.0]])
    x, y, z, w = turn.as_quat()
    return np.array([w, x, y, z])
