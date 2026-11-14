"""Authored deformables (`*.deformable.json`) into cooked deformables and the render mesh that rides on them.

A manifest names one deformable of one kind:

- `cloth`: a `grid` (size, cells, origin and the two world `axes` it spans, optionally cut into `strips`) or a
  triangle `mesh` file, welded into particles;
- `solid`: a `box` (size, cells, origin) of Kuhn tets, or a closed `mesh` file filled with a body-centered cubic
  lattice of `cell` spacing, kept where the mesh's generalized winding number exceeds one half;
- `rod`: a `line` (from, to, segments) or a `polyline` of points, drawn as a tube of `radius`.

`pin` lists boxes (low, high) whose particles are pinned, `material` the kind's material fields and `options` the
`VbdOptions` fields. Mesh paths are relative to the manifest.

The render mesh is cooked here too, so the runtime only applies it: per render vertex up to four particles and
weights, a rest offset and a rest axis (`RenderMesh`). A cloth vertex is its particle, a solid's boundary or embedded
source vertex is its tet's barycentric blend, and a rod's tube vertex is its particle plus its ring offset turned by
the least rotation from the rest tangent to the current one (the tangent from the particles before and after it).
Each vertex also names four neighbors (`rings`) whose placed points give its normal and tangent. A cloth's render
mesh is two-sided: a back sheet of the same vertices, wound and ringed the other way.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, fields, replace
from pathlib import Path

import numpy as np

from engine.physics.deformable_cook import (
    TETS,
    ClothMaterial,
    CookedDeformables,
    DeformableBuilder,
    RodMaterial,
    SolidMaterial,
    grid_cloth,
    grid_solid,
)
from engine.physics.vbd import VbdOptions

MANIFEST_SUFFIX = ".deformable.json"
KINDS = ("cloth", "solid", "rod")
_AXES = {"x": 0, "y": 1, "z": 2}
_PIN_TOLERANCE = 1e-9
# A rod's tube has this many points around each particle.
TUBE_SIDES = 8
# A neighbor stands in a vertex's ring direction when it lies within 67.5 degrees of it, so the four directions'
# cones tile the plane.
_RING_COSINE = float(np.cos(np.radians(67.5)))


@dataclass(frozen=True)
class RenderMesh:
    """What the runtime draws: per vertex its rest position and uv, the four particles it blends (`corners`) by
    `weights`, and for a tube its `offset` from the blend and the rest `axis` the offset turns with (zero elsewhere);
    `triangles` wind outward. A tube vertex's axis is the rest tangent from `corners[:, 1]` to `corners[:, 2]`.
    `rings` are four render vertices (a, b, c, d) about each vertex: its normal is cross(p_a - p_c, p_b - p_d) and its
    tangent p_a - p_c (`normal_rings`)."""

    positions: np.ndarray
    uvs: np.ndarray
    triangles: np.ndarray
    corners: np.ndarray
    weights: np.ndarray
    offsets: np.ndarray
    axes: np.ndarray
    rings: np.ndarray

    def to_json(self) -> dict:
        return {
            "positions": self.positions.ravel().tolist(),
            "uvs": self.uvs.ravel().tolist(),
            "triangles": self.triangles.astype(np.int64).ravel().tolist(),
            "corners": self.corners.astype(np.int64).ravel().tolist(),
            "weights": self.weights.ravel().tolist(),
            "offsets": self.offsets.ravel().tolist(),
            "axes": self.axes.ravel().tolist(),
            "rings": self.rings.astype(np.int64).ravel().tolist(),
        }


def normal_rings(
    positions: np.ndarray, uvs: np.ndarray, triangles: np.ndarray
) -> np.ndarray:
    """Per vertex the neighbors (a, b, c, d) lying nearest its +u, +v, -u and -v directions in its tangent plane, or
    the vertex itself where no neighbor lies that way. The directions are the uv's u projected into the plane of the
    vertex's area-weighted normal and that normal crossed with it, so cross(p_a - p_c, p_b - p_d) is the normal at
    rest: central differences on a grid, one-sided along a border."""
    n = positions.shape[0]
    a, b, c = (positions[triangles[:, k]] for k in range(3))
    normals = np.zeros((n, 3))
    along_u = np.zeros((n, 3))
    face_normals = np.cross(b - a, c - a)
    du1, du2 = (
        uvs[triangles[:, 1]] - uvs[triangles[:, 0]],
        uvs[triangles[:, 2]] - uvs[triangles[:, 0]],
    )
    det = du1[:, 0] * du2[:, 1] - du2[:, 0] * du1[:, 1]
    safe = np.where(np.abs(det) > 1e-20, det, np.inf)
    face_u = ((b - a) * du2[:, 1:2] - (c - a) * du1[:, 1:2]) / safe[:, None]
    for k in range(3):
        np.add.at(normals, triangles[:, k], face_normals)
        np.add.at(along_u, triangles[:, k], face_u)
    normals /= np.maximum(
        np.linalg.norm(normals, axis=1, keepdims=True), 1e-300
    )
    along_u -= normals * np.einsum("vi,vi->v", along_u, normals)[:, None]
    flat = np.linalg.norm(along_u, axis=1) < 1e-12
    seed = np.eye(3)[np.argmin(np.abs(normals[flat]), axis=1)]
    along_u[flat] = np.cross(normals[flat], seed)
    along_u /= np.linalg.norm(along_u, axis=1, keepdims=True)
    along_v = np.cross(normals, along_u)

    edges = np.concatenate(
        [triangles[:, [0, 1]], triangles[:, [1, 2]], triangles[:, [2, 0]]]
    )
    edges = np.unique(np.concatenate([edges, edges[:, ::-1]]), axis=0)
    source, target = edges[:, 0], edges[:, 1]
    d = positions[target] - positions[source]
    du = np.einsum("ei,ei->e", d, along_u[source])
    dv = np.einsum("ei,ei->e", d, along_v[source])
    reach = np.maximum(np.hypot(du, dv), 1e-300)
    rings = np.repeat(np.arange(n)[:, None], 4, axis=1)
    for k, score in enumerate(
        (du / reach, dv / reach, -du / reach, -dv / reach)
    ):
        near = score > _RING_COSINE
        order = np.lexsort((score[near], source[near]))
        sources, targets = source[near][order], target[near][order]
        best = np.r_[sources[1:] != sources[:-1], True]
        rings[sources[best], k] = targets[best]
    return rings


def render_mesh(
    positions, uvs, triangles, corners, weights, offsets, axes
) -> RenderMesh:
    return RenderMesh(
        positions,
        uvs,
        triangles,
        corners,
        weights,
        offsets,
        axes,
        normal_rings(positions, uvs, triangles),
    )


def two_sided(render: RenderMesh) -> RenderMesh:
    """`render` with a back sheet: its vertices again, the triangles wound the other way and each ring's b and d
    swapped, so the back's normals face away from the front's."""
    n = render.positions.shape[0]

    def twice(values):
        return np.concatenate([values, values])

    return RenderMesh(
        twice(render.positions),
        twice(render.uvs),
        np.concatenate([render.triangles, render.triangles[:, [0, 2, 1]] + n]),
        twice(render.corners),
        twice(render.weights),
        twice(render.offsets),
        twice(render.axes),
        np.concatenate([render.rings, render.rings[:, [0, 3, 2, 1]] + n]),
    )


@dataclass(frozen=True)
class SourcedDeformable:
    """A manifest cooked: its particles and elements, its solve options, the simulation mesh the runtime loads (`tets`
    for a solid, `strands` as point offsets for a rod) and its render mesh."""

    name: str
    kind: str
    cooked: CookedDeformables
    options: VbdOptions
    render: RenderMesh
    strands: np.ndarray

    def mesh_json(self) -> dict:
        mesh = {"kind": self.kind}
        if self.kind == "solid":
            mesh["tets"] = (
                self.cooked.elements[TETS].astype(np.int64).ravel().tolist()
            )
        if self.kind == "rod":
            mesh["strands"] = self.strands.astype(np.int64).tolist()
        return mesh


def read_obj(
    path: Path,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """An OBJ file's points, its faces fanned into triangles over (point, uv) vertices, and per vertex its point and
    uv (zero without `vt`)."""
    points, uvs, faces = [], [], []
    for line in path.read_text().splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "v":
            points.append([float(v) for v in parts[1:4]])
        elif parts[0] == "vt":
            uvs.append([float(v) for v in parts[1:3]])
        elif parts[0] == "f":
            corners = []
            for corner in parts[1:]:
                ids = corner.split("/")
                p = int(ids[0])
                t = int(ids[1]) if len(ids) > 1 and ids[1] else 0
                corners.append(
                    (
                        p - 1 if p > 0 else len(points) + p,
                        t - 1 if t > 0 else (len(uvs) + t if t else -1),
                    )
                )
            faces.extend(
                (corners[0], corners[k], corners[k + 1])
                for k in range(1, len(corners) - 1)
            )
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    uvs = np.asarray(uvs, dtype=np.float64).reshape(-1, 2)
    pairs = np.asarray(faces, dtype=np.int64).reshape(-1, 2)
    vertices, triangles = np.unique(pairs, axis=0, return_inverse=True)
    vertex_uvs = np.zeros((vertices.shape[0], 2))
    textured = vertices[:, 1] >= 0
    vertex_uvs[textured] = uvs[vertices[textured, 1]]
    return points, triangles.reshape(-1, 3), vertices[:, 0], vertex_uvs


def weld(points: np.ndarray, tolerance: float) -> tuple[np.ndarray, np.ndarray]:
    """`points` merged where they round to one cell of `tolerance`: the merged points and each point's index in them."""
    keys = np.round(points / tolerance).astype(np.int64)
    _, first, inverse = np.unique(
        keys, axis=0, return_index=True, return_inverse=True
    )
    return points[first], inverse.ravel()


def winding_numbers(
    queries: np.ndarray,
    points: np.ndarray,
    triangles: np.ndarray,
    chunk: int = 4096,
) -> np.ndarray:
    """The generalized winding number of the surface at each query (Jacobson et al. 2013): the triangles' signed solid
    angles (Van Oosterom and Strackee 1983) summed over 4 pi, 1 inside a closed outward surface and 0 outside."""
    result = np.zeros(queries.shape[0])
    corners = points[triangles]
    for start in range(0, queries.shape[0], chunk):
        q = queries[start : start + chunk]
        a, b, c = (corners[None, :, k, :] - q[:, None, :] for k in range(3))
        la, lb, lc = (np.linalg.norm(v, axis=2) for v in (a, b, c))
        numerator = np.einsum("qti,qti->qt", a, np.cross(b, c))
        denominator = (
            la * lb * lc
            + np.einsum("qti,qti->qt", a, b) * lc
            + np.einsum("qti,qti->qt", b, c) * la
            + np.einsum("qti,qti->qt", c, a) * lb
        )
        result[start : start + chunk] = np.arctan2(numerator, denominator).sum(
            axis=1
        ) / (2.0 * np.pi)
    return result


def bcc_lattice(
    low: np.ndarray, high: np.ndarray, cell: float
) -> tuple[np.ndarray, np.ndarray]:
    """The body-centered cubic tets over the box (Molino et al. 2003): the grid of `cell` spacing over the box padded by
    one cell, plus its cell centers; each two centers adjacent across a grid face make four tets with that face's
    edges. Every tet has positive volume."""
    count = np.ceil((high - low) / cell).astype(np.int64) + 2
    origin = low - cell
    nodes = count + 1
    gz, gy, gx = np.meshgrid(
        *(np.arange(n) for n in nodes[::-1]), indexing="ij"
    )
    grid = np.stack([gx.ravel(), gy.ravel(), gz.ravel()], axis=1)
    cz, cy, cx = np.meshgrid(
        *(np.arange(n) for n in count[::-1]), indexing="ij"
    )
    cells = np.stack([cx.ravel(), cy.ravel(), cz.ravel()], axis=1)
    positions = np.concatenate(
        [origin + grid * cell, origin + (cells + 0.5) * cell]
    )

    def node(ijk):
        return (ijk[:, 2] * nodes[1] + ijk[:, 1]) * nodes[0] + ijk[:, 0]

    def center(ijk):
        return (
            grid.shape[0]
            + (ijk[:, 2] * count[1] + ijk[:, 1]) * count[0]
            + ijk[:, 0]
        )

    tets = []
    for axis in range(3):
        u, v = (axis + 1) % 3, (axis + 2) % 3
        step = np.eye(3, dtype=np.int64)
        near = cells[cells[:, axis] + 1 < count[axis]]
        far = near + step[axis]
        face = near + step[axis]
        ring = [face, face + step[u], face + step[u] + step[v], face + step[v]]
        for k in range(4):
            tets.append(
                np.stack(
                    [
                        center(near),
                        center(far),
                        node(ring[k]),
                        node(ring[(k + 1) % 4]),
                    ],
                    axis=1,
                )
            )
    tets = np.concatenate(tets)
    return positions, oriented(positions, tets)


def oriented(positions: np.ndarray, tets: np.ndarray) -> np.ndarray:
    """`tets` with corners 2 and 3 swapped where the volume is negative."""
    tets = tets.copy()
    x0 = positions[tets[:, 0]]
    volume = np.einsum(
        "ti,ti->t",
        positions[tets[:, 1]] - x0,
        np.cross(positions[tets[:, 2]] - x0, positions[tets[:, 3]] - x0),
    )
    flipped = volume < 0.0
    tets[flipped, 2], tets[flipped, 3] = (
        tets[flipped, 3].copy(),
        tets[flipped, 2].copy(),
    )
    return tets


def carve(
    positions: np.ndarray, tets: np.ndarray, inside: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """The tets whose `inside` flag holds, over only the points they use, renumbered in order."""
    kept = tets[inside]
    used = np.unique(kept)
    renumber = np.full(positions.shape[0], -1, dtype=np.int64)
    renumber[used] = np.arange(used.size)
    return positions[used], renumber[kept]


def barycentric(
    positions: np.ndarray,
    tets: np.ndarray,
    points: np.ndarray,
    chunk: int = 2048,
):
    """Per point the tet holding it, or nearest it by its least weight, and its four weights there."""
    x0 = positions[tets[:, 0]]
    columns = np.stack([positions[tets[:, k]] - x0 for k in (1, 2, 3)], axis=2)
    inverse = np.linalg.inv(columns)
    best = np.zeros(points.shape[0], dtype=np.int64)
    weights = np.zeros((points.shape[0], 4))
    for start in range(0, points.shape[0], chunk):
        p = points[start : start + chunk]
        tail = np.einsum(
            "tij,ptj->pti", inverse, p[:, None, :] - x0[None, :, :]
        )
        w = np.concatenate(
            [1.0 - tail.sum(axis=2, keepdims=True), tail], axis=2
        )
        least = w.min(axis=2)
        pick = np.argmax(least, axis=1)
        best[start : start + chunk] = pick
        weights[start : start + chunk] = w[np.arange(p.shape[0]), pick]
    return best, weights


def planar_uvs(points: np.ndarray, normal_axis: int) -> np.ndarray:
    """`points` projected onto the plane across `normal_axis`, scaled to their extent there."""
    u, v = [axis for axis in range(3) if axis != normal_axis]
    low = points.min(axis=0)
    extent = np.maximum(points.max(axis=0) - low, 1e-12)
    return np.stack(
        [
            (points[:, u] - low[u]) / extent[u],
            (points[:, v] - low[v]) / extent[v],
        ],
        axis=1,
    )


def particle_render(
    positions: np.ndarray,
    vertices: np.ndarray,
    uvs: np.ndarray,
    triangles: np.ndarray,
) -> RenderMesh:
    """A render mesh whose vertex k is particle `vertices[k]`."""
    n = vertices.shape[0]
    corners = np.repeat(vertices[:, None], 4, axis=1)
    weights = np.zeros((n, 4))
    weights[:, 0] = 1.0
    zero = np.zeros((n, 3))
    return render_mesh(
        positions[vertices], uvs, triangles, corners, weights, zero, zero
    )


def solid_boundary_render(
    positions: np.ndarray, tets: np.ndarray
) -> RenderMesh:
    """The solid's unshared faces, each face's corners split by the axis its normal leans to most, so a box's sides
    shade flat, with uvs projected along that axis."""
    faces = np.concatenate(
        [
            tets[:, [1, 2, 3]],
            tets[:, [0, 3, 2]],
            tets[:, [0, 1, 3]],
            tets[:, [0, 2, 1]],
        ]
    )
    keys = np.sort(faces, axis=1)
    _, inverse, counts = np.unique(
        keys, axis=0, return_inverse=True, return_counts=True
    )
    faces = faces[counts[inverse.ravel()] == 1]
    a, b, c = (positions[faces[:, k]] for k in range(3))
    normals = np.cross(b - a, c - a)
    axis = np.argmax(np.abs(normals), axis=1)
    side = 2 * axis + (normals[np.arange(axis.size), axis] > 0.0)
    pairs = np.stack([faces.ravel(), np.repeat(side, 3)], axis=1)
    vertices, triangles = np.unique(pairs, axis=0, return_inverse=True)
    uvs = np.zeros((vertices.shape[0], 2))
    for s in np.unique(vertices[:, 1]):
        mask = vertices[:, 1] == s
        uvs[mask] = planar_uvs(positions[vertices[mask, 0]], int(s) // 2)
    return particle_render(
        positions, vertices[:, 0], uvs, triangles.reshape(-1, 3)
    )


def embedded_render(
    positions: np.ndarray, tets: np.ndarray, points: np.ndarray, uvs, triangles
) -> RenderMesh:
    """The render mesh `points` carried by the tets holding them."""
    tet, weights = barycentric(positions, tets, points)
    zero = np.zeros((points.shape[0], 3))
    return render_mesh(points, uvs, triangles, tets[tet], weights, zero, zero)


def tube_render(
    rest: np.ndarray, strands: np.ndarray, radius: float
) -> RenderMesh:
    """Per particle a ring of `TUBE_SIDES` points about its rest tangent, rings joined along each strand."""
    angles = 2.0 * np.pi * np.arange(TUBE_SIDES) / TUBE_SIDES
    blocks = []
    triangles = []
    count = 0
    for s in range(strands.size - 1):
        ids = np.arange(strands[s], strands[s + 1])
        before = np.concatenate([ids[:1], ids[:-1]])
        after = np.concatenate([ids[1:], ids[-1:]])
        tangent = rest[after] - rest[before]
        tangent /= np.linalg.norm(tangent, axis=1, keepdims=True)
        # Each ring's frame is the first's carried along by the least rotation between tangents (parallel transport).
        seed = np.eye(3)[np.argmin(np.abs(tangent[0]))]
        normal = np.cross(tangent[0], seed)
        normal /= np.linalg.norm(normal)
        normals = [normal]
        for k in range(1, ids.size):
            n = normals[-1] - tangent[k] * (normals[-1] @ tangent[k])
            normals.append(n / np.linalg.norm(n))
        normals = np.asarray(normals)
        binormals = np.cross(tangent, normals)
        ring = radius * (
            np.cos(angles)[None, :, None] * normals[:, None]
            + np.sin(angles)[None, :, None] * binormals[:, None]
        )
        m = ids.size
        corners = np.zeros((m, TUBE_SIDES, 4), dtype=np.int64)
        corners[:, :, 0] = ids[:, None]
        corners[:, :, 1] = before[:, None]
        corners[:, :, 2] = after[:, None]
        corners[:, :, 3] = ids[:, None]
        weights = np.zeros((m, TUBE_SIDES, 4))
        weights[:, :, 0] = 1.0
        along = np.concatenate(
            [
                [0.0],
                np.cumsum(np.linalg.norm(np.diff(rest[ids], axis=0), axis=1)),
            ]
        )
        uvs = np.stack(
            np.broadcast_arrays(
                angles[None, :] / (2.0 * np.pi),
                along[:, None] / max(along[-1], 1e-12),
            ),
            axis=2,
        )
        blocks.append(
            (
                rest[ids][:, None, :] + ring,
                uvs,
                corners,
                weights,
                ring,
                np.broadcast_to(
                    rest[after] - rest[before], (TUBE_SIDES, m, 3)
                ).transpose(1, 0, 2),
            )
        )
        r, k = np.meshgrid(
            np.arange(m - 1), np.arange(TUBE_SIDES), indexing="ij"
        )
        a = count + r * TUBE_SIDES + k
        b = count + r * TUBE_SIDES + (k + 1) % TUBE_SIDES
        c, d = a + TUBE_SIDES, b + TUBE_SIDES
        triangles.append(np.stack([a, b, d], axis=-1).reshape(-1, 3))
        triangles.append(np.stack([a, d, c], axis=-1).reshape(-1, 3))
        count += m * TUBE_SIDES
    columns = [
        np.concatenate(
            [block[i].reshape(-1, block[i].shape[-1]) for block in blocks]
        )
        for i in range(6)
    ]
    return render_mesh(
        columns[0],
        columns[1],
        np.concatenate(triangles),
        columns[2],
        columns[3],
        columns[4],
        columns[5],
    )


def _pinned(points: np.ndarray, boxes) -> np.ndarray:
    held = np.zeros(points.shape[0], dtype=bool)
    for box in boxes:
        low = np.asarray(box["low"], dtype=np.float64) - _PIN_TOLERANCE
        high = np.asarray(box["high"], dtype=np.float64) + _PIN_TOLERANCE
        held |= np.all((points >= low) & (points <= high), axis=1)
    return np.flatnonzero(held)


def _material(kind: type, values: dict):
    known = {f.name for f in fields(kind)}
    unknown = set(values) - known
    if unknown:
        raise ValueError(f"{kind.__name__} has no fields {sorted(unknown)}")
    return kind(**values)


def _grid_sheet(grid: dict) -> list[tuple[np.ndarray, np.ndarray]]:
    """The grid's sheets in the world: one, or `strips` side by side along its first axis with `gap` between."""
    size = np.asarray(grid["size"], dtype=np.float64)
    cells = tuple(grid["cells"])
    origin = np.asarray(grid.get("origin", (0.0, 0.0, 0.0)), dtype=np.float64)
    u, v = (_AXES[a] for a in grid.get("axes", ("x", "y")))
    strips = int(grid.get("strips", 1))
    gap = float(grid.get("gap", 0.0))
    if cells[0] % strips:
        raise ValueError(
            "a strip grid's first cell count splits evenly into its strips"
        )
    width = (size[0] - gap * (strips - 1)) / strips
    sheets = []
    for s in range(strips):
        local, triangles = grid_cloth(
            (width if strips > 1 else size[0], size[1]),
            (cells[0] // strips, cells[1]),
        )
        placed = np.zeros_like(local)
        placed[:, u] = local[:, 0] + s * (width + gap)
        placed[:, v] = local[:, 1]
        sheets.append((origin + placed, triangles))
    return sheets


def cook_manifest(path: Path) -> SourcedDeformable:
    """The deformable `path` authors."""
    spec = json.loads(Path(path).read_text())
    name = Path(path).name[: -len(MANIFEST_SUFFIX)]
    kind = spec["kind"]
    if kind not in KINDS:
        raise ValueError(f"{path}: a deformable is one of {KINDS}, not {kind}")
    options = replace(VbdOptions(), ground=None, **spec.get("options", {}))
    pins = spec.get("pin", [])
    builder = DeformableBuilder()
    strands = np.zeros(0, dtype=np.int64)
    if kind == "cloth":
        material = _material(ClothMaterial, spec.get("material", {}))
        # Per sheet its render vertices' particles, their uvs and its triangles over its own render vertices.
        sheets = []
        if "grid" in spec:
            for points, triangles in _grid_sheet(spec["grid"]):
                first = builder.add_cloth(
                    points, triangles, material, pinned=_pinned(points, pins)
                )
                uvs = planar_uvs(points, int(np.argmin(np.ptp(points, axis=0))))
                sheets.append(
                    (np.arange(points.shape[0]) + first, uvs, triangles)
                )
        else:
            points, triangles, vertex_points, uvs = read_obj(
                Path(path).parent / spec["mesh"]
            )
            welded, index = weld(points, float(spec.get("weld", 1e-6)))
            builder.add_cloth(
                welded,
                index[vertex_points][triangles],
                material,
                pinned=_pinned(welded, pins),
            )
            sheets.append((index[vertex_points], uvs, triangles))
        cooked = builder.build()
        starts = np.cumsum([0] + [sheet[0].size for sheet in sheets])
        render = two_sided(
            particle_render(
                cooked.positions,
                np.concatenate([sheet[0] for sheet in sheets]),
                np.concatenate([sheet[1] for sheet in sheets]),
                np.concatenate(
                    [
                        sheet[2] + start
                        for sheet, start in zip(sheets, starts, strict=False)
                    ]
                ),
            )
        )
    elif kind == "solid":
        material = _material(SolidMaterial, spec.get("material", {}))
        if "box" in spec:
            box = spec["box"]
            points, tets = grid_solid(
                tuple(box["size"]),
                tuple(box["cells"]),
                box.get("origin", (0.0, 0.0, 0.0)),
            )
            builder.add_solid(
                points, tets, material, pinned=_pinned(points, pins)
            )
            cooked = builder.build()
            render = solid_boundary_render(
                cooked.positions, cooked.elements[TETS].astype(np.int64)
            )
        else:
            surface, triangles, vertex_points, uvs = read_obj(
                Path(path).parent / spec["mesh"]
            )
            welded, index = weld(surface, 1e-9)
            closed = index[vertex_points][triangles]
            cell = float(spec["cell"])
            lattice, tets = bcc_lattice(
                welded.min(axis=0), welded.max(axis=0), cell
            )
            # The cage keeps the tets reaching into the mesh and every tet holding a render point, so each render
            # point blends from the tet it lies in.
            inside = (
                winding_numbers(
                    np.concatenate([lattice, lattice[tets].mean(axis=1)]),
                    welded,
                    closed,
                )
                > 0.5
            )
            kept = inside[lattice.shape[0] :] | inside[: lattice.shape[0]][
                tets
            ].any(axis=1)
            kept[barycentric(lattice, tets, surface[vertex_points])[0]] = True
            points, tets = carve(lattice, tets, kept)
            builder.add_solid(
                points, tets, material, pinned=_pinned(points, pins)
            )
            cooked = builder.build()
            render = embedded_render(
                cooked.positions,
                cooked.elements[TETS].astype(np.int64),
                surface[vertex_points],
                uvs,
                triangles,
            )
    else:
        material = _material(RodMaterial, spec.get("material", {}))
        if "line" in spec:
            line = spec["line"]
            t = np.linspace(0.0, 1.0, int(line["segments"]) + 1)[:, None]
            points = (1.0 - t) * np.asarray(
                line["from"], dtype=np.float64
            ) + t * np.asarray(line["to"], dtype=np.float64)
        else:
            points = np.asarray(spec["polyline"], dtype=np.float64)
        builder.add_rod(points, material, pinned=_pinned(points, pins))
        cooked = builder.build()
        strands = np.array([0, points.shape[0]])
        render = tube_render(cooked.positions, strands, float(spec["radius"]))
    return SourcedDeformable(name, kind, cooked, options, render, strands)


def manifests(root: Path) -> list[Path]:
    """Every manifest under `root`, by name."""
    return sorted(Path(root).rglob(f"*{MANIFEST_SUFFIX}"))
