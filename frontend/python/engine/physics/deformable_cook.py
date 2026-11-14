"""Cooking deformables on the host (architecture.md 9): meshes and materials into particle and element records, a
vertex coloring and each vertex's elements, for the block descent solve (`vbd.py`).

A `DeformableBuilder` gathers cloth, solids, rods and springs over one particle numbering; `build` cooks them into a
`CookedDeformables` of numpy arrays in f64.
"""

from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .elements import (
    HINGE_ANGLE,
    HINGE_DAMPING,
    HINGE_FIELDS,
    HINGE_STIFFNESS,
    ROD_DAMPING,
    ROD_FIELDS,
    ROD_STIFFNESS,
    ROD_TURN,
    SPRING_DAMPING,
    SPRING_FIELDS,
    SPRING_REST,
    SPRING_STIFFNESS,
    TET_DAMPING,
    TET_FIELDS,
    TET_INVERSE,
    TET_LAMBDA,
    TET_MU,
    TET_VOLUME,
    TRI_AREA,
    TRI_DAMPING,
    TRI_INVERSE,
    TRI_LAMBDA,
    TRI_MU,
    TRIANGLE_FIELDS,
)

# Element kinds, in the order of `CookedDeformables.kinds`.
SPRINGS = "springs"
TRIANGLES = "triangles"
HINGES = "hinges"
TETS = "tets"
RODS = "rods"
KINDS = (SPRINGS, TRIANGLES, HINGES, TETS, RODS)
CORNERS = {SPRINGS: 2, TRIANGLES: 3, HINGES: 4, TETS: 4, RODS: 3}
FIELDS = {
    SPRINGS: SPRING_FIELDS,
    TRIANGLES: TRIANGLE_FIELDS,
    HINGES: HINGE_FIELDS,
    TETS: TET_FIELDS,
    RODS: ROD_FIELDS,
}


@dataclass(frozen=True)
class ClothMaterial:
    """A membrane of `stretch` (Young's modulus times thickness, N/m) and Poisson ratio `poisson` in plane stress,
    `bending` stiffness (N m) over its interior edges, and areal `density` (kg/m^2). `damping` is a Rayleigh
    stiffness time `kd` (s): each element's force gains `-(kd / h)` times its gradient's change over the substep."""

    density: float = 0.2
    stretch: float = 1.0e3
    poisson: float = 0.3
    bending: float = 1.0e-5
    damping: float = 0.0


@dataclass(frozen=True)
class SolidMaterial:
    """A stable Neo-Hookean solid of Young's modulus `young` (Pa) and Poisson ratio `poisson`, `density` in kg/m^3,
    `damping` as for cloth."""

    density: float = 1.0e3
    young: float = 1.0e5
    poisson: float = 0.3
    damping: float = 0.0


@dataclass(frozen=True)
class SpringMaterial:
    stiffness: float = 1.0e3
    damping: float = 0.0


@dataclass(frozen=True)
class RodMaterial:
    """A cable of axial stiffness `stretch` (Young's modulus times cross-section, N), bending stiffness `bending`
    (Young's modulus times the section's second moment, N m^2), linear `density` (kg/m), `damping` as for cloth. It
    has no twist, so it carries no torsion."""

    density: float = 0.05
    stretch: float = 1.0e3
    bending: float = 1.0e-3
    damping: float = 0.0


@dataclass
class CookedDeformables:
    """Every array the solve reads, in f64 and i32. `adjacency[kind]` is a CSR over particles: vertex i's elements
    of that kind are `entries[offsets[i]:offsets[i + 1]]`, each row (element, corner). `color_vertices` lists the
    particles color by color, color c at `color_offsets[c]:color_offsets[c + 1]`. `segments` are the rods' segments,
    which collide as edges."""

    positions: np.ndarray
    inverse_mass: np.ndarray
    pinned: np.ndarray
    elements: dict[str, np.ndarray]
    records: dict[str, np.ndarray]
    adjacency: dict[str, tuple[np.ndarray, np.ndarray]]
    colors: np.ndarray
    color_vertices: np.ndarray
    color_offsets: np.ndarray
    segments: np.ndarray

    @property
    def particles(self) -> int:
        return int(self.positions.shape[0])

    def validate(self) -> None:
        """Checks that the coloring is proper over every element and that the adjacency lists each element's corners
        exactly once, at its own vertices."""
        n = self.particles
        if self.segments.size and (
            self.segments.min() < 0 or self.segments.max() >= n
        ):
            raise AssertionError("rod segments name particles outside the pool")
        if (
            self.inverse_mass.shape != (n,)
            or self.pinned.shape != (n,)
            or self.colors.shape != (n,)
        ):
            raise AssertionError("particle columns differ in length")
        for kind in KINDS:
            vertices = self.elements[kind]
            if vertices.size and (vertices.min() < 0 or vertices.max() >= n):
                raise AssertionError(f"{kind} name particles outside the pool")
            if vertices.size:
                colors = np.sort(self.colors[vertices], axis=1)
                if np.any(colors[:, 1:] == colors[:, :-1]):
                    raise AssertionError(
                        f"two vertices of one of the {kind} share a color"
                    )
            offsets, entries = self.adjacency[kind]
            if (
                offsets.shape != (n + 1,)
                or offsets[0] != 0
                or np.any(np.diff(offsets) < 0)
            ):
                raise AssertionError(
                    f"{kind} adjacency offsets are not a CSR over the particles"
                )
            if entries.shape != (vertices.size, 2):
                raise AssertionError(
                    f"{kind} adjacency does not list every corner once"
                )
            owner = np.repeat(np.arange(n), np.diff(offsets))
            if entries.size and np.any(
                vertices[entries[:, 0], entries[:, 1]] != owner
            ):
                raise AssertionError(
                    f"a {kind} adjacency entry names a corner at another vertex"
                )
            corners = np.sort(entries[:, 0] * CORNERS[kind] + entries[:, 1])
            if not np.array_equal(corners, np.arange(vertices.size)):
                raise AssertionError(
                    f"{kind} adjacency misses or repeats a corner"
                )
        if not np.array_equal(np.sort(self.color_vertices), np.arange(n)):
            raise AssertionError(
                "the color lists are not a permutation of the particles"
            )
        if not np.array_equal(
            np.diff(self.color_offsets),
            np.bincount(self.colors, minlength=self.color_count),
        ):
            raise AssertionError("the color ranges do not match the colors")
        if np.any(
            self.colors[self.color_vertices]
            != np.repeat(
                np.arange(self.color_count), np.diff(self.color_offsets)
            )
        ):
            raise AssertionError(
                "a color range holds a vertex of another color"
            )

    @property
    def color_count(self) -> int:
        return int(self.color_offsets.size - 1)


@dataclass
class DeformableBuilder:
    positions: list[np.ndarray] = field(default_factory=list)
    masses: list[np.ndarray] = field(default_factory=list)
    pinned: list[np.ndarray] = field(default_factory=list)
    elements: dict[str, list[np.ndarray]] = field(
        default_factory=lambda: {kind: [] for kind in KINDS}
    )
    records: dict[str, list[np.ndarray]] = field(
        default_factory=lambda: {kind: [] for kind in KINDS}
    )
    segments: list[np.ndarray] = field(default_factory=list)
    count: int = 0

    def _add_particles(self, positions, pinned) -> int:
        positions = np.asarray(positions, dtype=np.float64).reshape(-1, 3)
        first = self.count
        flags = np.zeros(positions.shape[0], dtype=np.int32)
        if pinned is not None:
            flags[np.asarray(pinned, dtype=np.int64)] = 1
        self.positions.append(positions)
        self.masses.append(np.zeros(positions.shape[0]))
        self.pinned.append(flags)
        self.count += positions.shape[0]
        return first

    def add_particles(self, positions, masses, pinned=None) -> int:
        """Free particles of the given masses; returns the first one's index."""
        first = self._add_particles(positions, pinned)
        self.masses[-1] += np.broadcast_to(
            np.asarray(masses, dtype=np.float64), self.masses[-1].shape
        )
        return first

    def add_cloth(
        self,
        positions,
        triangles,
        material: ClothMaterial,
        pinned=None,
        rest=None,
    ) -> int:
        """A triangle mesh of consistent winding; its rest shape is `rest` (default `positions`). Interior edges get
        hinges. Returns the first vertex's index."""
        first = self._add_particles(positions, pinned)
        rest = (
            self.positions[-1]
            if rest is None
            else np.asarray(rest, dtype=np.float64).reshape(-1, 3)
        )
        triangles = np.asarray(triangles, dtype=np.int64).reshape(-1, 3)
        records, areas = triangle_records(rest, triangles, material)
        np.add.at(
            self.masses[-1],
            triangles,
            (material.density * areas / 3.0)[:, None],
        )
        hinges, faces = interior_hinges(triangles)
        self.elements[TRIANGLES].append(triangles + first)
        self.records[TRIANGLES].append(records)
        self.elements[HINGES].append(hinges + first)
        self.records[HINGES].append(
            hinge_records(rest, hinges, faces, areas, material)
        )
        return first

    def add_solid(
        self, positions, tets, material: SolidMaterial, pinned=None
    ) -> int:
        """A tet mesh at rest at `positions`; tets of negative orientation are flipped. Returns the first vertex."""
        first = self._add_particles(positions, pinned)
        rest = self.positions[-1]
        tets = np.asarray(tets, dtype=np.int64).reshape(-1, 4).copy()
        tets, records, volumes = tet_records(rest, tets, material)
        np.add.at(
            self.masses[-1], tets, (material.density * volumes / 4.0)[:, None]
        )
        self.elements[TETS].append(tets + first)
        self.records[TETS].append(records)
        return first

    def add_springs(self, pairs, material: SpringMaterial, rest=None) -> None:
        """Springs between existing particles, at their current length unless `rest` is given."""
        pairs = np.asarray(pairs, dtype=np.int64).reshape(-1, 2)
        positions = np.concatenate(self.positions)
        lengths = np.linalg.norm(
            positions[pairs[:, 0]] - positions[pairs[:, 1]], axis=1
        )
        records = np.zeros((pairs.shape[0], SPRING_FIELDS))
        records[:, SPRING_REST] = lengths if rest is None else rest
        records[:, SPRING_STIFFNESS] = material.stiffness
        records[:, SPRING_DAMPING] = material.damping
        self.elements[SPRINGS].append(pairs)
        self.records[SPRINGS].append(records)

    def add_rod(self, positions, material: RodMaterial, pinned=None) -> int:
        """A cable along the polyline `positions`, at rest in that shape: a spring of stiffness `EA / l` per segment
        and a bend per interior vertex. Returns the first vertex's index."""
        first = self._add_particles(positions, pinned)
        rest = self.positions[-1]
        if rest.shape[0] < 2:
            raise ValueError("a rod has at least two vertices")
        lengths = np.linalg.norm(np.diff(rest, axis=0), axis=1)
        if np.any(lengths <= 0.0):
            raise ValueError("a rod segment has zero length")
        segments = np.stack(
            [np.arange(rest.shape[0] - 1), np.arange(1, rest.shape[0])], axis=1
        )
        springs = np.zeros((segments.shape[0], SPRING_FIELDS))
        springs[:, SPRING_REST] = lengths
        springs[:, SPRING_STIFFNESS] = material.stretch / lengths
        springs[:, SPRING_DAMPING] = material.damping
        np.add.at(
            self.masses[-1],
            segments,
            (material.density * lengths / 2.0)[:, None],
        )
        self.elements[SPRINGS].append(segments + first)
        self.records[SPRINGS].append(springs)
        self.elements[RODS].append(
            np.stack(
                [segments[:-1, 0], segments[:-1, 1], segments[1:, 1]], axis=1
            )
            + first
        )
        self.records[RODS].append(rod_records(rest, lengths, material))
        self.segments.append(segments + first)
        return first

    def build(self) -> CookedDeformables:
        positions = np.concatenate(self.positions)
        masses = np.concatenate(self.masses)
        pinned = np.concatenate(self.pinned)
        inverse_mass = np.divide(
            1.0, masses, out=np.zeros_like(masses), where=masses > 0.0
        )
        elements = {
            kind: (
                np.concatenate(self.elements[kind])
                if self.elements[kind]
                else np.zeros((0, CORNERS[kind]))
            )
            .astype(np.int32)
            .reshape(-1, CORNERS[kind])
            for kind in KINDS
        }
        records = {
            kind: (
                np.concatenate(self.records[kind])
                if self.records[kind]
                else np.zeros((0, FIELDS[kind]))
            )
            for kind in KINDS
        }
        n = positions.shape[0]
        adjacency = {
            kind: vertex_adjacency(elements[kind], n) for kind in KINDS
        }
        colors = color_vertices(elements, n)
        order = np.argsort(colors, kind="stable").astype(np.int32)
        offsets = np.concatenate([[0], np.cumsum(np.bincount(colors))]).astype(
            np.int32
        )
        segments = (
            np.concatenate(self.segments) if self.segments else np.zeros((0, 2))
        ).astype(np.int32)
        cooked = CookedDeformables(
            positions,
            inverse_mass,
            pinned,
            elements,
            records,
            adjacency,
            colors,
            order,
            offsets,
            segments,
        )
        cooked.validate()
        return cooked


def lame(young: float, poisson: float) -> tuple[float, float]:
    return young / (2.0 * (1.0 + poisson)), young * poisson / (
        (1.0 + poisson) * (1.0 - 2.0 * poisson)
    )


def triangle_records(
    rest: np.ndarray, triangles: np.ndarray, material: ClothMaterial
):
    """Each triangle's rest matrix in its own frame (x along edge 0-1, y in the plane), inverted, and its area."""
    x0, x1, x2 = (rest[triangles[:, k]] for k in range(3))
    e1 = x1 - x0
    e2 = x2 - x0
    length = np.linalg.norm(e1, axis=1)
    normal = np.cross(e1, e2)
    double_area = np.linalg.norm(normal, axis=1)
    if np.any(length <= 0.0) or np.any(double_area <= 1e-12 * length**2):
        raise ValueError("a cloth triangle is degenerate at rest")
    ex = e1 / length[:, None]
    ey = np.cross(normal / double_area[:, None], ex)
    rest_matrix = np.zeros((triangles.shape[0], 2, 2))
    rest_matrix[:, 0, 0] = length
    rest_matrix[:, 0, 1] = np.einsum("ij,ij->i", e2, ex)
    rest_matrix[:, 1, 1] = np.einsum("ij,ij->i", e2, ey)
    records = np.zeros((triangles.shape[0], TRIANGLE_FIELDS))
    records[:, TRI_INVERSE : TRI_INVERSE + 4] = np.linalg.inv(
        rest_matrix
    ).reshape(-1, 4)
    areas = 0.5 * double_area
    records[:, TRI_AREA] = areas
    # Plane stress: mu = E t / (2 (1 + nu)), lambda = E t nu / (1 - nu^2).
    records[:, TRI_MU] = material.stretch / (2.0 * (1.0 + material.poisson))
    records[:, TRI_LAMBDA] = (
        material.stretch * material.poisson / (1.0 - material.poisson**2)
    )
    records[:, TRI_DAMPING] = material.damping
    return records, areas


def interior_hinges(triangles: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(x0, x1, x2, x3) per edge shared by two triangles, where face 0 (x0, x1, x2) winds the edge from x0 to x1 and
    x3 is the other face's opposite vertex, and the two faces' triangle indices. Raises on edges of more than two
    faces or of faces winding it the same way."""
    starts = triangles.reshape(-1)
    ends = triangles[:, [1, 2, 0]].reshape(-1)
    opposite = triangles[:, [2, 0, 1]].reshape(-1)
    low = np.minimum(starts, ends)
    high = np.maximum(starts, ends)
    keys = low.astype(np.int64) * (int(triangles.max(initial=0)) + 1) + high
    order = np.argsort(keys, kind="stable")
    _, first, counts = np.unique(
        keys[order], return_index=True, return_counts=True
    )
    if np.any(counts > 2):
        raise ValueError("a cloth edge is shared by more than two triangles")
    pairs = first[counts == 2]
    a = order[pairs]
    b = order[pairs + 1]
    if np.any(starts[a] == starts[b]):
        raise ValueError(
            "two cloth triangles sharing an edge wind it the same way"
        )
    forward = starts[a] < ends[a]
    face0 = np.where(forward, a, b)
    face1 = np.where(forward, b, a)
    hinges = np.stack(
        [starts[face0], ends[face0], opposite[face0], opposite[face1]], axis=1
    )
    return hinges, np.stack([face0 // 3, face1 // 3], axis=1)


def dihedral_angles(positions: np.ndarray, hinges: np.ndarray) -> np.ndarray:
    """The signed angles of `elements.dihedral`."""
    x0, x1, x2, x3 = (positions[hinges[:, k]] for k in range(4))
    e = x1 - x0
    m0 = np.cross(e, x2 - x0)
    m1 = np.cross(x3 - x0, e)
    n0 = m0 / np.linalg.norm(m0, axis=1, keepdims=True)
    n1 = m1 / np.linalg.norm(m1, axis=1, keepdims=True)
    unit = e / np.linalg.norm(e, axis=1, keepdims=True)
    return np.arctan2(
        np.einsum("ij,ij->i", np.cross(n0, n1), unit),
        np.einsum("ij,ij->i", n0, n1),
    )


def hinge_records(
    rest, hinges, faces, areas, material: ClothMaterial
) -> np.ndarray:
    records = np.zeros((hinges.shape[0], HINGE_FIELDS))
    if not hinges.size:
        return records
    edge = np.linalg.norm(rest[hinges[:, 1]] - rest[hinges[:, 0]], axis=1)
    records[:, HINGE_ANGLE] = dihedral_angles(rest, hinges)
    records[:, HINGE_STIFFNESS] = (
        material.bending * 3.0 * edge**2 / areas[faces].sum(axis=1)
    )
    records[:, HINGE_DAMPING] = material.damping
    return records


def rod_records(
    rest: np.ndarray, lengths: np.ndarray, material: RodMaterial
) -> np.ndarray:
    """Per interior vertex of the polyline `rest` its rest turn and `EI / (l0 + l1)`."""
    records = np.zeros((max(rest.shape[0] - 2, 0), ROD_FIELDS))
    if not records.size:
        return records
    tangents = np.diff(rest, axis=0) / lengths[:, None]
    turns = np.linalg.norm(tangents[1:] - tangents[:-1], axis=1)
    # A straight rest must be exactly 0 to take the energy that stays smooth through straight.
    records[:, ROD_TURN] = np.where(turns > 1e-9, turns, 0.0)
    records[:, ROD_STIFFNESS] = material.bending / (lengths[:-1] + lengths[1:])
    records[:, ROD_DAMPING] = material.damping
    return records


def tet_records(rest: np.ndarray, tets: np.ndarray, material: SolidMaterial):
    x0 = rest[tets[:, 0]]
    columns = np.stack([rest[tets[:, k]] - x0 for k in (1, 2, 3)], axis=2)
    determinant = np.linalg.det(columns)
    flipped = determinant < 0.0
    tets[flipped, 2], tets[flipped, 3] = (
        tets[flipped, 3].copy(),
        tets[flipped, 2].copy(),
    )
    columns[flipped, :, 1], columns[flipped, :, 2] = (
        columns[flipped, :, 2].copy(),
        columns[flipped, :, 1].copy(),
    )
    volumes = np.abs(determinant) / 6.0
    scale = np.max(np.linalg.norm(columns, axis=1), axis=1)
    if np.any(volumes <= 1e-12 * scale**3):
        raise ValueError("a tet is degenerate at rest")
    mu, lam = lame(material.young, material.poisson)
    records = np.zeros((tets.shape[0], TET_FIELDS))
    records[:, TET_INVERSE : TET_INVERSE + 9] = np.linalg.inv(columns).reshape(
        -1, 9
    )
    records[:, TET_VOLUME] = volumes
    records[:, TET_MU] = mu
    # Smith et al.'s lambda that matches linear elasticity at rest for the energy without its log term.
    records[:, TET_LAMBDA] = lam + mu
    records[:, TET_DAMPING] = material.damping
    return tets, records, volumes


def vertex_adjacency(
    elements: np.ndarray, particles: int
) -> tuple[np.ndarray, np.ndarray]:
    """Each vertex's (element, corner) entries, in element order, as a CSR."""
    corners = elements.shape[1]
    vertices = elements.reshape(-1).astype(np.int64)
    order = np.argsort(vertices, kind="stable")
    entries = np.stack([order // corners, order % corners], axis=1).astype(
        np.int32
    )
    offsets = np.concatenate(
        [[0], np.cumsum(np.bincount(vertices, minlength=particles))]
    ).astype(np.int32)
    return offsets, entries.reshape(-1, 2)


def color_vertices(
    elements: dict[str, np.ndarray], particles: int
) -> np.ndarray:
    """A greedy coloring of the graph joining every two vertices of one element, largest degree first (Welsh and
    Powell 1967), so a color's vertices share no element and their block descent steps are independent."""
    rows = []
    columns = []
    for vertices in elements.values():
        corners = vertices.shape[1]
        for a in range(corners):
            for b in range(corners):
                if a != b:
                    rows.append(vertices[:, a])
                    columns.append(vertices[:, b])
    if rows:
        rows = np.concatenate(rows)
        columns = np.concatenate(columns)
    else:
        rows = columns = np.zeros(0, dtype=np.int64)
    edges = np.unique(rows.astype(np.int64) * particles + columns)
    neighbors_of = edges % particles
    offsets = np.concatenate(
        [[0], np.cumsum(np.bincount(edges // particles, minlength=particles))]
    )
    degree = np.diff(offsets)
    colors = np.full(particles, -1, dtype=np.int32)
    for vertex in np.argsort(-degree, kind="stable"):
        neighbors = neighbors_of[offsets[vertex] : offsets[vertex + 1]]
        taken = colors[neighbors]
        used = np.zeros(degree[vertex] + 1, dtype=bool)
        used[taken[(taken >= 0) & (taken <= degree[vertex])]] = True
        colors[vertex] = int(np.argmin(used))
    return colors


def grid_cloth(
    size: tuple[float, float], cells: tuple[int, int], origin=(0.0, 0.0, 0.0)
):
    """A rectangular sheet in the xy plane at `origin`, `cells` quads each split along alternating diagonals,
    counterclockwise seen from +z. Vertex (i, j) is `j * (cells[0] + 1) + i`."""
    nx, ny = cells
    xs = np.linspace(0.0, size[0], nx + 1)
    ys = np.linspace(0.0, size[1], ny + 1)
    gx, gy = np.meshgrid(xs, ys)
    positions = np.stack(
        [gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1
    ) + np.asarray(origin)
    i, j = np.meshgrid(np.arange(nx), np.arange(ny))
    a = (j * (nx + 1) + i).ravel()
    b = a + 1
    c = a + nx + 1
    d = c + 1
    flip = ((i + j) % 2 == 0).ravel()
    first = np.where(
        flip[:, None], np.stack([a, b, d], axis=1), np.stack([a, b, c], axis=1)
    )
    second = np.where(
        flip[:, None], np.stack([a, d, c], axis=1), np.stack([b, d, c], axis=1)
    )
    return positions, np.concatenate([first, second])


def grid_solid(
    size: tuple[float, float, float],
    cells: tuple[int, int, int],
    origin=(0.0, 0.0, 0.0),
):
    """A box of `cells` cubes, each split into six tets around its main diagonal (Kuhn), so neighbors' faces match.
    Vertex (i, j, k) is `(k * (ny + 1) + j) * (nx + 1) + i`."""
    nx, ny, nz = cells
    axes = [
        np.linspace(0.0, s, n + 1) for s, n in zip(size, cells, strict=True)
    ]
    gz, gy, gx = np.meshgrid(axes[2], axes[1], axes[0], indexing="ij")
    positions = np.stack(
        [gx.ravel(), gy.ravel(), gz.ravel()], axis=1
    ) + np.asarray(origin)

    def index(i, j, k):
        return (k * (ny + 1) + j) * (nx + 1) + i

    k, j, i = np.meshgrid(
        np.arange(nz), np.arange(ny), np.arange(nx), indexing="ij"
    )
    i, j, k = i.ravel(), j.ravel(), k.ravel()
    corners = [
        index(i + (c & 1), j + ((c >> 1) & 1), k + ((c >> 2) & 1))
        for c in range(8)
    ]
    # Each Kuhn tet walks from corner 0 to corner 7 adding one axis at a time.
    paths = [(1, 2, 4), (1, 4, 2), (2, 1, 4), (2, 4, 1), (4, 1, 2), (4, 2, 1)]
    tets = []
    for path in paths:
        walk = [0]
        for step in path:
            walk.append(walk[-1] | step)
        tets.append(np.stack([corners[c] for c in walk], axis=1))
    return positions, np.concatenate(tets)
