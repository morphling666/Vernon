"""Offset Geometric Contact (Chen et al., SIGGRAPH 2025) of deformables against kinematic colliders and the ground
(architecture.md 7.2).

Contact starts where a vertex meets a face or an edge meets an edge, so three pairs cover it: a deformable vertex
against a collider face, edge or vertex; a deformable surface face against a collider vertex; a deformable surface
edge against a collider edge. Once per substep each deformable vertex, surface face and surface edge lists the
collider features within the contact radius's reach at the substep's start positions and its distance to the nearest
collider feature of its pair within the query radius. A vertex's displacement bound is a share of the least of its
own and its faces' and edges' distances. The solve keeps every vertex within its bound of its start, so a primitive
closes its distance to a feature by at most `BOUND_SHARE` of it and enters the contact radius only of a feature
within the reach `r / (1 - BOUND_SHARE)`, which it listed; a listed feature's offset energy goes to infinity at
distance 0, so the primitive does not reach it either.

A collider is a triangle mesh, outward wound, posed per substep. A point near a mesh lies in the Voronoi region of
one feature per nearby sheet of surface (a face's interior, an edge or a vertex), and lists that feature once: a face
from its triangle, an edge from the lower of its two triangles and a vertex from its lowest triangle, each only if
the point is in that feature's region. A surface face or edge queries with its point closest to the collider
feature, and lists a pair only where that point is inside the face or edge, since otherwise one of its vertices' or
edges' pairs holds the contact.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Annotated, Sequence

import numpy as np
import vernon_dsl as vd

from .broadphase import build_static_tree, triangle_boxes, validate_static_tree
from .elements import moved_corner, outer, scaled_identity
from .particles import (
    EMPTY,
    SET_CONTACT_QUERY,
    SET_CONTACT_RADIUS,
    SET_CONTACT_STIFFNESS,
    SET_FRICTION,
    SET_FRICTION_SPEED,
    SET_STEP,
    WORLD_CONTACT,
    WORLD_FIELDS,
    WORLD_PLANE_NORMAL,
    WORLD_PLANE_OFFSET,
    ParticleState,
)
from .spatial import BODY_DOFS, REAL, axis_angle_matrix, symmetric_inverse

CONTACT_LANES = 64

# A contact record: its feature kind, two points (a face's closest point and outward normal, an edge's ends, or a
# vertex and zero) where the collider is at the substep's end, the collider's mean velocity over the substep at
# the contact, and the collider's index (-1 for the ground and for self records).
FEATURE_FACE = 0
FEATURE_EDGE = 1
FEATURE_POINT = 2
CONTACT_KIND = 0
CONTACT_A = 1
CONTACT_B = 4
CONTACT_VELOCITY = 7
CONTACT_COLLIDER = 10
CONTACT_FIELDS = 11
VERTEX_CONTACTS = 8
# An attachment's record in its vertex's row, after the self kinds (`self_contact.py`): its target where the
# collider is at the substep's end, and its stiffness in B's first field.
ATTACHMENT = 8
# An attachment row: its vertex, its collider (-1 for none), its point in the collider's frame and its stiffness.
ATTACH_VERTEX = 0
ATTACH_COLLIDER = 1
ATTACH_POINT = 2
ATTACH_STIFFNESS = 5
ATTACH_FIELDS = 6
# The contact table has a row per primitive: the vertices, then the surface faces, then the surface edges. Per row:
# its distance to the nearest collider feature of its pair, which a vertex's row then replaces by its displacement
# bound; its contact count; the collider of that nearest feature, -1 for the ground or none (the carrier); in a
# vertex's row, the carrier's displacement over the substep at the vertex's start, which centers the bound; and its
# distance to the nearest deformable primitive of its pair (`self_contact.py`).
BOUND = 0
BOUND_CONTACTS = 1
BOUND_CARRIER = 2
BOUND_SHIFT = 3
BOUND_SELF = 6
BOUND_FIELDS = 7

# A vertex moves at most this share of its distance to the nearest surface per substep, relative to its carrier.
# Below 1/2, two primitives that both move by their bounds cannot close the gap between them.
BOUND_SHARE = 0.4
# The bound of a vertex when nothing collides; its square stays finite in f32.
UNBOUNDED = 1.0e15
# The barrier's energy at or below zero distance, which the line search rejects.
BLOCKED = 1.0e30

# A collider's motion: the rotation row-major, the position, the linear velocity of its origin and the angular
# velocity, in world axes.
POSE_ROTATION = 0
POSE_POSITION = 9
POSE_LINEAR = 12
POSE_ANGULAR = 15
POSE_FIELDS = 18
# A collider's row on the device: its rotation and position at the substep's start, then at its end.
SPAN_START = 0
SPAN_END = 12
SPAN_FIELDS = 24

# A collider triangle row: its corners, whether it lists each of its edges `(k, k + 1)`, and each of its corners.
TRI_CORNERS = 0
TRI_EDGE_OWNED = 3
TRI_VERTEX_OWNED = 6
TRI_FIELDS = 9

REACTION_LANES = 64
REACTION_LEVELS = 6
assert REACTION_LANES == 1 << REACTION_LEVELS
# A responding body's row (`vbd.take_body_steps`), shared by the families that take colliders' reactions: its inverse
# mass and its inverse rotational inertia in world axes (xx, yy, zz, xy, xz, yz), its center of mass and that
# center's velocity along its colliders' given motion, both where the substep starts, then the change of its angular
# and its center's velocity the deformables made so far.
BODY_INVERSE_MASS = 0
BODY_INVERSE_INERTIA = 1
BODY_CENTER = 7
BODY_LINEAR = 10
BODY_TURNED = 13
BODY_PUSHED = 16
BODY_FIELDS = 19


@dataclass(frozen=True)
class Attachment:
    """The deformable vertex `vertex` held at `point` in collider `collider`'s frame by a spring of `stiffness`
    (N/m). A vertex has at most one attachment."""

    vertex: int
    collider: int
    point: tuple[float, float, float]
    stiffness: float = 1.0e4


def attachment_row(attachment: Attachment | None) -> np.ndarray:
    row = np.zeros(ATTACH_FIELDS)
    row[ATTACH_COLLIDER] = -1.0
    if attachment is not None:
        row[ATTACH_VERTEX] = attachment.vertex
        row[ATTACH_COLLIDER] = attachment.collider
        row[ATTACH_POINT : ATTACH_POINT + 3] = attachment.point
        row[ATTACH_STIFFNESS] = attachment.stiffness
    return row


@dataclass(frozen=True)
class ColliderMesh:
    """A collider's vertices in its own frame and its outward-wound triangles; every edge joins at most 2."""

    vertices: np.ndarray
    triangles: np.ndarray


def convex_collider(points) -> ColliderMesh:
    """The convex hull of `points`, outward wound."""
    # The Program cooker imports this module without scipy; only the host cooks colliders.
    from scipy.spatial import ConvexHull

    points = np.asarray(points, dtype=np.float64)
    hull = ConvexHull(points)
    used = np.unique(hull.simplices)
    remap = np.full(points.shape[0], -1, dtype=np.int64)
    remap[used] = np.arange(used.size)
    return _outward(points[used], remap[hull.simplices])


def _outward(vertices: np.ndarray, triangles: np.ndarray) -> ColliderMesh:
    """A convex mesh with its triangles wound outward."""
    corners = vertices[triangles]
    normals = np.cross(
        corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]
    )
    inward = (
        np.einsum("ij,ij->i", normals, corners[:, 0] - vertices.mean(axis=0))
        < 0.0
    )
    triangles[inward] = triangles[inward][:, [0, 2, 1]]
    return ColliderMesh(vertices, triangles)


def box_collider(half_extents) -> ColliderMesh:
    """A box's 8 corners and 12 triangles, two per face; it needs no hull, so the Program cooker writes it."""
    half = np.asarray(half_extents, dtype=np.float64)
    signs = np.array(
        [
            [x, y, z]
            for x in (-1.0, 1.0)
            for y in (-1.0, 1.0)
            for z in (-1.0, 1.0)
        ]
    )
    # Corner (x, y, z) is row 4 [x > 0] + 2 [y > 0] + [z > 0]; each face's corners run around it.
    bit = np.array([4, 2, 1])
    around = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
    quads = []
    for axis in range(3):
        others = [k for k in range(3) if k != axis]
        for side in (0, 1):
            quads.append(side * bit[axis] + around @ bit[others])
    quads = np.array(quads)
    triangles = np.concatenate([quads[:, [0, 1, 2]], quads[:, [0, 2, 3]]])
    return _outward(signs * half, triangles)


def sphere_collider(radius: float, count: int = 200) -> ColliderMesh:
    """A hull of `count` Fibonacci points on the sphere; its faces lie inside the sphere by up to about
    `2 radius / count`."""
    k = np.arange(count) + 0.5
    z = 1.0 - 2.0 * k / count
    angle = np.pi * (1.0 + np.sqrt(5.0)) * k
    r = np.sqrt(1.0 - z * z)
    return convex_collider(
        radius * np.stack([r * np.cos(angle), r * np.sin(angle), z], axis=1)
    )


@dataclass(frozen=True)
class CookedColliders:
    """Every collider's mesh in its own frame, concatenated, and the tables the detection reads.

    `sides[t, k]` is, for triangle t's edge k, the unit direction in the other triangle's plane across the edge into
    that triangle (zero on a border). A vertex's mesh neighbors are `neighbors[neighbor_offsets[v]:
    neighbor_offsets[v + 1]]`. `bounds`, `links` and `roots` are one tree per collider over its triangles, as
    `StaticTree` holds them with a triangle's row as its leaf."""

    vertices: np.ndarray
    triangles: np.ndarray
    sides: np.ndarray
    neighbor_offsets: np.ndarray
    neighbors: np.ndarray
    bounds: np.ndarray
    links: np.ndarray
    roots: np.ndarray

    @property
    def count(self) -> int:
        return self.roots.shape[0]

    def validate(self) -> None:
        """Every edge and every vertex is listed by exactly one triangle, the lowest touching it; sides are unit,
        across their edges and into the other triangle; the neighbors are the vertices sharing an edge; the trees
        hold every triangle once."""
        corners = self.triangles[:, TRI_CORNERS : TRI_CORNERS + 3]
        t = corners.shape[0]
        ends = np.stack(
            [corners, np.roll(corners, -1, axis=1)], axis=2
        ).reshape(-1, 2)
        keys = np.sort(ends, axis=1)
        owners = np.repeat(np.arange(t), 3)
        owned = (
            self.triangles[:, TRI_EDGE_OWNED : TRI_EDGE_OWNED + 3].reshape(-1)
            != 0
        )
        _, edge, multiplicity = np.unique(
            keys, axis=0, return_inverse=True, return_counts=True
        )
        edge = edge.reshape(-1)
        if np.any(multiplicity > 2):
            raise AssertionError("an edge joins more than two triangles")
        if not np.array_equal(
            np.bincount(edge[owned], minlength=multiplicity.size),
            np.ones(multiplicity.size),
        ):
            raise AssertionError("an edge is not listed exactly once")
        lowest = np.full(multiplicity.size, t)
        np.minimum.at(lowest, edge, owners)
        if not np.array_equal(lowest[edge[owned]], owners[owned]):
            raise AssertionError(
                "an edge is listed by a triangle other than its lowest"
            )
        vertex_owned = (
            self.triangles[:, TRI_VERTEX_OWNED : TRI_VERTEX_OWNED + 3].reshape(
                -1
            )
            != 0
        )
        flat = corners.reshape(-1)
        v = self.vertices.shape[0]
        if not np.array_equal(
            np.bincount(flat[vertex_owned], minlength=v),
            (np.bincount(flat, minlength=v) > 0),
        ):
            raise AssertionError("a vertex is not listed exactly once")
        first = np.full(v, t)
        np.minimum.at(first, flat, owners)
        if not np.array_equal(first[flat[vertex_owned]], owners[vertex_owned]):
            raise AssertionError(
                "a vertex is listed by a triangle other than its lowest"
            )
        sides = self.sides.reshape(-1, 3)
        x = self.vertices
        direction = x[ends[:, 1]] - x[ends[:, 0]]
        border = multiplicity[edge] == 1
        if np.any(np.abs(sides[border]).max(axis=1, initial=0.0) != 0.0):
            raise AssertionError("a border edge has a side")
        inner = ~border
        np.testing.assert_allclose(
            np.linalg.norm(sides[inner], axis=1), 1.0, atol=1e-9
        )
        np.testing.assert_allclose(
            np.einsum("ij,ij->i", sides[inner], direction[inner]),
            0.0,
            atol=1e-9,
        )
        for row in np.nonzero(inner)[0]:
            other = [s for s in np.nonzero(edge == edge[row])[0] if s != row][
                0
            ] // 3
            third = np.setdiff1d(corners[other], ends[row])[0]
            if np.dot(sides[row], x[third] - x[ends[row, 0]]) <= 0.0:
                raise AssertionError(
                    f"side {row} points away from triangle {other}"
                )
        pairs = np.unique(np.concatenate([keys, keys[:, ::-1]]), axis=0)
        expected = np.searchsorted(pairs[:, 0], np.arange(v + 1))
        if not np.array_equal(
            self.neighbor_offsets, expected
        ) or not np.array_equal(self.neighbors, pairs[:, 1]):
            raise AssertionError(
                "the neighbors are not the vertices sharing an edge"
            )
        boxes = triangle_boxes(self.vertices[corners])
        validate_static_tree(
            self.bounds, self.links, self.roots, np.arange(t), boxes
        )


def cook_colliders(meshes: Sequence[ColliderMesh]) -> CookedColliders:
    vertices, triangles, worlds = [], [], []
    base = 0
    for c, mesh in enumerate(meshes):
        vertices.append(np.asarray(mesh.vertices, dtype=np.float64))
        triangles.append(np.asarray(mesh.triangles, dtype=np.int64) + base)
        worlds.append(np.full(len(mesh.triangles), c))
        base += len(mesh.vertices)
    x = np.concatenate(vertices) if vertices else np.zeros((0, 3))
    corners = (
        np.concatenate(triangles)
        if triangles
        else np.zeros((0, 3), dtype=np.int64)
    )
    worlds = np.concatenate(worlds) if worlds else np.zeros(0, dtype=np.int64)
    t = corners.shape[0]
    ends = np.stack([corners, np.roll(corners, -1, axis=1)], axis=2).reshape(
        -1, 2
    )
    keys = np.sort(ends, axis=1)
    _, edge, multiplicity = np.unique(
        keys, axis=0, return_inverse=True, return_counts=True
    )
    edge = edge.reshape(-1)
    if np.any(multiplicity > 2):
        raise ValueError("a collider edge joins more than two triangles")
    # Sorted stably by edge, each edge's first row is its lowest triangle's.
    order = np.argsort(edge, kind="stable")
    starts = np.cumsum(multiplicity) - multiplicity
    edge_owned = np.zeros(3 * t, dtype=np.int32)
    edge_owned[order[starts]] = 1
    other = np.full(3 * t, -1, dtype=np.int64)
    paired = starts[multiplicity == 2]
    first, second = order[paired], order[paired + 1]
    other[first], other[second] = second, first
    sides = np.zeros((3 * t, 3))
    inner = np.nonzero(other >= 0)[0]
    if inner.size:
        neighbor = other[inner] // 3
        tri = x[corners[neighbor]]
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        direction = x[ends[inner, 1]] - x[ends[inner, 0]]
        side = np.cross(normal, direction)
        third = x[corners[neighbor].sum(axis=1) - ends[inner].sum(axis=1)]
        side *= np.sign(np.einsum("ij,ij->i", side, third - x[ends[inner, 0]]))[
            :, None
        ]
        sides[inner] = side / np.linalg.norm(side, axis=1, keepdims=True)
    flat = corners.reshape(-1)
    vertex_owned = np.zeros(3 * t, dtype=np.int32)
    _, first_use = np.unique(flat, return_index=True)
    vertex_owned[first_use] = 1
    pairs = (
        np.unique(np.concatenate([keys, keys[:, ::-1]]), axis=0)
        if t
        else np.zeros((0, 2), dtype=np.int64)
    )
    neighbor_offsets = np.searchsorted(pairs[:, 0], np.arange(x.shape[0] + 1))
    table = np.concatenate(
        [corners, edge_owned.reshape(t, 3), vertex_owned.reshape(t, 3)], axis=1
    ).astype(np.int32)
    bounds, links, roots = build_static_tree(
        triangle_boxes(x[corners]), np.arange(t), worlds, len(meshes)
    )
    return CookedColliders(
        vertices=x,
        triangles=table,
        sides=sides.reshape(t, 3, 3),
        neighbor_offsets=neighbor_offsets.astype(np.int32),
        neighbors=pairs[:, 1].astype(np.int32),
        bounds=bounds,
        links=links,
        roots=roots,
    )


def pose_row(
    position, orientation, linear=(0.0, 0.0, 0.0), angular=(0.0, 0.0, 0.0)
) -> np.ndarray:
    """A collider's pose row from its position, (w, x, y, z) orientation and velocities. The engine writes the row
    with the same scalar operations in the same order (`deformable_pools.cpp`), so both write the same bits."""
    w, x, y, z = (float(v) for v in orientation)
    length = np.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / length, x / length, y / length, z / length
    rotation = np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
            [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
            [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
        ]
    )
    return np.concatenate([rotation.ravel(), position, linear, angular]).astype(
        np.float64
    )


@vd.params
class ColliderRows:
    vertices: vd.TensorView[REAL, (vd.dyn, 3), vd.read]
    triangles: vd.TensorView[vd.i32, (vd.dyn, TRI_FIELDS), vd.read]
    sides: vd.TensorView[REAL, (vd.dyn, 3, 3), vd.read]
    neighbor_offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    neighbors: vd.TensorView[vd.i32, (vd.dyn,), vd.read]
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read]
    links: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read]
    roots: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write]
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read_write]
    motion: vd.TensorView[REAL, (vd.dyn, POSE_FIELDS), vd.read_write]


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def span_colliders(
    colliders: ColliderRows,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's frame at the substep's start, its pose, and at its end, moved on by its velocities, the
    rotation by Rodrigues' formula."""
    c = gid[0]
    if c < count:
        h = settings[SET_STEP]
        m = colliders.motion
        rotation = vd.Matrix(
            [
                [
                    m[c, POSE_ROTATION + 0],
                    m[c, POSE_ROTATION + 1],
                    m[c, POSE_ROTATION + 2],
                ],
                [
                    m[c, POSE_ROTATION + 3],
                    m[c, POSE_ROTATION + 4],
                    m[c, POSE_ROTATION + 5],
                ],
                [
                    m[c, POSE_ROTATION + 6],
                    m[c, POSE_ROTATION + 7],
                    m[c, POSE_ROTATION + 8],
                ],
            ]
        )
        turn = h * vd.Vector(
            [m[c, POSE_ANGULAR], m[c, POSE_ANGULAR + 1], m[c, POSE_ANGULAR + 2]]
        )
        angle = vd.sqrt(vd.dot(turn, turn))
        moved = rotation
        if angle > 0.0:
            moved = axis_angle_matrix(turn / angle, angle) @ rotation
        for k in vd.static(range(12)):
            colliders.spans[c, SPAN_START + k] = m[c, POSE_ROTATION + k]
        for row in vd.static(range(3)):
            for col in vd.static(range(3)):
                colliders.spans[c, SPAN_END + 3 * row + col] = moved[row, col]
        for k in vd.static(range(3)):
            colliders.spans[c, SPAN_END + 9 + k] = (
                m[c, POSE_POSITION + k] + h * m[c, POSE_LINEAR + k]
            )


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def advance_colliders(
    colliders: ColliderRows,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each collider's pose moved to its frame at the substep's end, where the next substep starts."""
    c = gid[0]
    if c < count:
        for k in vd.static(range(12)):
            colliders.motion[c, POSE_ROTATION + k] = colliders.spans[
                c, SPAN_END + k
            ]


@dataclass(frozen=True)
class ColliderCapacity:
    """The most colliders, collider mesh vertices and triangles, responding bodies, attachments and an
    articulation's dofs a deformable world's tables hold, mesh or continuum. The substep cooks for the capacity and
    the host fills the tables at run time (`collider_tables`): a collider slot past the live ones holds an empty
    tree, which the detection, the bounds and the reactions skip, a body slot an empty member range and an
    attachment slot no collider. A system's width is the larger of a free body's 6 dofs and `dofs`. `library` is
    the collider library's entries per world, as many again shared by every world
    (`deformable_coupling.LibraryRows`)."""

    colliders: int = 0
    vertices: int = 0
    triangles: int = 0
    bodies: int = 0
    attachments: int = 0
    dofs: int = 0
    library: int = 0

    @staticmethod
    def fitting(
        colliders: Sequence[ColliderMesh],
        bodies: Sequence[Sequence[int]] = (),
        attachments: int = 0,
        dofs: int = 0,
    ) -> "ColliderCapacity":
        return ColliderCapacity(
            len(colliders),
            sum(len(mesh.vertices) for mesh in colliders),
            sum(len(mesh.triangles) for mesh in colliders),
            len(bodies),
            attachments,
            dofs,
        )

    @property
    def width(self) -> int:
        return max(BODY_DOFS, self.dofs)

    @property
    def nodes(self) -> int:
        """Tree nodes: a collider's tree over t triangles has 2 t - 1."""
        return 2 * self.triangles

    @property
    def neighbors(self) -> int:
        """Vertex neighbor entries: each of a triangle's 3 edges gives both its ends one."""
        return 6 * self.triangles


NO_COLLIDERS = ColliderCapacity()


def collider_tables(
    colliders: Sequence[ColliderMesh],
    bodies: Sequence[Sequence[int]],
    capacity: ColliderCapacity,
) -> dict[str, np.ndarray]:
    """`ColliderRows`' mesh tables and the bodies' member CSR for `colliders`, padded to `capacity`, by field name
    (`body_offsets`, `body_members` for the bodies)."""
    used = ColliderCapacity.fitting(colliders, bodies)
    for field in ("colliders", "vertices", "triangles", "bodies"):
        if getattr(used, field) > getattr(capacity, field):
            raise ValueError(
                f"{getattr(used, field)} collider {field} exceed the capacity of {getattr(capacity, field)}"
            )
    members = np.array([m for body in bodies for m in body], dtype=np.int64)
    if np.unique(members).size != members.size or np.any(
        (members < 0) | (members >= len(colliders))
    ):
        raise ValueError(
            "each collider belongs to at most one responding body, and the colliders exist"
        )
    c = cook_colliders(colliders)

    def padded(array: np.ndarray, size: int, fill=0) -> np.ndarray:
        out = np.full((max(size, 1), *array.shape[1:]), fill, dtype=array.dtype)
        out[: array.shape[0]] = array
        return out

    v = c.vertices.shape[0]
    offsets = np.full(
        capacity.vertices + 1, c.neighbor_offsets[-1], dtype=np.int32
    )
    offsets[: v + 1] = c.neighbor_offsets
    ends = np.cumsum([len(body) for body in bodies], dtype=np.int64)
    body_offsets = np.full(capacity.bodies + 1, members.size, dtype=np.int32)
    body_offsets[1 : len(bodies) + 1] = ends
    body_offsets[0] = 0
    nodes = c.links.shape[0] if c.count else 0
    return {
        "vertices": padded(c.vertices, capacity.vertices),
        "triangles": padded(c.triangles, capacity.triangles),
        "sides": padded(c.sides, capacity.triangles),
        "neighbor_offsets": offsets,
        "neighbors": padded(c.neighbors, capacity.neighbors),
        "bounds": padded(c.bounds[:nodes], capacity.nodes),
        "links": padded(c.links[:nodes], capacity.nodes),
        "roots": padded(c.roots, capacity.colliders),
        "body_offsets": body_offsets,
        "body_members": padded(members.astype(np.int32), capacity.colliders),
    }


@vd.kernel(workgroup_size=(REACTION_LANES, 1, 1))
def clear_reactions(
    reactions: vd.TensorView[REAL, (vd.dyn, 6), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    c = gid[0]
    if c < count:
        for k in vd.static(range(6)):
            reactions[c, k] = REAL(0.0)


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def free_systems(
    bodies: vd.TensorView[REAL, (vd.dyn, BODY_FIELDS), vd.read],
    free: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    offsets: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    members: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    dofs: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write],
    mass: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    inverse: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    jacobian: vd.TensorView[REAL, (vd.dyn, 6, vd.dyn), vd.read_write],
    taken: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    moved: vd.TensorView[REAL, (vd.dyn, vd.dyn), vd.read_write],
    width: vd.i32,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each system's tables (`free_system`)."""
    y = gid[0]
    if y < count:
        free_system(
            bodies,
            free,
            offsets,
            members,
            dofs,
            mass,
            inverse,
            jacobian,
            taken,
            moved,
            width,
            y,
        )


@vd.func
def free_system(
    bodies,
    free,
    offsets,
    members,
    dofs,
    mass,
    inverse,
    jacobian,
    taken,
    moved,
    width,
    y,
):
    """System `y`'s tables from its frame's row if it is free, its world inertia about its center on the spin and
    its mass on the push; a particle (no inverse inertia) has the push alone, and a frame that holds to its motion
    (inverse mass 0) no dofs. Every system's `taken` and `moved` clear, an articulation's tables are its loader's
    (`coupling.load_articulations`)."""
    for e in range(width):
        vd.scatter(taken, (y, e), REAL(0.0))
        vd.scatter(moved, (y, e), REAL(0.0))
    if free[y] >= 0 and bodies[members[offsets[y]], BODY_INVERSE_MASS] <= 0.0:
        vd.scatter(dofs, y, 0)
    elif free[y] >= 0:
        f = members[offsets[y]]
        row = bodies[f]
        i = row[BODY_INVERSE_INERTIA : BODY_INVERSE_INERTIA + 6]
        turning = i[0] + i[1] + i[2] > 0.0
        shift = 0
        if turning:
            shift = 3
        for e in range(width):
            for a in vd.static(range(6)):
                value = REAL(0.0)
                if a < 3:
                    if turning and e == a:
                        value = REAL(1.0)
                elif e == a - 3 + shift:
                    value = REAL(1.0)
                vd.scatter(jacobian, (f, a, e), value)
        for e in range(width * (width + 1) // 2):
            vd.scatter(mass, (y, e), REAL(0.0))
            vd.scatter(inverse, (y, e), REAL(0.0))
        m = 1.0 / row[BODY_INVERSE_MASS]
        root = 1.0 / vd.sqrt(m)
        for k in vd.static(range(3)):
            diagonal = (k + shift) * (k + shift + 3) // 2
            vd.scatter(mass, (y, diagonal), m)
            vd.scatter(inverse, (y, diagonal), root)
        if turning:
            s = symmetric_inverse(i[0], i[1], i[2], i[3], i[4], i[5])
            l00 = vd.sqrt(s[0])
            l10 = s[3] / l00
            l20 = s[4] / l00
            l11 = vd.sqrt(s[1] - l10 * l10)
            l21 = (s[5] - l20 * l10) / l11
            l22 = vd.sqrt(s[2] - l20 * l20 - l21 * l21)
            a00 = 1.0 / l00
            a11 = 1.0 / l11
            a22 = 1.0 / l22
            a10 = -l10 * a00 * a11
            a21 = -l21 * a11 * a22
            a20 = -(l20 * a00 + l21 * a10) * a22
            inertia = vd.Vector([s[0], s[3], s[1], s[4], s[5], s[2]])
            factor = vd.Vector([a00, a10, a11, a20, a21, a22])
            for k in vd.static(range(6)):
                vd.scatter(mass, (y, k), inertia[k])
                vd.scatter(inverse, (y, k), factor[k])
            vd.scatter(dofs, y, 6)
        else:
            vd.scatter(dofs, y, 3)


@vd.params
class VertexContacts:
    records: vd.TensorView[
        REAL, (vd.dyn, VERTEX_CONTACTS, CONTACT_FIELDS), vd.read_write
    ]
    bounds: vd.TensorView[REAL, (vd.dyn, BOUND_FIELDS), vd.read_write]


@vd.func
def closest_on_triangle(p, a, b, c):
    """The point of triangle abc closest to `p` (Ericson, Real-Time Collision Detection 5.1.5) and its feature: 0
    the interior, 1 + k edge `(k, k + 1)`, 4 + k corner k."""
    ab = b - a
    ac = c - a
    d1 = vd.dot(ab, p - a)
    d2 = vd.dot(ac, p - a)
    d3 = vd.dot(ab, p - b)
    d4 = vd.dot(ac, p - b)
    d5 = vd.dot(ab, p - c)
    d6 = vd.dot(ac, p - c)
    vc = d1 * d4 - d3 * d2
    vb = d5 * d2 - d1 * d6
    va = d3 * d6 - d5 * d4
    q = a
    feature = 4
    if d1 <= 0.0 and d2 <= 0.0:
        q = a
        feature = 4
    elif d3 >= 0.0 and d4 <= d3:
        q = b
        feature = 5
    elif vc <= 0.0 and d1 >= 0.0 and d3 <= 0.0:
        q = a + (d1 / (d1 - d3)) * ab
        feature = 1
    elif d6 >= 0.0 and d5 <= d6:
        q = c
        feature = 6
    elif vb <= 0.0 and d2 >= 0.0 and d6 <= 0.0:
        q = a + (d2 / (d2 - d6)) * ac
        feature = 3
    elif va <= 0.0 and d4 - d3 >= 0.0 and d5 - d6 >= 0.0:
        q = b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b)
        feature = 2
    else:
        s = 1.0 / (va + vb + vc)
        q = a + (vb * s) * ab + (vc * s) * ac
        feature = 0
    return q, feature


@vd.func
def triangle_weights(q, a, b, c):
    """The barycentric weights of `q`, a point of triangle abc."""
    ab = b - a
    ac = c - a
    aq = q - a
    d00 = vd.dot(ab, ab)
    d01 = vd.dot(ab, ac)
    d11 = vd.dot(ac, ac)
    d20 = vd.dot(aq, ab)
    d21 = vd.dot(aq, ac)
    s = 1.0 / (d00 * d11 - d01 * d01)
    v = (d11 * d20 - d01 * d21) * s
    w = (d00 * d21 - d01 * d20) * s
    return vd.Vector([1.0 - v - w, v, w])


@vd.func
def closest_between_segments(p1, q1, p2, q2):
    """The parameters `(s, t)` of the closest points `p1 + s (q1 - p1)` and `p2 + t (q2 - p2)` of two segments of
    nonzero length (Ericson, Real-Time Collision Detection 5.1.9); parallel segments take `s = 0` first."""
    d1 = q1 - p1
    d2 = q2 - p2
    r = p1 - p2
    a = vd.dot(d1, d1)
    e = vd.dot(d2, d2)
    f = vd.dot(d2, r)
    c = vd.dot(d1, r)
    b = vd.dot(d1, d2)
    denominator = a * e - b * b
    s = a * 0.0
    if denominator > 1.0e-12 * a * e:
        s = vd.clamp((b * f - c * e) / denominator, 0.0, 1.0)
    t = (b * s + f) / e
    if t < 0.0:
        t = t * 0.0
        s = vd.clamp(-c / a, 0.0, 1.0)
    elif t > 1.0:
        t = t * 0.0 + 1.0
        s = vd.clamp((b - c) / a, 0.0, 1.0)
    return s, t


@vd.func
def lists_feature(colliders, t, feature, p, q):
    """Whether triangle t lists its `feature` closest to the local point `p` at `q`: it owns the feature and `p` is
    in the feature's Voronoi region."""
    listed = True
    if feature >= 4:
        k = feature - 4
        listed = colliders.triangles[t, TRI_VERTEX_OWNED + k] != 0
        if listed:
            v = colliders.triangles[t, TRI_CORNERS + k]
            for e in range(
                colliders.neighbor_offsets[v], colliders.neighbor_offsets[v + 1]
            ):
                if (
                    vd.dot(
                        p - q, colliders.vertices[colliders.neighbors[e]] - q
                    )
                    > 0.0
                ):
                    listed = False
    elif feature >= 1:
        k = feature - 1
        listed = (
            colliders.triangles[t, TRI_EDGE_OWNED + k] != 0
            and vd.dot(p - q, colliders.sides[t, k]) <= 0.0
        )
    return listed


@vd.func
def start_frame(span):
    """A collider's rotation rows and position at the substep's start."""
    r0 = vd.Vector(
        [span[SPAN_START], span[SPAN_START + 1], span[SPAN_START + 2]]
    )
    r1 = vd.Vector(
        [span[SPAN_START + 3], span[SPAN_START + 4], span[SPAN_START + 5]]
    )
    r2 = vd.Vector(
        [span[SPAN_START + 6], span[SPAN_START + 7], span[SPAN_START + 8]]
    )
    return (
        r0,
        r1,
        r2,
        vd.Vector(
            [span[SPAN_START + 9], span[SPAN_START + 10], span[SPAN_START + 11]]
        ),
    )


@vd.func
def end_frame(span):
    """A collider's rotation rows and position at the substep's end."""
    r0 = vd.Vector([span[SPAN_END], span[SPAN_END + 1], span[SPAN_END + 2]])
    r1 = vd.Vector([span[SPAN_END + 3], span[SPAN_END + 4], span[SPAN_END + 5]])
    r2 = vd.Vector([span[SPAN_END + 6], span[SPAN_END + 7], span[SPAN_END + 8]])
    return (
        r0,
        r1,
        r2,
        vd.Vector(
            [span[SPAN_END + 9], span[SPAN_END + 10], span[SPAN_END + 11]]
        ),
    )


@vd.func
def to_world(r0, r1, r2, q):
    return vd.Vector([vd.dot(r0, q), vd.dot(r1, q), vd.dot(r2, q)])


@vd.func
def to_local(r0, r1, r2, origin, p):
    offset = p - origin
    return r0 * offset[0] + r1 * offset[1] + r2 * offset[2]


@vd.func
def displacement(span, p):
    """How far the collider's motion over the substep carries the world point `p`."""
    r0, r1, r2, origin = start_frame(span)
    e0, e1, e2, end = end_frame(span)
    return to_world(e0, e1, e2, to_local(r0, r1, r2, origin, p)) + end - p


@vd.func
def write_record(contacts, i, slot, kind, a, b, velocity, source):
    contacts.records[i, slot, CONTACT_KIND] = kind
    contacts.records[i, slot, CONTACT_COLLIDER] = REAL(source)
    for c in vd.static(range(3)):
        contacts.records[i, slot, CONTACT_A + c] = a[c]
        contacts.records[i, slot, CONTACT_B + c] = b[c]
        contacts.records[i, slot, CONTACT_VELOCITY + c] = velocity[c]


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def write_attachments(
    attachments: vd.TensorView[REAL, (vd.dyn, ATTACH_FIELDS), vd.read],
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read],
    contacts: VertexContacts,
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each attachment's record after its vertex's contacts, in place of the last when the row is full; it runs
    after every detection of the substep. A vertex has at most one attachment, so a row has one writer."""
    a = gid[0]
    if a < count:
        row = attachments[a]
        k = vd.i32(row[ATTACH_COLLIDER])
        if k >= 0:
            i = vd.i32(row[ATTACH_VERTEX])
            e0, e1, e2, end_origin = end_frame(spans[k])
            point = vd.Vector(
                [
                    row[ATTACH_POINT],
                    row[ATTACH_POINT + 1],
                    row[ATTACH_POINT + 2],
                ]
            )
            zero = point * 0.0
            target = to_world(e0, e1, e2, point) + end_origin
            found = vd.i32(contacts.bounds[i, BOUND_CONTACTS])
            slot = vd.min(found, VERTEX_CONTACTS - 1)
            vd.scatter(
                contacts.records, (i, slot, CONTACT_KIND), REAL(ATTACHMENT)
            )
            vd.scatter(contacts.records, (i, slot, CONTACT_COLLIDER), REAL(k))
            vd.scatter(
                contacts.records, (i, slot, CONTACT_B), row[ATTACH_STIFFNESS]
            )
            for c in vd.static(range(3)):
                vd.scatter(
                    contacts.records, (i, slot, CONTACT_A + c), target[c]
                )
                vd.scatter(
                    contacts.records, (i, slot, CONTACT_VELOCITY + c), zero[c]
                )
            for c in vd.static(range(1, 3)):
                vd.scatter(contacts.records, (i, slot, CONTACT_B + c), zero[c])
            vd.scatter(contacts.bounds, (i, BOUND_CONTACTS), REAL(slot + 1))


@vd.params
class Carriers:
    """Per particle the collider slot that carries it, -1 for none, and its point in that collider's frame. A
    carried particle has inverse mass 0: a hard attachment to a body (`deformable_pool.py`)."""

    collider: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    point: vd.TensorView[REAL, (vd.dyn, 3), vd.read_write]


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def carry_particles(
    state: ParticleState,
    carriers: Carriers,
    spans: vd.TensorView[REAL, (vd.dyn, SPAN_FIELDS), vd.read],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Moves each carried particle and its inertial target to its point where its carrier is at the substep's end,
    after predict, so the solve, which does not step it, sees it there."""
    i = gid[0]
    if i < count:
        k = carriers.collider[i]
        if k >= 0:
            e0, e1, e2, end_origin = end_frame(spans[k])
            target = to_world(e0, e1, e2, carriers.point[i]) + end_origin
            state.x[i] = target
            state.inertial[i] = target


@vd.func
def ignored(ignores, slot, block, world, world_blocks):
    """Whether world `world`'s deformable `block` (a pool block) does not collide with collider `slot`: its bit
    of the slot's ignores (`DeformablePool.ignores`)."""
    local = block - vd.i32(world * world_blocks)
    return ((ignores[slot] >> local) & 1) != 0


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def detect_contacts(
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    pinned: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    blocks: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    colliders: ColliderRows,
    ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    contacts: VertexContacts,
    worlds: vd.TensorView[REAL, (vd.dyn, WORLD_FIELDS), vd.read],
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    count: vd.u32,
    per_world: vd.u32,
    world_colliders: vd.u32,
    world_blocks: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each vertex's contacts and its distance to the nearest collider surface and that surface's collider, at its
    substep start `previous` with the colliders where they start: its world's ground and its world's
    `world_colliders` collider slots but those its deformable ignores, a slot of no collider an empty tree. It lists
    at most `VERTEX_CONTACTS`, in traversal order. A face is listed only with the vertex outside it, so a vertex
    already inside a collider is not held there. A row no deformable holds lists nothing."""
    i = gid[0]
    if i < count:
        p = previous[i]
        h = settings[SET_STEP]
        reach = settings[SET_CONTACT_RADIUS] / (1.0 - BOUND_SHARE)
        query = settings[SET_CONTACT_QUERY]
        nearest = query
        carrier = -1
        found = 0
        zero = p * 0.0
        w = i // per_world
        live = pinned[i] != EMPTY
        if live and worlds[w, WORLD_CONTACT] > 0.0:
            n = vd.Vector(
                [
                    worlds[w, WORLD_PLANE_NORMAL],
                    worlds[w, WORLD_PLANE_NORMAL + 1],
                    worlds[w, WORLD_PLANE_NORMAL + 2],
                ]
            )
            d = vd.dot(n, p) - worlds[w, WORLD_PLANE_OFFSET]
            nearest = vd.min(nearest, vd.max(d, 0.0))
            if d > 0.0 and d < reach:
                write_record(
                    contacts,
                    i,
                    found,
                    REAL(FEATURE_FACE),
                    p - d * n,
                    n,
                    zero,
                    -1,
                )
                found += 1
        first = vd.i32(w * world_colliders)
        last = first + vd.i32(world_colliders)
        if not live:
            last = first
        block = blocks[i]
        for c in range(first, last):
            span = colliders.spans[c]
            r0, r1, r2, origin = start_frame(span)
            e0, e1, e2, end_origin = end_frame(span)
            local = to_local(r0, r1, r2, origin, p)
            root = colliders.roots[c]
            node = root[0]
            if ignored(ignores, c, block, w, world_blocks):
                node = root[1]
            while node < root[1]:
                link = colliders.links[node]
                box = colliders.bounds[node]
                low = vd.Vector([box[0], box[1], box[2]])
                high = vd.Vector([box[3], box[4], box[5]])
                outside = local - vd.clamp(local, low, high)
                if vd.dot(outside, outside) <= query * query:
                    if link[1] != -1:
                        t = link[1]
                        a = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS]
                        ]
                        b = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS + 1]
                        ]
                        e = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS + 2]
                        ]
                        q, feature = closest_on_triangle(local, a, b, e)
                        gap = local - q
                        d = vd.sqrt(vd.dot(gap, gap))
                        if d < nearest:
                            nearest = d
                            carrier = c
                        if d < reach and found < VERTEX_CONTACTS:
                            normal = vd.normalize(vd.cross(b - a, e - a))
                            if (
                                feature != 0 or vd.dot(gap, normal) > 0.0
                            ) and lists_feature(
                                colliders, t, feature, local, q
                            ):
                                world = to_world(e0, e1, e2, q) + end_origin
                                velocity = (
                                    world - to_world(r0, r1, r2, q) - origin
                                ) / h
                                if feature == 0:
                                    write_record(
                                        contacts,
                                        i,
                                        found,
                                        REAL(FEATURE_FACE),
                                        world,
                                        to_world(e0, e1, e2, normal),
                                        velocity,
                                        c,
                                    )
                                elif feature >= 4:
                                    write_record(
                                        contacts,
                                        i,
                                        found,
                                        REAL(FEATURE_POINT),
                                        world,
                                        zero,
                                        velocity,
                                        c,
                                    )
                                else:
                                    k = feature - 1
                                    start = colliders.vertices[
                                        colliders.triangles[t, TRI_CORNERS + k]
                                    ]
                                    end = colliders.vertices[
                                        colliders.triangles[
                                            t, TRI_CORNERS + (k + 1) % 3
                                        ]
                                    ]
                                    write_record(
                                        contacts,
                                        i,
                                        found,
                                        REAL(FEATURE_EDGE),
                                        to_world(e0, e1, e2, start)
                                        + end_origin,
                                        to_world(e0, e1, e2, end) + end_origin,
                                        velocity,
                                        c,
                                    )
                                found += 1
                    node += 1
                else:
                    node = link[0]
        contacts.bounds[i, BOUND] = nearest
        contacts.bounds[i, BOUND_CONTACTS] = REAL(found)
        contacts.bounds[i, BOUND_CARRIER] = REAL(carrier)


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def detect_surface_contacts(
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    blocks: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    colliders: ColliderRows,
    ignores: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    first_row: vd.u32,
    faces: vd.u32,
    edges: vd.u32,
    particles: vd.u32,
    world_faces: vd.u32,
    world_edges: vd.u32,
    world_colliders: vd.u32,
    world_blocks: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each surface face's collider-vertex contacts and each surface edge's collider-edge contacts, and its distance
    to the nearest of those and its collider, at the substep's start, against its world's collider slots but those
    its deformable ignores (its first corner's block). The
    `faces` then the `edges` are the corner rows from `first_row`, `world_faces` and `world_edges` of each world in
    turn, and their contact rows follow the `particles` vertices'. A row no deformable holds (corner -1) lists
    nothing."""
    s = gid[0]
    if s < faces + edges:
        row = first_row + s
        target = particles + s
        face = s < faces
        w = s // world_faces
        if not face:
            w = (s - faces) // world_edges
        h = settings[SET_STEP]
        reach = settings[SET_CONTACT_RADIUS] / (1.0 - BOUND_SHARE)
        query = settings[SET_CONTACT_QUERY]
        nearest = query
        carrier = -1
        found = 0
        live = corners[row, 0] >= 0
        i0 = vd.max(corners[row, 0], 0)
        x0 = previous[i0]
        x1 = previous[vd.max(corners[row, 1], 0)]
        x2 = x1
        if face:
            x2 = previous[vd.max(corners[row, 2], 0)]
        first = vd.i32(w * world_colliders)
        last = first + vd.i32(world_colliders)
        if not live:
            last = first
        block = blocks[i0]
        for c in range(first, last):
            span = colliders.spans[c]
            r0, r1, r2, origin = start_frame(span)
            e0, e1, e2, end_origin = end_frame(span)
            l0 = to_local(r0, r1, r2, origin, x0)
            l1 = to_local(r0, r1, r2, origin, x1)
            l2 = to_local(r0, r1, r2, origin, x2)
            low = vd.min(vd.min(l0, l1), l2) - query
            high = vd.max(vd.max(l0, l1), l2) + query
            root = colliders.roots[c]
            node = root[0]
            if ignored(ignores, c, block, w, world_blocks):
                node = root[1]
            while node < root[1]:
                link = colliders.links[node]
                box = colliders.bounds[node]
                apart = (
                    box[0] > high[0]
                    or box[1] > high[1]
                    or box[2] > high[2]
                    or box[3] < low[0]
                    or box[4] < low[1]
                    or box[5] < low[2]
                )
                if not apart:
                    if link[1] != -1:
                        t = link[1]
                        a = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS]
                        ]
                        b = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS + 1]
                        ]
                        e = colliders.vertices[
                            colliders.triangles[t, TRI_CORNERS + 2]
                        ]
                        for k in vd.static(range(3)):
                            start = colliders.vertices[
                                colliders.triangles[t, TRI_CORNERS + k]
                            ]
                            end = colliders.vertices[
                                colliders.triangles[
                                    t, TRI_CORNERS + (k + 1) % 3
                                ]
                            ]
                            point = start
                            other = start
                            d = query
                            interior = False
                            if face:
                                q, feature = closest_on_triangle(
                                    start, l0, l1, l2
                                )
                                point = q
                                gap = q - start
                                d = vd.sqrt(vd.dot(gap, gap))
                                interior = feature == 0
                            else:
                                u, v = closest_between_segments(
                                    l0, l1, start, end
                                )
                                point = l0 + u * (l1 - l0)
                                other = start + v * (end - start)
                                gap = point - other
                                d = vd.sqrt(vd.dot(gap, gap))
                                interior = (
                                    u > 0.0 and u < 1.0 and v > 0.0 and v < 1.0
                                )
                            if d < nearest:
                                nearest = d
                                carrier = c
                            if (
                                d < reach
                                and interior
                                and found < VERTEX_CONTACTS
                            ):
                                q, feature = closest_on_triangle(point, a, b, e)
                                expected = 1 + k
                                if face:
                                    expected = 4 + k
                                if feature == expected and lists_feature(
                                    colliders, t, feature, point, q
                                ):
                                    world = to_world(e0, e1, e2, q) + end_origin
                                    velocity = (
                                        world - to_world(r0, r1, r2, q) - origin
                                    ) / h
                                    if face:
                                        write_record(
                                            contacts,
                                            target,
                                            found,
                                            REAL(FEATURE_POINT),
                                            world,
                                            x0 * 0.0,
                                            velocity,
                                            c,
                                        )
                                    else:
                                        write_record(
                                            contacts,
                                            target,
                                            found,
                                            REAL(FEATURE_EDGE),
                                            to_world(e0, e1, e2, start)
                                            + end_origin,
                                            to_world(e0, e1, e2, end)
                                            + end_origin,
                                            velocity,
                                            c,
                                        )
                                    found += 1
                    node += 1
                else:
                    node = link[0]
        contacts.bounds[target, BOUND] = nearest
        contacts.bounds[target, BOUND_CONTACTS] = REAL(found)
        contacts.bounds[target, BOUND_CARRIER] = REAL(carrier)


@vd.func
def gap_change(gap, shift, d):
    """The change of the distance `d = |gap|` as `gap` gains `shift`: `shift.(2 gap + shift) / (|gap'| + d)`."""
    moved = gap + shift
    after = vd.sqrt(vd.dot(moved, moved))
    change = d * 0.0
    if after + d > 0.0:
        change = vd.dot(shift, gap + moved) / (after + d)
    return change


@vd.func
def contact_shift(record, p, s):
    """`p`'s distance to the record's feature, the unit direction from the feature to `p` (a face's distance is
    signed) and the distance's change as `p` moves by `s`. The change comes from `s` and `p`'s gap to the feature,
    not from `p + s`, whose rounding at `p`'s coordinates loses a short move."""
    a = vd.Vector(
        [record[CONTACT_A], record[CONTACT_A + 1], record[CONTACT_A + 2]]
    )
    b = vd.Vector(
        [record[CONTACT_B], record[CONTACT_B + 1], record[CONTACT_B + 2]]
    )
    d = vd.dot(b, p - a)
    direction = b
    change = vd.dot(b, s)
    if record[CONTACT_KIND] > 0.5:
        gap = p - a
        shift = s
        if record[CONTACT_KIND] < 1.5:
            edge = b - a
            length = vd.dot(edge, edge)
            t = vd.dot(gap, edge) / length
            along = vd.clamp(t, 0.0, 1.0)
            gap = gap - along * edge
            shift = (
                s
                - (vd.clamp(t + vd.dot(s, edge) / length, 0.0, 1.0) - along)
                * edge
            )
        d = vd.sqrt(vd.dot(gap, gap))
        direction = gap / vd.max(d, 1.0e-30)
        change = gap_change(gap, shift, d)
    return d, direction, change


@vd.func
def offset_energy(d, radius, k):
    """The energy of a contact at distance `d`, and its first and second derivatives: `k/2 (r - d)^2` from `r/2` to
    the radius `r`, and below `r/2` the log barrier `-k r^2/4 log(2d/r)` plus a constant, C1 with it, infinite at 0."""
    energy = d * 0.0
    slope = d * 0.0
    curvature = d * 0.0
    tau = 0.5 * radius
    if d <= 0.0:
        energy = energy + BLOCKED
    elif d < tau:
        barrier = k * tau * (radius - tau)
        energy = 0.5 * k * (radius - tau) * (radius - tau) - barrier * vd.log(
            d / tau
        )
        slope = -barrier / d
        curvature = barrier / (d * d)
    elif d < radius:
        energy = 0.5 * k * (radius - d) * (radius - d)
        slope = -k * (radius - d)
        curvature = d * 0.0 + k
    return energy, slope, curvature


@vd.func
def record_velocity(record):
    return vd.Vector(
        [
            record[CONTACT_VELOCITY],
            record[CONTACT_VELOCITY + 1],
            record[CONTACT_VELOCITY + 2],
        ]
    )


@vd.func
def offset_terms(d, n, weight, settings):
    """A contact's offset energy at distance `d` along `n`, and the force and Gauss-Newton block on a vertex that
    moves the contact point by `weight` times its own motion."""
    term, slope, curvature = offset_energy(
        d, settings[SET_CONTACT_RADIUS], settings[SET_CONTACT_STIFFNESS]
    )
    return (
        term,
        -weight * slope * n,
        (weight * weight * curvature) * outer(n, n),
    )


@vd.func
def offset_change(d, delta, settings):
    """The offset energy's change as the distance `d` changes by `delta`: on the quadratic piece
    `-k/2 delta ((r - d) + (r - d'))`, on the log barrier without its constant."""
    radius = settings[SET_CONTACT_RADIUS]
    k = settings[SET_CONTACT_STIFFNESS]
    tau = 0.5 * radius
    after = d + delta
    before, _slope, _curvature = offset_energy(d, radius, k)
    moved, _s, _c = offset_energy(after, radius, k)
    change = moved - before
    if d >= tau and d < radius and after >= tau and after < radius:
        change = -0.5 * k * delta * ((radius - d) + (radius - after))
    elif d > 0.0 and d < tau and after > 0.0 and after < tau:
        change = -k * tau * (radius - tau) * vd.log(after / d)
    return change


@vd.func
def smoothed_slip(slip, e):
    """IPC's `f0(s) = s^2/e - s^3/(3 e^2) + e/3` below `e` and `s` above, and `f0'(s) / s`."""
    share = (2.0 - slip / e) / e
    smoothed = slip * slip / e - slip * slip * slip / (3.0 * e * e) + e / 3.0
    if slip >= e:
        share = 1.0 / slip
        smoothed = slip
    return smoothed, share


@vd.func
def friction_terms(normal_force, normal, moved, weight, settings):
    """IPC's smoothed friction `mu lambda f0(|u|)` (`smoothed_slip`) on the contact point's tangential displacement
    `u` over the substep relative to the collider (`moved` before projection), with `e = speed h`, the normal force
    `lambda` and `normal` lagged; the force and block on a vertex that moves the point by `weight` times its own
    motion. The block across `normal` is `weight^2 mu lambda f0'(|u|) / |u|`, PSD."""
    zero = normal_force * 0.0
    energy = zero
    force = normal * 0.0
    hessian = scaled_identity(zero)
    scale = settings[SET_FRICTION] * normal_force
    if scale > 0.0:
        u = moved - vd.dot(moved, normal) * normal
        smoothed, share = smoothed_slip(
            vd.sqrt(vd.dot(u, u)),
            settings[SET_FRICTION_SPEED] * settings[SET_STEP],
        )
        energy = scale * smoothed
        force = -weight * scale * share * u
        hessian = (weight * weight * scale * share) * (
            scaled_identity(zero + 1.0) - outer(normal, normal)
        )
    return energy, force, hessian


@vd.func
def friction_change(normal_force, normal, moved, shift, settings):
    """The friction energy's change (`friction_terms`) as `moved` gains `shift`. Below `e` the change is
    `(s' - s)((s' + s)/e - (s'^2 + s' s + s^2)/(3 e^2))`, without `f0`'s constant `e/3`, and `s' - s` comes from
    `|u'|^2 - |u|^2 = du.(u + u')`."""
    change = normal_force * 0.0
    scale = settings[SET_FRICTION] * normal_force
    if scale > 0.0:
        u = moved - vd.dot(moved, normal) * normal
        du = shift - vd.dot(shift, normal) * normal
        v = u + du
        slip = vd.sqrt(vd.dot(u, u))
        after = vd.sqrt(vd.dot(v, v))
        e = settings[SET_FRICTION_SPEED] * settings[SET_STEP]
        sliding = change
        if slip + after > 0.0:
            sliding = vd.dot(du, u + v) / (slip + after)
        if slip < e and after < e:
            change = (
                scale
                * sliding
                * (
                    (after + slip) / e
                    - (after * after + after * slip + slip * slip)
                    / (3.0 * e * e)
                )
            )
        elif slip >= e and after >= e:
            change = scale * sliding
        else:
            before, _share = smoothed_slip(slip, e)
            smoothed, _s = smoothed_slip(after, e)
            change = scale * (smoothed - before)
    return change


@vd.func
def normal_force(d, settings):
    _, slope, _ = offset_energy(
        d, settings[SET_CONTACT_RADIUS], settings[SET_CONTACT_STIFFNESS]
    )
    return -slope


@vd.func
def triangle_point_shift(c, x0, x1, x2, own, move):
    """A face's distance to the point `c`, the unit direction from the point to the face, the barycentric weights
    of the face's closest point, and the distance's change as corner `own` moves by `move`. The corners are taken
    relative to the point, so the distance and its change round at the face's size, not at its coordinates'."""
    l0 = x0 - c
    l1 = x1 - c
    l2 = x2 - c
    origin = l0 * 0.0
    q, _ = closest_on_triangle(origin, l0, l1, l2)
    moved, _feature = closest_on_triangle(
        origin,
        moved_corner(l0, 0, own, move),
        moved_corner(l1, 1, own, move),
        moved_corner(l2, 2, own, move),
    )
    d = vd.sqrt(vd.dot(q, q))
    return (
        d,
        q / vd.max(d, 1.0e-30),
        triangle_weights(q, l0, l1, l2),
        gap_change(q, moved - q, d),
    )


@vd.func
def point_triangle_shift(p, s, a, b, c):
    """The point `p`'s distance to the face `abc`, the unit direction from the face to the point, the barycentric
    weights of the face's closest point, and the distance's change as `p` moves by `s`, relative to `p` as in
    `triangle_point_shift`."""
    l0 = a - p
    l1 = b - p
    l2 = c - p
    origin = l0 * 0.0
    q, _ = closest_on_triangle(origin, l0, l1, l2)
    moved, _feature = closest_on_triangle(origin, l0 - s, l1 - s, l2 - s)
    d = vd.sqrt(vd.dot(q, q))
    return (
        d,
        -q / vd.max(d, 1.0e-30),
        triangle_weights(q, l0, l1, l2),
        gap_change(-q, q - moved, d),
    )


@vd.func
def closest_on_segment(p, a, b):
    """The parameter `t` of the point `a + t (b - a)` of a segment of nonzero length closest to `p`."""
    edge = b - a
    return vd.clamp(vd.dot(p - a, edge) / vd.dot(edge, edge), 0.0, 1.0)


@vd.func
def segment_point_shift(c, x0, x1, own, move):
    """An edge's distance to the point `c`, the unit direction from the point to the edge, the closest point's
    parameter along the edge, and the distance's change as corner `own` moves by `move`, relative to the point as
    in `triangle_point_shift`."""
    l0 = x0 - c
    l1 = x1 - c
    origin = l0 * 0.0
    t = closest_on_segment(origin, l0, l1)
    q = l0 + t * (l1 - l0)
    m0 = moved_corner(l0, 0, own, move)
    m1 = moved_corner(l1, 1, own, move)
    moved = m0 + closest_on_segment(origin, m0, m1) * (m1 - m0)
    d = vd.sqrt(vd.dot(q, q))
    return d, q / vd.max(d, 1.0e-30), t, gap_change(q, moved - q, d)


@vd.func
def point_segment_shift(p, s, a, b):
    """The point `p`'s distance to the edge `ab`, the unit direction from the edge to the point, the closest point's
    parameter along the edge, and the distance's change as `p` moves by `s`, relative to `p`."""
    l0 = a - p
    l1 = b - p
    origin = l0 * 0.0
    t = closest_on_segment(origin, l0, l1)
    q = l0 + t * (l1 - l0)
    m0 = l0 - s
    m1 = l1 - s
    moved = m0 + closest_on_segment(origin, m0, m1) * (m1 - m0)
    d = vd.sqrt(vd.dot(q, q))
    return d, -q / vd.max(d, 1.0e-30), t, gap_change(-q, q - moved, d)


@vd.func
def segment_pair_shift(a, b, x0, x1, own, move):
    """An edge's distance to the edge `ab`, the unit direction from `ab`, the closest points' parameters along the
    edge and along `ab`, and the distance's change as corner `own` moves by `move`, relative to `a` as in
    `triangle_point_shift`."""
    l0 = x0 - a
    l1 = x1 - a
    edge = b - a
    origin = l0 * 0.0
    s, t = closest_between_segments(l0, l1, origin, edge)
    gap = l0 + s * (l1 - l0) - t * edge
    m0 = moved_corner(l0, 0, own, move)
    m1 = moved_corner(l1, 1, own, move)
    sm, tm = closest_between_segments(m0, m1, origin, edge)
    d = vd.sqrt(vd.dot(gap, gap))
    return (
        d,
        gap / vd.max(d, 1.0e-30),
        s,
        t,
        gap_change(gap, m0 + sm * (m1 - m0) - tm * edge - gap, d),
    )


@vd.func
def bounded_step(step, offset, bound):
    """`step` shortened so that `offset + step`, the vertex's displacement from its substep start, stays within
    `bound`; `offset` is within it."""
    ss = vd.dot(step, step)
    os = vd.dot(offset, step)
    room = bound * bound - vd.dot(offset, offset)
    if ss > 0.0 and vd.dot(offset + step, offset + step) > bound * bound:
        alpha = (vd.sqrt(vd.max(os * os + ss * room, 0.0)) - os) / ss
        step = vd.max(alpha, 0.0) * step
    return step
