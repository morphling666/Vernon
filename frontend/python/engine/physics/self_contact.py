"""Self-contact of deformables by Offset Geometric Contact (Chen et al., SIGGRAPH 2025; architecture.md 7.2): the
surfaces of a world's self-colliding deformables against themselves and each other, and the per-row contact
functions the solve shares between collider and self records. A deformable self-collides when its spawn asks for it
and its derivation has self-contact tables (`physics::SelfContactTables`); one that does not meets no deformable.
A primitive walks the tree of every self-colliding deformable of its world (`SurfaceRows.trees`), each tree's root
box culling it whole, rather than one tree over the world's surfaces, which a spawn would have to rebuild.

The pairs are those of `deformable_contact.py` with a deformable surface on both sides: a vertex against a face, an
edge or a vertex, and an edge against an edge, of primitives sharing no vertex. A self record names the other
primitive's vertices, and the solve reads their positions where they are, so a pair moves both sides. Both rows a
pair touches list it, each by one predicate of the substep's start positions that does not depend on the side
evaluating it, so the two always agree:
- a vertex and a face: the vertex's closest point on the face is interior, and a one-sided face (a tet surface's)
  has the vertex outside it;
- a vertex and an edge: the vertex's closest point on the edge is interior and in the edge's wedge, on neither of
  its faces' sides;
- two vertices, not mesh neighbors: either is in the other's cone, no nearer any of its neighbors;
- two edges: both closest points interior and each in the other's wedge, from the lower edge's side.
Each also needs the distance within the radius's reach (`deformable_contact.py`). A face lists each edge and vertex
whose lowest face it is, so the candidates from a tree over the faces meet each once.

A primitive's distance to the nearest deformable primitive of its pair bounds its vertices: a vertex's to the faces
without it, a face's to the vertices not on it and an edge's to the edges sharing no vertex with it, the pairs whose
distance reaching zero is a crossing.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .deformable_contact import (
    ATTACHMENT,
    BOUND_CONTACTS,
    BOUND_SELF,
    BOUND_SHARE,
    CONTACT_A,
    CONTACT_B,
    CONTACT_KIND,
    CONTACT_LANES,
    VERTEX_CONTACTS,
    VertexContacts,
    closest_between_segments,
    closest_on_segment,
    closest_on_triangle,
    contact_shift,
    friction_change,
    friction_terms,
    gap_change,
    normal_force,
    offset_change,
    offset_energy,
    offset_terms,
    point_segment_shift,
    point_triangle_shift,
    record_velocity,
    segment_pair_shift,
    segment_point_shift,
    triangle_point_shift,
    write_record,
)
from .elements import scaled_identity
from .particles import (
    SET_CONTACT_QUERY,
    SET_CONTACT_RADIUS,
    SET_CONTACT_STIFFNESS,
    SET_STEP,
)
from .spatial import REAL

# Self record kinds, after the collider features: in a vertex's row the other side is a face, an edge or a vertex;
# in a face's or an edge's row it is a vertex, or in an edge's row an edge. `CONTACT_A` holds its vertices.
SELF_FACE = 3
SELF_EDGE = 4
SELF_VERTEX = 5
SELF_POINT = 6
SELF_SEGMENT = 7
# A surface face: 1 when two-sided (a cloth triangle), its edges' rows (edge k joins corners k and k + 1), and
# whether it lists each edge and each corner.
FACE_TWO_SIDED = 0
FACE_EDGES = 1
FACE_EDGE_OWNED = 4
FACE_VERTEX_OWNED = 7
FACE_FIELDS = 10
# A surface edge: the third vertices of its faces, -1 past a border.
EDGE_THIRDS = 0
EDGE_FIELDS = 2
# A deformable slot's tree: its nodes' range, empty for none, and 1 when it self-collides.
TREE_ROOT = 0
TREE_END = 1
TREE_SELF = 2
TREE_FIELDS = 3


@vd.params
class SurfaceRows:
    """The self-contact tables of the pooled surfaces (`physics::SelfContactTables`, offset to pool rows): per
    surface face its `FACE_*` row and per surface edge its `EDGE_THIRDS`, in the faces' and edges' corner-row order;
    per particle its surface neighbors' range of `neighbors`, empty for a particle that does not self-collide; per
    deformable slot (`ParticleModel.block`) its tree (`TREE_*`). `links` are each deformable's tree over its faces,
    a leaf's face a surface face index; `refit` lists the nodes by height, height `k`'s from `levels[k]`, so a refit
    of each height in turn finds its children's boxes done. A deformable holds a tree when its derivation has the
    tables and the tier holds trees, whether or not it self-collides: a continuum meets its surface by it."""

    faces: vd.TensorView[vd.i32, (vd.dyn, FACE_FIELDS), vd.read_write]
    edges: vd.TensorView[vd.i32, (vd.dyn, EDGE_FIELDS), vd.read_write]
    neighbor_ranges: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write]
    neighbors: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    trees: vd.TensorView[vd.i32, (vd.dyn, TREE_FIELDS), vd.read_write]
    bounds: vd.TensorView[REAL, (vd.dyn, 6), vd.read_write]
    links: vd.TensorView[vd.i32, (vd.dyn, 2), vd.read_write]
    refit: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]
    levels: vd.TensorView[vd.i32, (vd.dyn,), vd.read_write]


@vd.func
def refit_node(start, end, corners, surface, bounds, first_row, height, k):
    """The box over `start` and `end` of the `k`th tree node of one height into `bounds`, its children's boxes
    there done; the faces are the corner rows from `first_row`."""
    first = surface.levels[height]
    if k < surface.levels[height + 1] - first:
        node = surface.refit[first + k]
        face = surface.links[node, 1]
        low = start[0] * 0.0
        high = low
        if face >= 0:
            row = vd.i32(first_row) + face
            a = start[corners[row, 0]]
            b = start[corners[row, 1]]
            c = start[corners[row, 2]]
            low = vd.min(vd.min(a, b), c)
            high = vd.max(vd.max(a, b), c)
            a = end[corners[row, 0]]
            b = end[corners[row, 1]]
            c = end[corners[row, 2]]
            low = vd.min(low, vd.min(vd.min(a, b), c))
            high = vd.max(high, vd.max(vd.max(a, b), c))
        else:
            left = node + 1
            right = surface.links[left, 0]
            low = vd.min(
                vd.Vector([bounds[left, 0], bounds[left, 1], bounds[left, 2]]),
                vd.Vector(
                    [bounds[right, 0], bounds[right, 1], bounds[right, 2]]
                ),
            )
            high = vd.max(
                vd.Vector([bounds[left, 3], bounds[left, 4], bounds[left, 5]]),
                vd.Vector(
                    [bounds[right, 3], bounds[right, 4], bounds[right, 5]]
                ),
            )
        for e in vd.static(range(3)):
            vd.scatter(bounds, (node, e), low[e])
            vd.scatter(bounds, (node, 3 + e), high[e])


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def refit_surface(
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    surface: SurfaceRows,
    first_row: vd.u32,
    height: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """The boxes at the substep's start of the tree nodes of one height (`refit_node`). The launch covers the
    nodes' capacity and its lanes past the height's count stay idle."""
    refit_node(
        previous,
        previous,
        corners,
        surface,
        surface.bounds,
        first_row,
        height,
        vd.i32(gid[0]),
    )


@vd.func
def reach_of(settings):
    return settings[SET_CONTACT_RADIUS] / (1.0 - BOUND_SHARE)


@vd.func
def apart_from(surface, node, low, high):
    """Whether tree node `node`'s box misses the box from `low` to `high`."""
    return (
        surface.bounds[node, 0] > high[0]
        or surface.bounds[node, 1] > high[1]
        or surface.bounds[node, 2] > high[2]
        or surface.bounds[node, 3] < low[0]
        or surface.bounds[node, 4] < low[1]
        or surface.bounds[node, 5] < low[2]
    )


@vd.func
def tree_range(surface, tree, last_tree):
    """Deformable slot `tree`'s tree nodes' range, empty past `last_tree` or when it does not self-collide."""
    held = vd.min(tree, last_tree)
    node = surface.trees[held, TREE_ROOT]
    end = surface.trees[held, TREE_END]
    if tree > last_tree or surface.trees[held, TREE_SELF] == 0:
        end = node
    return node, end


@vd.func
def face_pair(p, a, b, c, two_sided, reach):
    """Whether the vertex at `p` and the face `abc` pair, and their distance."""
    q, feature = closest_on_triangle(p, a, b, c)
    gap = p - q
    d = vd.sqrt(vd.dot(gap, gap))
    listed = feature == 0 and d < reach
    if listed and two_sided == 0:
        listed = vd.dot(gap, vd.cross(b - a, c - a)) > 0.0
    return listed, d


@vd.func
def in_wedge(gap, a, b, third):
    """Whether `gap`, from a point of the edge `ab`, points off the side of the face of `ab` through `third`."""
    edge = b - a
    across = third - a
    side = across - (vd.dot(across, edge) / vd.dot(edge, edge)) * edge
    return vd.dot(gap, side) <= 0.0


@vd.func
def in_wedges(previous, surface, edge, gap, a, b):
    inside = True
    for k in vd.static(range(2)):
        third = surface.edges[edge, EDGE_THIRDS + k]
        if inside and third >= 0:
            inside = in_wedge(gap, a, b, previous[third])
    return inside


@vd.func
def edge_point_pair(previous, surface, edge, p, a, b, reach):
    """Whether the vertex at `p` and the surface edge `edge` from `a` to `b` pair."""
    t = closest_on_segment(p, a, b)
    gap = p - (a + t * (b - a))
    listed = t > 0.0 and t < 1.0 and vd.dot(gap, gap) < reach * reach
    if listed:
        listed = in_wedges(previous, surface, edge, gap, a, b)
    return listed


@vd.func
def in_cone(previous, surface, p, w):
    """Whether `p` is no nearer any of the vertex `w`'s neighbors than `w`'s tangent planes to them allow."""
    xw = previous[w]
    inside = True
    for e in range(
        surface.neighbor_ranges[w, 0], surface.neighbor_ranges[w, 1]
    ):
        if vd.dot(p - xw, previous[surface.neighbors[e]] - xw) > 0.0:
            inside = False
    return inside


@vd.func
def vertex_pair(previous, surface, v, w, reach):
    """Whether the surface vertices `v` and `w` pair."""
    gap = previous[v] - previous[w]
    listed = v != w and vd.dot(gap, gap) < reach * reach
    if listed:
        for e in range(
            surface.neighbor_ranges[v, 0], surface.neighbor_ranges[v, 1]
        ):
            if surface.neighbors[e] == w:
                listed = False
    if listed:
        listed = in_cone(previous, surface, previous[v], w) or in_cone(
            previous, surface, previous[w], v
        )
    return listed


@vd.func
def edge_pair(previous, corners, edge_row, surface, e, f, reach):
    """Whether the surface edges `e` and `f`, sharing no vertex, pair, and their distance. The lower edge comes
    first, so either edge's row evaluates it alike."""
    low = e
    high = f
    if f < e:
        low = f
        high = e
    a0 = previous[corners[edge_row + low, 0]]
    a1 = previous[corners[edge_row + low, 1]]
    b0 = previous[corners[edge_row + high, 0]]
    b1 = previous[corners[edge_row + high, 1]]
    s, t = closest_between_segments(a0, a1, b0, b1)
    pa = a0 + s * (a1 - a0)
    pb = b0 + t * (b1 - b0)
    gap = pa - pb
    d = vd.sqrt(vd.dot(gap, gap))
    listed = s > 0.0 and s < 1.0 and t > 0.0 and t < 1.0 and d < reach
    if listed:
        listed = in_wedges(previous, surface, high, gap, b0, b1) and in_wedges(
            previous, surface, low, -gap, a0, a1
        )
    return listed, d


@vd.func
def write_self(contacts, row, slot, kind, a, b, c):
    zero = contacts.records[row, slot, CONTACT_A] * 0.0
    write_record(
        contacts,
        row,
        slot,
        REAL(kind),
        vd.Vector([REAL(a), REAL(b), REAL(c)]),
        vd.Vector([zero, zero, zero]),
        vd.Vector([zero, zero, zero]),
        -1,
    )


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def detect_self_vertices(
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    surface: SurfaceRows,
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    blocks: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    first_row: vd.u32,
    faces: vd.u32,
    count: vd.u32,
    world_blocks: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each surface vertex's pairs with the surfaces of its world's self-colliding deformables, its own included,
    after its collider contacts, and its distance to the nearest face without it, at the substep's start. The faces
    then the edges are the corner rows from `first_row`."""
    v = vd.i32(gid[0])
    if v < vd.i32(count):
        query = settings[SET_CONTACT_QUERY]
        nearest = query
        if surface.neighbor_ranges[v, 0] < surface.neighbor_ranges[v, 1]:
            reach = reach_of(settings)
            p = previous[v]
            low = p - query
            high = p + query
            face_row = vd.i32(first_row)
            edge_row = face_row + vd.i32(faces)
            found = vd.i32(contacts.bounds[v, BOUND_CONTACTS])
            first_tree = (blocks[v] // vd.i32(world_blocks)) * vd.i32(
                world_blocks
            )
            # Nothing past the nearest face found so far or the reach can lower `nearest` or be listed, so the
            # walk's box shrinks to it, across the trees too.
            last_tree = first_tree + vd.i32(world_blocks) - 1
            tree = first_tree
            node, end = tree_range(surface, tree, last_tree)
            while tree <= last_tree:
                if node >= end:
                    tree += 1
                    node, end = tree_range(surface, tree, last_tree)
                elif apart_from(surface, node, low, high):
                    node = surface.links[node, 0]
                else:
                    g = surface.links[node, 1]
                    if g >= 0:
                        ia = corners[face_row + g, 0]
                        ib = corners[face_row + g, 1]
                        ic = corners[face_row + g, 2]
                        if v != ia and v != ib and v != ic:
                            listed, d = face_pair(
                                p,
                                previous[ia],
                                previous[ib],
                                previous[ic],
                                surface.faces[g, FACE_TWO_SIDED],
                                reach,
                            )
                            if d < nearest:
                                nearest = d
                                extent = vd.max(nearest, reach)
                                low = p - extent
                                high = p + extent
                            if listed and found < VERTEX_CONTACTS:
                                write_self(
                                    contacts, v, found, SELF_FACE, ia, ib, ic
                                )
                                found += 1
                        for k in vd.static(range(3)):
                            if (
                                surface.faces[g, FACE_EDGE_OWNED + k] != 0
                                and found < VERTEX_CONTACTS
                            ):
                                e = surface.faces[g, FACE_EDGES + k]
                                e0 = corners[edge_row + e, 0]
                                e1 = corners[edge_row + e, 1]
                                if v != e0 and v != e1:
                                    if edge_point_pair(
                                        previous,
                                        surface,
                                        e,
                                        p,
                                        previous[e0],
                                        previous[e1],
                                        reach,
                                    ):
                                        write_self(
                                            contacts,
                                            v,
                                            found,
                                            SELF_EDGE,
                                            e0,
                                            e1,
                                            e1,
                                        )
                                        found += 1
                            if (
                                surface.faces[g, FACE_VERTEX_OWNED + k] != 0
                                and found < VERTEX_CONTACTS
                            ):
                                w = corners[face_row + g, k]
                                if vertex_pair(previous, surface, v, w, reach):
                                    write_self(
                                        contacts, v, found, SELF_VERTEX, w, w, w
                                    )
                                    found += 1
                    node += 1
            contacts.bounds[v, BOUND_CONTACTS] = REAL(found)
        contacts.bounds[v, BOUND_SELF] = nearest


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def detect_self_surfaces(
    previous: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    surface: SurfaceRows,
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    blocks: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    first_row: vd.u32,
    faces: vd.u32,
    edges: vd.u32,
    particles: vd.u32,
    world_blocks: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each surface face's and edge's pairs with the surfaces of its world's self-colliding deformables, its own
    included when it self-collides, after its collider contacts, and its distance to the nearest vertex not on the face or edge sharing no vertex with the edge, at the substep's
    start. Their contact rows follow the `particles` vertices'. A row no deformable holds (corner -1) pairs with
    nothing."""
    s = vd.i32(gid[0])
    if s < vd.i32(faces + edges):
        query = settings[SET_CONTACT_QUERY]
        reach = reach_of(settings)
        face_row = vd.i32(first_row)
        edge_row = face_row + vd.i32(faces)
        target = vd.i32(particles) + s
        row = face_row + s
        face = s < vd.i32(faces)
        nearest = query
        found = vd.i32(contacts.bounds[target, BOUND_CONTACTS])
        i0 = vd.max(corners[row, 0], 0)
        i1 = vd.max(corners[row, 1], 0)
        i2 = i1
        if face:
            i2 = vd.max(corners[row, 2], 0)
        x0 = previous[i0]
        x1 = previous[i1]
        x2 = previous[i2]
        two_sided = 0
        edge = 0
        if face:
            two_sided = surface.faces[s, FACE_TWO_SIDED]
        else:
            edge = s - vd.i32(faces)
        lowest = vd.min(vd.min(x0, x1), x2)
        highest = vd.max(vd.max(x0, x1), x2)
        low = lowest - query
        high = highest + query
        # As for a vertex, the walk's box shrinks to the nearest primitive found so far or the reach. A row of a
        # deformable that does not self-collide walks none.
        own = blocks[i0]
        first_tree = (own // vd.i32(world_blocks)) * vd.i32(world_blocks)
        last_tree = first_tree + vd.i32(world_blocks) - 1
        if corners[row, 0] < 0 or own < 0:
            last_tree = first_tree - 1
        elif surface.trees[own, TREE_SELF] == 0:
            last_tree = first_tree - 1
        tree = first_tree
        node, end = tree_range(surface, tree, last_tree)
        while tree <= last_tree:
            if node >= end:
                tree += 1
                node, end = tree_range(surface, tree, last_tree)
            elif apart_from(surface, node, low, high):
                node = surface.links[node, 0]
            else:
                g = surface.links[node, 1]
                if g >= 0:
                    for k in vd.static(range(3)):
                        if surface.faces[g, FACE_VERTEX_OWNED + k] != 0:
                            u = corners[face_row + g, k]
                            if u != i0 and u != i1 and u != i2:
                                pu = previous[u]
                                if face:
                                    listed, d = face_pair(
                                        pu, x0, x1, x2, two_sided, reach
                                    )
                                    if d < nearest:
                                        nearest = d
                                        extent = vd.max(nearest, reach)
                                        low = lowest - extent
                                        high = highest + extent
                                    if listed and found < VERTEX_CONTACTS:
                                        write_self(
                                            contacts,
                                            target,
                                            found,
                                            SELF_POINT,
                                            u,
                                            u,
                                            u,
                                        )
                                        found += 1
                                elif found < VERTEX_CONTACTS:
                                    if edge_point_pair(
                                        previous,
                                        surface,
                                        edge,
                                        pu,
                                        x0,
                                        x1,
                                        reach,
                                    ):
                                        write_self(
                                            contacts,
                                            target,
                                            found,
                                            SELF_POINT,
                                            u,
                                            u,
                                            u,
                                        )
                                        found += 1
                        if (
                            not face
                            and surface.faces[g, FACE_EDGE_OWNED + k] != 0
                        ):
                            other = surface.faces[g, FACE_EDGES + k]
                            f0 = corners[edge_row + other, 0]
                            f1 = corners[edge_row + other, 1]
                            if f0 != i0 and f0 != i1 and f1 != i0 and f1 != i1:
                                listed, d = edge_pair(
                                    previous,
                                    corners,
                                    edge_row,
                                    surface,
                                    edge,
                                    other,
                                    reach,
                                )
                                if d < nearest:
                                    nearest = d
                                    extent = vd.max(nearest, reach)
                                    low = lowest - extent
                                    high = highest + extent
                                if listed and found < VERTEX_CONTACTS:
                                    write_self(
                                        contacts,
                                        target,
                                        found,
                                        SELF_SEGMENT,
                                        f0,
                                        f1,
                                        f1,
                                    )
                                    found += 1
                node += 1
        contacts.bounds[target, BOUND_CONTACTS] = REAL(found)
        contacts.bounds[target, BOUND_SELF] = nearest


@vd.func
def self_vertex(positions, starts, record, k):
    """A self record's `k`-th vertex's position and its displacement over the substep."""
    v = vd.i32(record[CONTACT_A + k])
    x = positions[v]
    return x, x - starts[v]


@vd.func
def vertex_pair_shift(record, positions, starts, settings, p, s, start):
    """A vertex's own contact record at `p`: its distance, the unit direction from the other side to the vertex,
    the distance's change as the vertex moves by `s`, and the vertex's displacement over the substep relative to the
    other side's contact point."""
    kind = record[CONTACT_KIND]
    zero = p[0] * 0.0
    d = zero
    n = p * 0.0
    delta = zero
    moved = p - start
    if kind < SELF_FACE - 0.5:
        d, n, delta = contact_shift(record, p, s)
        moved = moved - settings[SET_STEP] * record_velocity(record)
    else:
        xa, ma = self_vertex(positions, starts, record, 0)
        if kind < SELF_FACE + 0.5:
            xb, mb = self_vertex(positions, starts, record, 1)
            xc, mc = self_vertex(positions, starts, record, 2)
            d, n, w, delta = point_triangle_shift(p, s, xa, xb, xc)
            moved = moved - (w[0] * ma + w[1] * mb + w[2] * mc)
        elif kind < SELF_EDGE + 0.5:
            xb, mb = self_vertex(positions, starts, record, 1)
            d, n, t, delta = point_segment_shift(p, s, xa, xb)
            moved = moved - ((1.0 - t) * ma + t * mb)
        else:
            gap = p - xa
            d = vd.sqrt(vd.dot(gap, gap))
            n = gap / vd.max(d, 1.0e-30)
            delta = gap_change(gap, s, d)
            moved = moved - ma
    return d, n, delta, moved


@vd.func
def attachment_pull(record, p):
    """An attachment record's stiffness and its vertex's offset from the target, at `p`."""
    target = vd.Vector(
        [record[CONTACT_A], record[CONTACT_A + 1], record[CONTACT_A + 2]]
    )
    return record[CONTACT_B], p - target


@vd.func
def vertex_contact_terms(record, positions, starts, settings, p, start):
    """A vertex's own contact's or attachment's energy, force and PSD block at `p`, friction lagged at `p`."""
    energy = p[0] * 0.0
    force = p * 0.0
    hessian = scaled_identity(energy)
    if record[CONTACT_KIND] > ATTACHMENT - 0.5:
        k, offset = attachment_pull(record, p)
        energy = 0.5 * k * vd.dot(offset, offset)
        force = -k * offset
        hessian = scaled_identity(k)
    else:
        d, n, _delta, moved = vertex_pair_shift(
            record, positions, starts, settings, p, p * 0.0, start
        )
        term, f, block = offset_terms(d, n, 1.0, settings)
        slip, slip_force, slip_block = friction_terms(
            normal_force(d, settings), n, moved, 1.0, settings
        )
        energy = term + slip
        force = f + slip_force
        hessian = block + slip_block
    return energy, force, hessian


@vd.func
def vertex_contact_change(record, positions, starts, settings, p, s, start):
    """A vertex's own contact's or attachment's energy change (`vertex_contact_terms`) as it moves from `p` by `s`,
    friction lagged at `p`."""
    change = p[0] * 0.0
    if record[CONTACT_KIND] > ATTACHMENT - 0.5:
        k, offset = attachment_pull(record, p)
        change = k * vd.dot(s, offset + 0.5 * s)
    else:
        d, n, delta, moved = vertex_pair_shift(
            record, positions, starts, settings, p, s, start
        )
        change = offset_change(d, delta, settings) + friction_change(
            normal_force(d, settings), n, moved, s, settings
        )
    return change


@vd.func
def surface_pair_shift(
    record, positions, starts, settings, x0, x1, x2, m0, m1, m2, face, own, s
):
    """A face's or an edge's contact record, its corners at `x0, x1, x2` (an edge's first two) having moved by `m0,
    m1, m2` over the substep: its distance, the unit direction from the other side, the closest point's weights,
    the distance's change as corner `own` moves by `s`, and the closest point's displacement over the substep
    relative to the other side's contact point."""
    kind = record[CONTACT_KIND]
    zero = x0[0] * 0.0
    d = zero
    n = x0 * 0.0
    w = x0 * 0.0
    delta = zero
    other = x0 * 0.0
    if kind < SELF_FACE - 0.5:
        a = vd.Vector(
            [record[CONTACT_A], record[CONTACT_A + 1], record[CONTACT_A + 2]]
        )
        if face:
            d, n, w, delta = triangle_point_shift(a, x0, x1, x2, own, s)
        else:
            b = vd.Vector(
                [
                    record[CONTACT_B],
                    record[CONTACT_B + 1],
                    record[CONTACT_B + 2],
                ]
            )
            d, n, t, _u, delta = segment_pair_shift(a, b, x0, x1, own, s)
            w = vd.Vector([1.0 - t, t, zero])
        other = settings[SET_STEP] * record_velocity(record)
    else:
        xa, ma = self_vertex(positions, starts, record, 0)
        if kind < SELF_POINT + 0.5:
            if face:
                d, n, w, delta = triangle_point_shift(xa, x0, x1, x2, own, s)
            else:
                d, n, t, delta = segment_point_shift(xa, x0, x1, own, s)
                w = vd.Vector([1.0 - t, t, zero])
            other = ma
        else:
            xb, mb = self_vertex(positions, starts, record, 1)
            d, n, t, u, delta = segment_pair_shift(xa, xb, x0, x1, own, s)
            w = vd.Vector([1.0 - t, t, zero])
            other = (1.0 - u) * ma + u * mb
    return d, n, w, delta, w[0] * m0 + w[1] * m1 + w[2] * m2 - other


@vd.kernel(workgroup_size=(CONTACT_LANES, 1, 1))
def contact_energies(
    x: vd.TensorView[REAL, (vd.dyn, 3), vd.read],
    corners: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    contacts: VertexContacts,
    settings: vd.TensorView[REAL, (vd.dyn,), vd.read],
    energies: vd.TensorView[REAL, (vd.dyn,), vd.write],
    gradients: vd.TensorView[REAL, (vd.dyn, 3), vd.write],
    first_row: vd.u32,
    faces: vd.u32,
    edges: vd.u32,
    particles: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    """Each contact row's energy at `x` without friction, attachments included, and a vertex row's gradient by its
    vertex (zero for a
    face's or an edge's row). Both rows of a self pair list it, so each holds half its energy and the rows sum to
    the contacts' energy."""
    r = gid[0]
    if r < particles + faces + edges:
        radius = settings[SET_CONTACT_RADIUS]
        k = settings[SET_CONTACT_STIFFNESS]
        energy = x[0, 0] * 0.0
        gradient = x[0] * 0.0
        still = gradient
        count = vd.i32(contacts.bounds[r, BOUND_CONTACTS])
        if r < particles:
            p = x[r]
            for c in range(count):
                record = contacts.records[r, c]
                if record[CONTACT_KIND] > ATTACHMENT - 0.5:
                    stiffness, offset = attachment_pull(record, p)
                    energy = energy + 0.5 * stiffness * vd.dot(offset, offset)
                    gradient = gradient + stiffness * offset
                else:
                    d, n, _delta, _moved = vertex_pair_shift(
                        record, x, x, settings, p, still, p
                    )
                    term, slope, _ = offset_energy(d, radius, k)
                    share = term * 0.0 + 1.0
                    if record[CONTACT_KIND] > SELF_FACE - 0.5:
                        share = share * 0.5
                    energy = energy + share * term
                    gradient = gradient + slope * n
        else:
            s = r - particles
            row = first_row + s
            x0 = x[vd.max(corners[row, 0], 0)]
            x1 = x[vd.max(corners[row, 1], 0)]
            x2 = x[vd.max(corners[row, 2], 0)]
            for c in range(count):
                record = contacts.records[r, c]
                d, _n, _w, _delta, _moved = surface_pair_shift(
                    record,
                    x,
                    x,
                    settings,
                    x0,
                    x1,
                    x2,
                    still,
                    still,
                    still,
                    s < faces,
                    0,
                    still,
                )
                term, _, _ = offset_energy(d, radius, k)
                if record[CONTACT_KIND] > SELF_FACE - 0.5:
                    term = 0.5 * term
                energy = energy + term
        energies[r] = energy
        gradients[r] = gradient
