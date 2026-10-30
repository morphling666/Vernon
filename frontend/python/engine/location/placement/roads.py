"""Road areas (road_areas.py) cut into the road sites the client meshes
(Vernon/scene/road_mesh.cpp).

A partition keeps the areas inside the polygon it owns, cut into chunks of
at most `CHUNK_M` on a side, a site each. Partitions tile the planet, so
chunks of neighbouring partitions meet along their shared boundary. Every
chunk is sent as triangles with a height per vertex, and as the lines its
walls, railings and markings run along.

Points are sent on the plane tangent to the sphere at the site's anchor, as
the client reads them back (road_mesh.h's RoadShape), so chunks anchored
apart meet exactly.

No `from __future__ import annotations` here: `Serialization` reads the
payload's field types at runtime.
"""

import math
from collections.abc import Callable
from dataclasses import dataclass

import numpy as np

from engine.location.local_frame import LocalFrame
from engine.planar import Area, Lines
from engine.utils.serialization import F32, F64, I32, U8, Serialization

from .models import PlacedMesh
from .road_areas import (
    LineKind,
    RoadAreas,
    bind_heights,
    build_road_areas_within,
    layer_heights,
)
from .road_network import RoadNetwork, line_locate
from .road_profiles import RoadStyle
from .surface_fields import SurfaceFields, base_relief

ROAD_ARCHETYPE = "road"
STREET_LABEL = "road"
# road_mesh.h's road_payload_version; the client rejects others.
ROAD_PAYLOAD_VERSION = 2
CHUNK_M = 32.0
# Surfaces are cut by a grid this fine and their outlines resampled this
# often, so triangles follow the heights between their corners.
_GRID_M = 8.0
_OUTLINE_M = 4.0
# Lines are resampled this often.
_LINE_M = 2.0
# Vertices are shared when they agree to the millimeter.
_WELD = 1000.0


class RoadSurface:
    """road_mesh.h's RoadSurface, per triangle; `DECK` marks a triangle on
    a bridge deck."""

    MAJOR = 0
    MINOR = 1
    LANE = 2
    SHARED = 3
    SIDEWALK = 4
    ISLAND = 5
    MARKING = 6
    DECK = 0x80


_STYLE_SURFACE = {
    RoadStyle.MAJOR: RoadSurface.MAJOR,
    RoadStyle.MINOR: RoadSurface.MINOR,
    RoadStyle.LANE: RoadSurface.LANE,
    RoadStyle.SHARED: RoadSurface.SHARED,
}


@Serialization.register(ROAD_ARCHETYPE)
@dataclass(frozen=True)
class RoadPayload:
    payload_version: I32
    # The unit direction from the planet's centre to the anchor.
    anchor_x: F64
    anchor_y: F64
    anchor_z: F64
    # x, y on the anchor's tangent plane and the height above the sphere,
    # per vertex.
    vertices: list[F32]
    # Three vertex indices per triangle, counterclockwise seen from above.
    triangles: list[I32]
    # A RoadSurface per triangle.
    surfaces: list[U8]
    # x, y, height per line point; each line's point count, RoadLine kind and
    # how far along its way it starts.
    line_points: list[F32]
    line_sizes: list[I32]
    line_kinds: list[U8]
    line_alongs: list[F32]


def _tangent_basis(up: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """road_mesh.cpp's plane: east the z axis cross up, north up cross east."""
    east = np.cross(np.array([0.0, 0.0, 1.0]), up)
    if np.linalg.norm(east) < 1e-12:
        east = np.array([1.0, 0.0, 0.0])
    east = east / np.linalg.norm(east)
    return east, np.cross(up, east)


def local_directions(frame: LocalFrame, en: np.ndarray) -> np.ndarray:
    """The exact inverse of `LocalFrame.to_local`: unit directions from the
    planet's centre."""
    r = frame.radius_m
    height = np.sqrt(r * r - np.sum(en * en, axis=1))
    points = en @ frame.basis[:, :2].T + height[:, None] * frame.up
    return points / r


class _Plane:
    """A site anchor's tangent plane, which its points are sent on."""

    def __init__(self, frame: LocalFrame, anchor: np.ndarray):
        self._frame = frame
        self.up = local_directions(frame, anchor.reshape(1, 2))[0]
        self.east, self.north = _tangent_basis(self.up)

    def points(self, en: np.ndarray) -> np.ndarray:
        d = local_directions(self._frame, en)
        q = d / (d @ self.up)[:, None] - self.up
        r = self._frame.radius_m
        return np.column_stack([r * (q @ self.east), r * (q @ self.north)])


def _lines(lines: Lines) -> list[np.ndarray]:
    pieces = lines.lines()
    return [
        p
        for p in pieces
        if np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)) > 1e-3
    ]


@dataclass
class _Chunk:
    vertices: list[np.ndarray]
    triangles: list[np.ndarray]
    surfaces: list[int]
    lines: list[tuple[int, np.ndarray, float]]


def _resample(points: np.ndarray, step: float) -> np.ndarray:
    rows = [points[:1]]
    for a, b in zip(points[:-1], points[1:], strict=True):
        count = max(1, math.ceil(float(np.linalg.norm(b - a)) / step))
        t = np.arange(1, count + 1, dtype=np.float64)[:, None] / count
        rows.append(a + (b - a) * t)
    return np.vstack(rows)


def _along_of(
    kind: int, along: float, points: np.ndarray, piece: np.ndarray
) -> float:
    """How far along its way a piece cut from a marking starts."""
    if kind not in (LineKind.DASHED, LineKind.DOUBLE):
        return 0.0
    return along + float(line_locate(points, piece[:1])[0])


def road_sites(
    areas: RoadAreas,
    frame: LocalFrame,
    owned: np.ndarray | None,
    base: Callable[[np.ndarray], np.ndarray],
) -> list[PlacedMesh]:
    """The road sites of `areas` inside `owned`, a polygon in local meters,
    every one when None. `base` gives the ground's base relief at local
    points (surface_fields.py's `base_relief`)."""
    return sites_of([(areas, owned)], frame, base)[0]


def sites_of(
    queries: list[tuple[RoadAreas, np.ndarray | None]],
    frame: LocalFrame,
    base: Callable[[np.ndarray], np.ndarray],
) -> list[list[PlacedMesh]]:
    """`road_sites` per (areas, owned), every site's heights read at once:
    `base` and the way fields cost a fixed overhead per call."""
    found = [_cut(areas, owned) for areas, owned in queries]
    _bind_heights([w for f in found for _, welded in f for w in welded], base)
    return [
        [
            PlacedMesh(
                STREET_LABEL,
                anchor.copy(),
                1.0,
                0.0,
                ROAD_ARCHETYPE,
                _payload(frame, anchor, welded),
            )
            for anchor, welded in f
        ]
        for f in found
    ]


def _cut(
    areas: RoadAreas, owned: np.ndarray | None
) -> list[tuple[np.ndarray, list["_Welded"]]]:
    """The chunks of `areas` inside `owned`, welded, their anchors."""
    region = Area.from_rings([owned]) if owned is not None else None
    layers = [_Layer.of(layer, region) for layer in areas.layers]
    layers = [layer for layer in layers if layer.surfaces or layer.lines]
    if not layers:
        return []

    boxes = np.array(
        [g.bounds for layer in layers for _, g in layer.surfaces]
        + [
            (*p.min(axis=0), *p.max(axis=0))
            for layer in layers
            for _, p, _ in layer.lines
        ]
    )
    lo_x, lo_y = boxes[:, :2].min(axis=0)
    hi_x, hi_y = boxes[:, 2:].max(axis=0)
    nx = max(1, math.ceil((hi_x - lo_x) / CHUNK_M))
    ny = max(1, math.ceil((hi_y - lo_y) / CHUNK_M))
    # The chunk grid is anchored at multiples of CHUNK_M, so it does not move
    # with what a partition happens to hold.
    x0 = math.floor(lo_x / CHUNK_M) * CHUNK_M
    y0 = math.floor(lo_y / CHUNK_M) * CHUNK_M
    found: list[tuple[np.ndarray, list[_Welded]]] = []
    for i in range(nx + 1):
        for j in range(ny + 1):
            square = (
                x0 + i * CHUNK_M,
                y0 + j * CHUNK_M,
                x0 + (i + 1) * CHUNK_M,
                y0 + (j + 1) * CHUNK_M,
            )
            if not np.any(
                (boxes[:, 0] <= square[2])
                & (boxes[:, 2] >= square[0])
                & (boxes[:, 1] <= square[3])
                & (boxes[:, 3] >= square[1])
            ):
                continue
            chunks = [
                (
                    layer,
                    _chunk(square, layer.surfaces, layer.lines, layer.decks),
                )
                for layer in layers
            ]
            chunks = [
                (layer, chunk) for layer, chunk in chunks if chunk is not None
            ]
            if not chunks:
                continue
            anchor = _anchor(
                square,
                [s for layer, _ in chunks for s in layer.surfaces],
                [line for layer, _ in chunks for line in layer.lines],
            )
            found.append((anchor, [_weld(*c) for c in chunks]))
    return found


@dataclass(frozen=True)
class LeafRoads:
    """A region's roads built a leaf at a time: the network is the region's,
    the areas, painted fields and road sites each leaf's own. `fields` are
    the region's without roads attached."""

    network: RoadNetwork
    frame: LocalFrame
    fields: SurfaceFields
    meshes: bool

    def base(self, points: np.ndarray) -> np.ndarray:
        return base_relief(self.frame, self.fields, points)

    def leaf(self, ring: np.ndarray) -> tuple[SurfaceFields, list[PlacedMesh]]:
        """The fields to paint the leaf bounded by `ring` (local meters)
        from, and its road sites cut to it."""
        return self.leaves([ring])[0]

    def leaves(
        self, rings: list[np.ndarray]
    ) -> list[tuple[SurfaceFields, list[PlacedMesh]]]:
        """`leaf` for each of `rings`, their areas built and their heights
        read together."""
        built = build_road_areas_within(self.network, rings)
        bind_heights(built, self.base)
        sites = (
            sites_of(
                list(zip(built, rings, strict=True)), self.frame, self.base
            )
            if self.meshes
            else [[] for _ in rings]
        )
        return [
            (self.fields.with_roads(areas), mine)
            for areas, mine in zip(built, sites, strict=True)
        ]


@dataclass
class _Layer:
    """One of a region's road layers, cut to a partition."""

    areas: RoadAreas
    surfaces: list[tuple[int, Area]]
    lines: list[tuple[int, np.ndarray, float]]
    decks: Area

    @staticmethod
    def of(areas: RoadAreas, region: Area | None) -> "_Layer":
        surfaces: list[tuple[int, Area]] = [
            (_STYLE_SURFACE[s], g) for s, g in sorted(areas.styles.items())
        ]
        surfaces += [
            (RoadSurface.SIDEWALK, areas.sidewalks),
            (RoadSurface.ISLAND, areas.paved_islands),
            (RoadSurface.MARKING, areas.crossings),
        ]
        if region is not None:
            surfaces = [(k, g.intersection(region)) for k, g in surfaces]
        surfaces = [(kind, g) for kind, g in surfaces if not g.is_empty]
        lines = []
        for line in areas.lines:
            pieces = Lines([line.points])
            if region is not None:
                pieces = pieces.intersection(region)
            for piece in _lines(pieces):
                lines.append(
                    (
                        line.kind,
                        piece,
                        _along_of(line.kind, line.along, line.points, piece),
                    )
                )
        return _Layer(areas, surfaces, lines, areas.decks.buffer(0.02))

    def on_deck(self, points: np.ndarray) -> np.ndarray:
        if points.shape[0] == 0:
            return np.zeros(0, dtype=bool)
        return self.decks.contains_xy(points)


def _anchor(square: tuple, surfaces, lines) -> np.ndarray:
    """A point on the chunk's road inside the partition, so the site lands in
    a leaf the partition bakes and stands where its road is."""
    cell = Area.box(*square)
    held = Area.union_all([g.intersection(cell) for _, g in surfaces])
    point = held.interior_point()
    if point is not None:
        return np.asarray(point)
    pieces = Lines([p for _, p, _ in lines]).clipped(*square).lines()
    first = pieces[0]
    return 0.5 * (first[0] + first[1])


def _chunk(square: tuple, surfaces, lines, decks: Area) -> _Chunk | None:
    triangles, kinds = [], []
    for kind, geometry in surfaces:
        tris = geometry.triangles(*square, _GRID_M, _OUTLINE_M)
        if tris.shape[0] == 0:
            continue
        deck = decks.contains_xy(np.ascontiguousarray(tris.mean(axis=1)))
        triangles += list(tris)
        kinds += [kind | (RoadSurface.DECK if d else 0) for d in deck]
    kept = []
    for kind, points, along in lines:
        for piece in _lines(Lines([points]).clipped(*square)):
            kept.append(
                (
                    kind,
                    _resample(piece, _LINE_M),
                    _along_of(kind, along, points, piece),
                )
            )
    if not triangles and not kept:
        return None
    return _Chunk([], triangles, kinds, kept)


@dataclass
class _Welded:
    """A layer's chunk with its triangles' corners welded: `points` are the
    welded corners, then the lines' points; `heights` theirs."""

    layer: _Layer
    chunk: _Chunk
    corners: int
    triangles: list[int]
    # A RoadSurface per welded triangle.
    surfaces: list[int]
    points: np.ndarray
    heights: np.ndarray | None = None


def _weld(layer: _Layer, chunk: _Chunk) -> _Welded:
    """Vertices weld within a layer only, so a deck never shares one with
    the street it passes over. Slivers whose corners weld together are
    dropped: outlines hold vertices a fraction of a millimeter apart."""
    tris = np.asarray(chunk.triangles, dtype=np.float64).reshape(-1, 2)
    keys = np.round(tris * _WELD).astype(np.int64)
    _, first, ids = np.unique(
        keys, axis=0, return_index=True, return_inverse=True
    )
    ids = ids.reshape(-1, 3)
    kept = (
        (ids[:, 0] != ids[:, 1])
        & (ids[:, 1] != ids[:, 2])
        & (ids[:, 0] != ids[:, 2])
    )
    corners = tris[first]
    points = np.vstack([corners] + [p for _, p, _ in chunk.lines])
    surfaces = [
        int(k) for k, keep in zip(chunk.surfaces, kept, strict=True) if keep
    ]
    return _Welded(
        layer,
        chunk,
        corners.shape[0],
        ids[kept].ravel().tolist(),
        surfaces,
        points,
    )


def _bind_heights(pieces: list[_Welded], base) -> None:
    """Every piece's heights, a layer's pieces as one query and every layer
    in one read: the fields behind them cost a fixed overhead per read
    (field_kernels.py)."""
    if not pieces:
        return
    sizes = np.cumsum([w.points.shape[0] for w in pieces])[:-1]
    every = np.vstack([w.points for w in pieces])
    grounds = np.split(base(every), sizes)
    layers = list({id(w.layer): w.layer for w in pieces}.values())
    groups = [
        [i for i, w in enumerate(pieces) if w.layer is layer]
        for layer in layers
    ]
    queries = []
    for layer, mine in zip(layers, groups, strict=True):
        points = np.vstack([pieces[i].points for i in mine])
        ground = np.concatenate([grounds[i] for i in mine])
        queries.append((layer.areas, points, ground, layer.on_deck(points)))
    found = layer_heights(queries)
    for mine, heights in zip(groups, found, strict=True):
        ends = np.cumsum([pieces[i].points.shape[0] for i in mine])[:-1]
        for i, h in zip(mine, np.split(heights, ends), strict=True):
            pieces[i].heights = h


def _payload(
    frame: LocalFrame, anchor: np.ndarray, welded: list[_Welded]
) -> RoadPayload:
    """One site's payload of its layers' chunks."""
    plane = _Plane(frame, anchor)
    vertices, triangles, surfaces, lines, line_points = [], [], [], [], []
    for w in welded:
        triangles += [len(vertices) // 3 + i for i in w.triangles]
        corners, line_local = w.points[: w.corners], w.points[w.corners :]
        if corners.shape[0]:
            vertices += [
                float(x)
                for x in np.column_stack(
                    [plane.points(corners), w.heights[: w.corners]]
                ).ravel()
            ]
        if line_local.shape[0]:
            line_points += [
                float(x)
                for x in np.column_stack(
                    [plane.points(line_local), w.heights[w.corners :]]
                ).ravel()
            ]
        surfaces += w.surfaces
        lines += w.chunk.lines
    return RoadPayload(
        payload_version=ROAD_PAYLOAD_VERSION,
        anchor_x=float(plane.up[0]),
        anchor_y=float(plane.up[1]),
        anchor_z=float(plane.up[2]),
        vertices=vertices,
        triangles=triangles,
        surfaces=surfaces,
        line_points=line_points,
        line_sizes=[int(p.shape[0]) for _, p, _ in lines],
        line_kinds=[int(k) for k, _, _ in lines],
        line_alongs=[float(a) for _, _, a in lines],
    )
