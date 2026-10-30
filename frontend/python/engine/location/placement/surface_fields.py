"""Signed distance fields of a region's water and roads, and the terrain
heights and soft layer masks shaped from them.

Leaf tiles are 256 cells of about 0.6 m. The hard masks rasterized at 64
cells per leaf left stair-stepped shores and road edges, so roads and water
are painted from exact distances instead, anti-aliased over about a cell.
The distances are exact at every cell (field_kernels.py), a partition's
leaves computed together.
"""

from __future__ import annotations

import copy
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from engine.location.placement.field_kernels import (
    Buckets,
    Nearest,
    Segments,
    nearest,
)
from engine.location.placement.ground_kernels import (
    EDGE_SOFTNESS_M,
    ROAD_FLAT_FAR_M,
    SHORE_FLAT_FAR_M,
    relief_heights,
)
from engine.location.placement.models import SemanticKind
from engine.location.placement.noise import smoothstep
from engine.location.placement.road_network import _BLEND_M, WayField
from engine.location.placement.road_profiles import is_elevated, is_trail
from engine.pcg.domains.planet import FACE_BASIS, _faces_of
from engine.planar import Area

# Water deepens to this depth over this span from the shore. The ground under
# water stays at the water's level, so the water draws level; carving the bed
# drew a river as a trough sunk mid-stream. The depth only shades the water.
_WATER_DEPTH_M = 2.5
_DEPTH_SLOPE_M = 4.0

# Rivers flow at this speed mid-stream, slowing to still from this far inside
# their edge to this far outside it, so the flow reaches the painted bank.
_RIVER_SPEED_MPS = 0.8
_FLOW_CORE_M = 1.5
_FLOW_EDGE_M = 0.5

# Embankments under bridge ramps fall a meter per this many meters beside the
# road, and fade out over this much of a bank toward the water.
_EMBANKMENT_SLOPE = 0.5
_EMBANKMENT_BANK_M = 1.0
# Beside a ramp the earth bank rises at most this high; a taller ramp stands
# on retaining walls, so its bank does not bury the lots along it.
_EARTH_BANK_M = 1.5

# How far each field is read; beyond, it reads infinite, negative inside
# water, which everything drawn from it takes as far: relief fades back in
# from a shore over its flat and flattens swells toward a road over its,
# and a trail is only painted.
_WATER_REACH_M = SHORE_FLAT_FAR_M
_ROAD_REACH_M = ROAD_FLAT_FAR_M
_TRAIL_REACH_M = EDGE_SOFTNESS_M


def _ring_edges(rings: list[np.ndarray]) -> tuple[np.ndarray, np.ndarray]:
    starts, ends = [], []
    for ring in rings:
        closed = (
            ring
            if np.allclose(ring[0], ring[-1])
            else np.vstack([ring, ring[:1]])
        )
        starts.append(closed[:-1])
        ends.append(closed[1:])
    if not starts:
        empty = np.zeros((0, 2))
        return empty, empty
    return np.vstack(starts), np.vstack(ends)


def _polygon_edges(area: Area) -> tuple[np.ndarray, np.ndarray]:
    """The edges of every ring of `area`."""
    rings = area.rings()
    if not rings:
        empty = np.zeros((0, 2))
        return empty, empty
    return np.vstack([r[:-1] for r in rings]), np.vstack([r[1:] for r in rings])


@dataclass(frozen=True)
class LeafFields:
    """A leaf's fields at its cells, u fastest."""

    water: np.ndarray
    road: np.ndarray
    trail: np.ndarray
    embankment: np.ndarray
    flow: np.ndarray


class SurfaceFields:
    """Signed distances to a region's water and roads, negative inside.

    Built once per bake from all of the region's features, so every leaf it
    serves sees the same shores and roads as far beyond it as it reads them.
    """

    def __init__(self, region, road_safety_margin: float):
        # The placement buffer keeps props off a road's shoulder; the road is
        # painted at its width, its sidewalks included.
        def segments(keep) -> Segments:
            starts, ends, buffers = region.line_segments(
                SemanticKind.ROAD, keep
            )
            return Segments(
                starts, ends, np.maximum(buffers - road_safety_margin, 0.5)
            )

        self._roads = segments(
            lambda semantic: (
                not is_trail(semantic.feature.tags)
                and not is_elevated(semantic.feature.tags)
            )
        )
        self._trails = segments(
            lambda semantic: is_trail(semantic.feature.tags)
        )
        line_starts, line_ends, line_buffers = region.line_segments(
            SemanticKind.WATER
        )
        self._waterways = Segments(
            line_starts,
            line_ends,
            np.maximum(line_buffers - road_safety_margin, 0.5),
        )
        # Rings, so a signed set: inside is where a ray crosses them oddly.
        starts, ends = _ring_edges(region.rings_for_kind(SemanticKind.WATER))
        self._shores = Segments(starts, ends, np.zeros(starts.shape[0]))
        self._pavement: Segments | None = None
        self._way_lift: WayField | None = None
        self._ramps: Segments | None = None
        self._ramp_lifts: np.ndarray | None = None

    def with_roads(self, areas) -> SurfaceFields:
        """These fields with `areas` attached, these left as they are."""
        out = copy.copy(self)
        out.attach_roads(areas)
        return out

    def attach_roads(self, areas) -> None:
        """Paints pavement from `areas` (road_areas.py), the ground the road
        meshes cover, instead of buffers around the highways' centre lines,
        and raises the ground under bridge ramps by their lift. Only the
        ground layer is painted and banked: elevated decks stand on piers."""
        starts, ends = _polygon_edges(areas.pavement)
        self._pavement = Segments(starts, ends, np.zeros(starts.shape[0]))
        # The same lift the road meshes stand on (road_areas.py's heights).
        ground = [areas.network.ways[i] for i in areas.ways]
        self._way_lift = (
            WayField(ground, [w.lift for w in ground]) if ground else None
        )
        a, b, lifts, reach = [], [], [], []
        for way in ground:
            if not np.any(way.lift > 0.0):
                continue
            a.append(way.points[:-1])
            b.append(way.points[1:])
            lifts.append(np.column_stack([way.lift[:-1], way.lift[1:]]))
            sidewalk = way.profile.sidewalk_left or way.profile.sidewalk_right
            reach.append(
                np.full(
                    way.points.shape[0] - 1,
                    way.profile.reach if sidewalk else way.profile.half_width,
                )
            )
        if a:
            self._ramps = Segments(
                np.vstack(a), np.vstack(b), np.concatenate(reach)
            )
            self._ramp_lifts = np.vstack(lifts)
        else:
            self._ramps = self._ramp_lifts = None

    def _road_set(self) -> tuple[Segments, bool]:
        """Paved roads and paths: the pavement's rings once attached, else
        the highways' centre lines at their buffers."""
        if self._pavement is None:
            return self._roads, False
        return self._pavement, True

    def _banks_ramps(self) -> bool:
        return self._ramps is not None and self._way_lift is not None

    def road(self, points: np.ndarray) -> np.ndarray:
        """Paved roads and paths."""
        segments, signed = self._road_set()
        return _at(points, segments, _ROAD_REACH_M, signed).distance

    def trail(self, points: np.ndarray) -> np.ndarray:
        """Tracks and paths of earth."""
        return _at(points, self._trails, _TRAIL_REACH_M, False).distance

    def water(self, points: np.ndarray) -> np.ndarray:
        buckets = Buckets.scatter(points)
        (shore,) = nearest([(buckets, self._shores)], _WATER_REACH_M, True)
        (way,) = nearest([(buckets, self._waterways)], _WATER_REACH_M, False)
        return np.minimum(shore.distance, way.distance)

    def flow(self, points: np.ndarray) -> np.ndarray:
        """The water's velocity at `points` in meters per second, (n, 2) in
        the points' frame: along the nearest waterway, which OSM draws
        downstream, fastest mid-stream. Lakes and land are still."""
        return self._flow(_at(points, self._waterways, _FLOW_EDGE_M, False))

    def _flow(self, waterway: Nearest) -> np.ndarray:
        velocity = np.zeros((waterway.distance.shape[0], 2))
        inside = (waterway.segment >= 0) & (waterway.distance < _FLOW_EDGE_M)
        if not np.any(inside):
            return velocity
        segment = waterway.segment[inside]
        along = self._waterways.ends[segment] - self._waterways.starts[segment]
        along /= np.maximum(np.linalg.norm(along, axis=1, keepdims=True), 1e-9)
        # Distance is negative inside, deepest mid-stream.
        speed = _RIVER_SPEED_MPS * smoothstep(
            _FLOW_EDGE_M, -_FLOW_CORE_M, waterway.distance[inside]
        )
        velocity[inside] = along * speed[:, None]
        return velocity

    def _ramp_reach(self) -> float:
        """How near a ramp the ground may rise: its lift blends into the
        pavement within `_BLEND_M` of its centre line, which lies its reach
        in from where its distance is taken, and its bank falls to nothing
        inside that."""
        return max(
            _BLEND_M - float(self._ramps.offsets.min()),
            _EARTH_BANK_M / _EMBANKMENT_SLOPE,
        )

    def _embankment(
        self,
        points: np.ndarray,
        road: np.ndarray,
        water: np.ndarray,
        ramp: Nearest,
        lift: np.ndarray,
    ) -> np.ndarray:
        """How far the ground at `points`, whose road, water and ramp fields
        these are, rises to carry bridge ramps: by the nearest way's lift
        under a road, `lift` at the points with `road <= 0`, falling away at
        `_EMBANKMENT_SLOPE` beside a ramp, and not at all over water, which a
        deck spans instead."""
        out = np.zeros(points.shape[0])
        inside = road <= 0.0
        out[inside] = lift
        beside = ~inside & (ramp.segment >= 0)
        if np.any(beside):
            s = ramp.segment[beside]
            a = self._ramps.starts[s]
            ab = self._ramps.ends[s] - a
            t = np.clip(
                np.einsum("ij,ij->i", points[beside] - a, ab)
                / np.maximum(np.einsum("ij,ij->i", ab, ab), 1e-12),
                0.0,
                1.0,
            )
            lifts = self._ramp_lifts[s]
            bank = np.minimum(
                lifts[:, 0] + (lifts[:, 1] - lifts[:, 0]) * t, _EARTH_BANK_M
            )
            out[beside] = np.maximum(
                bank
                - np.maximum(ramp.distance[beside], 0.0) * _EMBANKMENT_SLOPE,
                0.0,
            )
        return out * smoothstep(0.0, _EMBANKMENT_BANK_M, water)

    def leaf(self, cells: np.ndarray, resolution: int) -> LeafFields:
        """The fields at a leaf's cell centers `cells` (u fastest,
        `resolution` square)."""
        return leaf_fields([self], [cells], resolution)[0]


def _at(
    points: np.ndarray, segments: Segments, reach: float, signed: bool
) -> Nearest:
    (out,) = nearest([(Buckets.scatter(points), segments)], reach, signed)
    return out


def leaf_fields(
    fields: Sequence[SurfaceFields],
    cells: Sequence[np.ndarray],
    resolution: int,
) -> list[LeafFields]:
    """Each leaf's fields at its cell centers `cells[i]` (u fastest,
    `resolution` square) from `fields[i]`, every leaf in one pass of the
    kernels per field."""
    buckets = [Buckets.grid(c, resolution) for c in cells]
    count = len(buckets)

    def each(
        members, segments_of, reach, signed, segments=False
    ) -> dict[int, Nearest]:
        found = nearest(
            [(buckets[i], segments_of(fields[i])) for i in members],
            reach,
            signed,
            segments,
        )
        return dict(zip(members, found, strict=True))

    paved = [i for i in range(count) if fields[i]._pavement is not None]
    unpaved = [i for i in range(count) if fields[i]._pavement is None]
    road = {
        **each(paved, lambda f: f._pavement, _ROAD_REACH_M, True),
        **each(unpaved, lambda f: f._roads, _ROAD_REACH_M, False),
    }
    everyone = list(range(count))
    trail = each(everyone, lambda f: f._trails, _TRAIL_REACH_M, False)
    shore = each(everyone, lambda f: f._shores, _WATER_REACH_M, True)
    waterway = each(
        everyone, lambda f: f._waterways, _WATER_REACH_M, False, True
    )
    water = {
        i: np.minimum(shore[i].distance, waterway[i].distance) for i in everyone
    }
    ramped = [i for i in everyone if fields[i]._banks_ramps()]
    ramp = each(
        ramped,
        lambda f: f._ramps,
        max((fields[i]._ramp_reach() for i in ramped), default=0.0),
        False,
        True,
    )
    near = {i: ramp[i].distance <= fields[i]._ramp_reach() for i in ramped}
    under = {i: near[i] & (road[i].distance <= 0.0) for i in ramped}
    lifts = dict(
        zip(
            ramped,
            WayField.read(
                [(fields[i]._way_lift, cells[i][under[i]]) for i in ramped]
            ),
            strict=True,
        )
    )
    out = []
    for i in everyone:
        f, points = fields[i], cells[i]
        embankment = np.zeros(points.shape[0])
        if i in ramp and np.any(near[i]):
            mine = near[i]
            embankment[mine] = f._embankment(
                points[mine],
                road[i].distance[mine],
                water[i][mine],
                Nearest(ramp[i].distance[mine], ramp[i].segment[mine]),
                lifts[i],
            )
        velocity = np.zeros((points.shape[0], 2))
        wet = water[i] < _FLOW_EDGE_M
        if np.any(wet):
            velocity[wet] = f._flow(
                Nearest(waterway[i].distance[wet], waterway[i].segment[wet])
            )
        out.append(
            LeafFields(
                water[i],
                road[i].distance,
                trail[i].distance,
                embankment,
                velocity,
            )
        )
    return out


def coverage(signed: np.ndarray) -> np.ndarray:
    """The share of a cell a signed distance field's inside covers."""
    return 1.0 - smoothstep(-EDGE_SOFTNESS_M, EDGE_SOFTNESS_M, signed)


# landscape.h's terrain_still_flow, terrain_max_flow_speed and
# terrain_max_water_depth.
_STILL_FLOW = 128
_MAX_FLOW_SPEED_MPS = 2.0
_MAX_WATER_DEPTH_M = 4.0


def water_depth(water: np.ndarray) -> np.ndarray:
    """The water's depth in meters below its surface from its signed
    distance field, 0 on land."""
    return _WATER_DEPTH_M * smoothstep(0.0, _DEPTH_SLOPE_M, -water)


def encode_water(
    velocity: np.ndarray,
    depth: np.ndarray,
    cell_en: np.ndarray,
    resolution: int,
    cell_m: float,
) -> np.ndarray:
    """A leaf's `TerrainTile::water` from the velocities and depths at its
    cell centers `cell_en` (u fastest), (3, cells), or (0, 0) where it is all
    dry.

    The patch scrolls water along its layer uv, the face's a and b axes in
    face meters, so velocities turn from the local frame into them by the
    leaf's mean step between neighbouring cell centers.
    """
    if not np.any(velocity) and not np.any(depth):
        return np.zeros((0, 0), np.uint8)
    grid = cell_en.reshape(resolution, resolution, 2)
    step_u = (grid[:, 1:] - grid[:, :-1]).reshape(-1, 2).mean(axis=0)
    step_v = (grid[1:, :] - grid[:-1, :]).reshape(-1, 2).mean(axis=0)
    # Columns: the local displacement of one cell along u and along v.
    cells_per_meter = np.linalg.inv(np.column_stack([step_u, step_v]))
    face = velocity @ cells_per_meter.T * cell_m
    flow = _STILL_FLOW + 127.0 * np.clip(face / _MAX_FLOW_SPEED_MPS, -1.0, 1.0)
    coded_depth = 255.0 * np.clip(depth / _MAX_WATER_DEPTH_M, 0.0, 1.0)
    coded = np.rint(np.column_stack([flow, coded_depth]))
    return np.asfortranarray(coded.T.astype(np.uint8))


def base_relief(frame, fields: SurfaceFields, en: np.ndarray) -> np.ndarray:
    """The ground's height at local points `en` under a road, its swells
    flattened: what `relief_heights` gives the leaf cells there, so road
    meshes stand on the terrain the bake raises."""
    en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
    out = np.zeros(en.shape[0], np.float32)
    if en.shape[0] == 0:
        return out
    r = frame.radius_m
    lifted = (
        en @ frame.basis[:, :2].T
        + np.sqrt(r * r - np.sum(en * en, axis=1))[:, None] * frame.up
    )
    directions = lifted / r
    water = fields.water(en)
    faces = _faces_of(directions)
    masks, queries = [], []
    for fid in np.unique(faces):
        mine = faces == fid
        u_dir, v_dir, normal = FACE_BASIS[fid]
        d = directions[mine]
        k = d @ normal
        # Face meters, as `face_meters` lays a face's [-1, 1] over 2 radii.
        x = (d @ u_dir / k + 1.0) * r
        y = (d @ v_dir / k + 1.0) * r
        masks.append(mine)
        queries.append((x, y, int(fid), water[mine], np.full(x.shape[0], -1.0)))
    for mine, heights in zip(masks, relief_heights(queries), strict=True):
        out[mine] = heights
    return out
