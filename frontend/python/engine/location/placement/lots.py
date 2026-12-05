"""Gardens around houses, and houses along residential streets OSM leaves
empty.

A lot is a rectangle in its house's ring frame (x along the heading, y to its
left) that the client's grammar dresses: fences or hedges along its fenced
sides, a gate and path from the front door, beds, shrubs, a mailbox, bins and
a tree (Vernon/pcg/mesh/building_mesh.cpp, dressLot). The server only decides
where the lot reaches; the door bay and every prop are the client's, so the
path always meets the door the facade grew.

A lot is cut back from roads, water, the partition's edge and earlier
buildings and lots, then registered as a footprint so the scatter that runs
after it keeps out of gardens.
"""

from __future__ import annotations

import dataclasses
from collections.abc import Callable
from enum import IntEnum

import numpy as np

from engine.location.placement.buildings import (
    BUILDING_ARCHETYPE,
    NO_FRONT,
    BuildingKind,
    house_ring,
    house_seed,
    plan_building,
)
from engine.location.placement.footprint import (
    PlacementContext,
    register_mesh,
)
from engine.location.placement.geometry import (
    _points_in_polygon,
    _points_near_segments,
)
from engine.location.placement.models import (
    MeshFootprint,
    PlacedMesh,
    SemanticKind,
)

LOT_LABEL = "lot"
# Outward normals of the lot's sides in the ring frame, in fence_sides' bit
# order: min y, max x, max y, min x.
SIDE_NORMALS = np.array([[0.0, -1.0], [1.0, 0.0], [0.0, 1.0], [-1.0, 0.0]])
# Which corner's coordinate each side's edge is.
_SIDE_EDGES = (("lo", 1), ("hi", 0), ("hi", 1), ("lo", 0))
ALL_SIDES = 0b1111
# The street side keeps room for the door's steps, a path and the gate; the
# other sides may shrink to a strip beside the wall.
MIN_FRONT_M = 2.2
MIN_SIDE_M = 0.4
# Blocked samples are this far apart across the lot, and the fence keeps this
# far off water's buffered edge and a road's paved edge: a front fence lines
# the pavement, inside the margin scattered props keep from roads.
SAMPLE_M = 1.0
BLOCKER_GAP_M = 0.4
VERGE_M = 0.6
# Room kept between a lot and another building's walls; neighbouring lots
# share their boundary.
BUILDING_GAP_M = 1.2
OTHER_GAP_M = 0.4
# Streets that houses face; service roads, tracks and footways do not get a
# row of houses. Residential streets get them wherever no other region claims
# the frontage, since OSM often leaves the landuse around them untagged; the
# others only inside residential landuse.
HOUSING_HIGHWAYS = frozenset({"residential", "living_street"})
FRONTAGE_HIGHWAYS = HOUSING_HIGHWAYS | {"unclassified", "tertiary", "secondary"}
# A cottage looks lost beside a block of flats or a school: no infill house
# within this reach of a building whose footprint box is larger than this.
LARGE_BUILDING_M2 = 200.0
LARGE_BUILDING_REACH_M = 30.0


class LotFence(IntEnum):
    NONE = 0
    PICKET = 1
    HEDGE = 2


def _frame(yaw: float) -> tuple[np.ndarray, np.ndarray]:
    return (
        np.array([np.cos(yaw), np.sin(yaw)]),
        np.array([-np.sin(yaw), np.cos(yaw)]),
    )


def _to_local(points: np.ndarray, center: np.ndarray, yaw: float) -> np.ndarray:
    axis, side = _frame(yaw)
    rel = np.asarray(points, dtype=np.float64).reshape(-1, 2) - center
    return np.column_stack([rel @ axis, rel @ side])


def _to_world(points: np.ndarray, center: np.ndarray, yaw: float) -> np.ndarray:
    axis, side = _frame(yaw)
    local = np.asarray(points, dtype=np.float64).reshape(-1, 2)
    return center + local[:, :1] * axis + local[:, 1:] * side


def front_side(ring: np.ndarray, front: int) -> int:
    """The lot side whose normal is nearest the front edge's outward normal;
    side 0 when the house has no front."""
    if front == NO_FRONT or front >= len(ring):
        return 0
    d = ring[(front + 1) % len(ring)] - ring[front]
    out = np.array([d[1], -d[0]])
    return int(np.argmax(SIDE_NORMALS @ out))


def _min_margins(front: int) -> np.ndarray:
    margins = np.full(4, MIN_SIDE_M)
    margins[front] = MIN_FRONT_M
    return margins


def _cut_options(
    lo: np.ndarray,
    hi: np.ndarray,
    house_lo: np.ndarray,
    house_hi: np.ndarray,
    box_lo: np.ndarray,
    box_hi: np.ndarray,
    min_margins: np.ndarray,
) -> list[tuple[float, int, float]]:
    """(area lost, side, new edge) for each side that can move to leave the
    box outside the lot without coming nearer the house than its margin."""
    width, depth = hi - lo
    options = []
    edge = box_hi[1]
    if edge <= house_lo[1] - min_margins[0]:
        options.append(((edge - lo[1]) * width, 0, edge))
    edge = box_lo[0]
    if edge >= house_hi[0] + min_margins[1]:
        options.append(((hi[0] - edge) * depth, 1, edge))
    edge = box_lo[1]
    if edge >= house_hi[1] + min_margins[2]:
        options.append(((hi[1] - edge) * width, 2, edge))
    edge = box_hi[0]
    if edge <= house_lo[0] - min_margins[3]:
        options.append(((edge - lo[0]) * depth, 3, edge))
    return options


def cut_lot(
    lo: np.ndarray,
    hi: np.ndarray,
    house_lo: np.ndarray,
    house_hi: np.ndarray,
    boxes: list[tuple[np.ndarray, np.ndarray]],
    min_margins: np.ndarray,
) -> tuple[np.ndarray, np.ndarray] | None:
    """The lot `lo`..`hi` moved in, side by side, until none of `boxes` (each
    already grown by its gap) reaches into it. None when a box cannot be cut
    away without crowding the house.

    A box beside the house's extent can only be cut away by the side it faces,
    so those go first: a road along the street side then trims the front,
    rather than its first sample at a corner trimming a side and the front
    being trimmed anyway.
    """
    lo = lo.astype(np.float64).copy()
    hi = hi.astype(np.float64).copy()
    pending = list(range(len(boxes)))
    for forced_only in (True, False):
        progress = True
        while progress:
            progress = False
            for index in list(pending):
                box_lo, box_hi = boxes[index]
                if np.any(box_hi <= lo) or np.any(box_lo >= hi):
                    pending.remove(index)
                    continue
                options = _cut_options(
                    lo, hi, house_lo, house_hi, box_lo, box_hi, min_margins
                )
                if not options:
                    return None
                if forced_only and len(options) > 1:
                    continue
                _, side, edge = min(options)
                bound, axis = _SIDE_EDGES[side]
                (lo if bound == "lo" else hi)[axis] = edge
                pending.remove(index)
                progress = True
    return lo, hi


def _lot_footprint(
    center: np.ndarray, yaw: float, lo: np.ndarray, hi: np.ndarray
) -> MeshFootprint:
    size = hi - lo
    return MeshFootprint(
        label=LOT_LABEL,
        center=_to_world(0.5 * (lo + hi), center, yaw)[0],
        radius=float(0.5 * np.hypot(*size)),
        yaw=float(yaw),
        box_size=size.astype(np.float64),
    )


def _box_of(
    footprint: MeshFootprint, center: np.ndarray, yaw: float, gap: float
) -> tuple[np.ndarray, np.ndarray]:
    if footprint.box_size is not None:
        axis, side = _frame(footprint.yaw)
        half = 0.5 * footprint.box_size
        corners = np.array(
            [
                footprint.center + axis * sx * half[0] + side * sy * half[1]
                for sx, sy in ((1, 1), (1, -1), (-1, -1), (-1, 1))
            ]
        )
        local = _to_local(corners, center, yaw)
        return local.min(axis=0) - gap, local.max(axis=0) + gap
    local = _to_local(footprint.center, center, yaw)[0]
    reach = footprint.radius + gap
    return local - reach, local + reach


class LotPlanner:
    """Plans lots one house at a time, each kept clear of what came before:
    roads and water, the partition's edge, buildings and earlier lots."""

    def __init__(self, ctx: PlacementContext):
        self.ctx = ctx
        self.water = ctx.region.selection([SemanticKind.WATER])
        self.road_starts, self.road_ends, buffers = ctx.region.line_segments(
            SemanticKind.ROAD
        )
        self.road_reach = (
            np.maximum(buffers - ctx.cfg.road_safety_margin, 0.5) + VERGE_M
        )
        clip = ctx.region.generic_region.ring
        self.clip = clip if clip is not None and clip.shape[0] >= 3 else None

    def _blocked(self, points: np.ndarray) -> np.ndarray:
        blocked = self.ctx.region.exclude_selected(points, self.water)
        if len(self.road_starts) > 0:
            lo, hi = points.min(axis=0), points.max(axis=0)
            reach = float(self.road_reach.max())
            near = np.all(
                (np.maximum(self.road_starts, self.road_ends) >= lo - reach)
                & (np.minimum(self.road_starts, self.road_ends) <= hi + reach),
                axis=1,
            )
            if near.any():
                blocked |= _points_near_segments(
                    points,
                    self.road_starts[near],
                    self.road_ends[near],
                    self.road_reach[near],
                )
        if self.ctx.clip_bounds is not None:
            lo, hi = self.ctx.clip_bounds
            blocked |= np.any((points < lo) | (points > hi), axis=1)
        if self.clip is not None:
            blocked |= ~_points_in_polygon(points, self.clip)
        return blocked

    def plan(self, mesh: PlacedMesh) -> PlacedMesh:
        """`mesh` with a lot in its payload if it is a house there is room
        around, the lot registered as a footprint; `mesh` as it was if not."""
        payload = mesh.payload
        if (
            mesh.archetype != BUILDING_ARCHETYPE
            or payload is None
            or payload.kind != int(BuildingKind.HOUSE)
        ):
            return mesh
        center = np.asarray(mesh.center, dtype=np.float64)
        yaw = float(mesh.yaw)
        ring = np.asarray(payload.ring, dtype=np.float64).reshape(-1, 2)
        house_lo, house_hi = ring.min(axis=0), ring.max(axis=0)
        front = front_side(ring, payload.front)
        rng = np.random.default_rng(int(payload.seed) ^ 0x6C6F74)
        margins = rng.uniform(2.5, 4.0, size=4)
        margins[front] = rng.uniform(4.5, 6.5)
        margins[(front + 2) % 4] = rng.uniform(5.0, 8.0)
        lo = house_lo - margins[[3, 0]]
        hi = house_hi + margins[[1, 2]]
        min_margins = _min_margins(front)

        boxes: list[tuple[np.ndarray, np.ndarray]] = []
        neighbours: list[bool] = []
        count = np.maximum(np.ceil((hi - lo) / SAMPLE_M).astype(int) + 1, 2)
        xs, ys = np.meshgrid(
            np.linspace(lo[0], hi[0], count[0]),
            np.linspace(lo[1], hi[1], count[1]),
        )
        samples = np.column_stack([xs.ravel(), ys.ravel()])
        # Samples within the walls cannot be fenced off; a house the road's
        # buffer reaches loses that side of its lot instead.
        outside = np.any((samples < house_lo) | (samples > house_hi), axis=1)
        samples = samples[outside]
        blocked = samples[self._blocked(_to_world(samples, center, yaw))]
        for point in blocked:
            boxes.append((point - BLOCKER_GAP_M, point + BLOCKER_GAP_M))
            neighbours.append(False)
        query = _lot_footprint(center, yaw, lo, hi)
        if self.ctx.claims.count > 0:
            for placed in self.ctx.claims.overlapping(query):
                if placed.label == "building" and np.allclose(
                    placed.center, center
                ):
                    continue
                gap = (
                    BUILDING_GAP_M
                    if placed.label == "building"
                    else 0.0
                    if placed.label == LOT_LABEL
                    else OTHER_GAP_M
                )
                boxes.append(_box_of(placed, center, yaw, gap))
                neighbours.append(placed.label == LOT_LABEL)

        cut = cut_lot(lo, hi, house_lo, house_hi, boxes, min_margins)
        if cut is None:
            return mesh
        lo, hi = cut
        # A side up against a neighbour's lot leaves the fence to it.
        sides = ALL_SIDES
        for (box_lo, box_hi), neighbour in zip(boxes, neighbours, strict=True):
            if not neighbour:
                continue
            for side in range(4):
                axis = 1 if side in (0, 2) else 0
                edge = lo[axis] if side in (0, 3) else hi[axis]
                facing = box_hi[axis] if side in (0, 3) else box_lo[axis]
                other = 1 - axis
                overlaps = (
                    box_hi[other] > lo[other] and box_lo[other] < hi[other]
                )
                if overlaps and abs(edge - facing) < 0.05:
                    sides &= ~(1 << side)
        style = rng.random()
        if style < 0.4:
            front_fence, rest_fence = LotFence.PICKET, LotFence.PICKET
        elif style < 0.65:
            front_fence, rest_fence = LotFence.HEDGE, LotFence.HEDGE
        else:
            front_fence, rest_fence = LotFence.PICKET, LotFence.HEDGE
        self.ctx.claims.reserve(_lot_footprint(center, yaw, lo, hi))
        lot = np.array([lo[0], lo[1], hi[0], hi[1]], dtype=np.float32)
        return dataclasses.replace(
            mesh,
            payload=dataclasses.replace(
                payload,
                lot=[float(v) for v in lot],
                front_fence=int(front_fence),
                rest_fence=int(rest_fence),
                fence_sides=int(sides),
            ),
        )


def _owns(ctx: PlacementContext, center: np.ndarray) -> bool:
    if ctx.clip_bounds is not None:
        lo, hi = ctx.clip_bounds
        if np.any(center < lo) or np.any(center >= hi):
            return False
    generic = ctx.region.generic_region
    if generic.ring is not None and generic.ring.shape[0] >= 3:
        return bool(ctx.region.inside(center, generic)[0])
    return True


def _near_large_building(ctx: PlacementContext, center: np.ndarray) -> bool:
    if ctx.claims.count == 0:
        return False
    reach = MeshFootprint(
        label="", center=center, radius=LARGE_BUILDING_REACH_M, yaw=0.0
    )
    return any(
        placed.label == "building"
        and placed.box_size is not None
        and float(np.prod(placed.box_size)) > LARGE_BUILDING_M2
        for placed in ctx.claims.overlapping(reach)
    )


def infill_residential_houses(
    ctx: PlacementContext, planner: LotPlanner
) -> list[PlacedMesh]:
    """Houses with lots along both sides of residential streets, and of
    bigger streets through residential landuse, wherever the frontage is
    free: clear of every other region and of the buildings and lots placed
    already. Each faces its street, set back behind a front garden. As many
    as `ctx.claims` have budget for.
    """
    if ctx.claims.full:
        return []
    residential = ctx.region.selection([SemanticKind.RESIDENTIAL])
    others = ctx.region.selection([SemanticKind.RESIDENTIAL], but=True)
    streets = [
        semantic
        for semantic in ctx.region.regions_of_kind(SemanticKind.ROAD)
        if semantic.line is not None
        and str(semantic.feature.tags.get("highway", "")) in FRONTAGE_HIGHWAYS
    ]

    def in_residential(point: np.ndarray) -> bool:
        return bool(ctx.region.exclude_selected(point, residential)[0])

    houses: list[PlacedMesh] = []
    for street in streets:
        housing = (
            str(street.feature.tags.get("highway", "")) in HOUSING_HIGHWAYS
        )
        needs_landuse = None if housing else in_residential
        line = street.line
        for a, b in zip(line[:-1], line[1:], strict=True):
            length = float(np.linalg.norm(b - a))
            if length < 10.0:
                continue
            along = (b - a) / length
            left = np.array([-along[1], along[0]])
            for hand in (1.0, -1.0):
                t = 4.0
                # Checked before each house: its lot is reserved before the
                # house claims, so a spent budget must stop it first.
                while t < length - 4.0 and not ctx.claims.full:
                    placed = _try_frontage_house(
                        ctx,
                        planner,
                        a + along * t,
                        along * hand,
                        left * hand,
                        float(street.buffer),
                        others,
                        needs_landuse,
                        line[:-1],
                        line[1:],
                    )
                    if placed is None:
                        t += 3.0
                        continue
                    house, frontage = placed
                    houses.append(house)
                    # The next house stands a garden's width past this one.
                    t += (
                        frontage
                        + 6.0
                        + 3.0 * ((house.payload.seed >> 5) & 0xFF) / 255.0
                    )
    return houses


def _try_frontage_house(
    ctx: PlacementContext,
    planner: LotPlanner,
    at: np.ndarray,
    along: np.ndarray,
    away: np.ndarray,
    road_buffer: float,
    others: np.ndarray,
    in_residential: Callable[[np.ndarray], bool] | None,
    street_starts: np.ndarray,
    street_ends: np.ndarray,
) -> tuple[PlacedMesh, float] | None:
    """A house facing the street at `at`, its front `away` from it behind a
    front garden, and how much of the street it fronts; None where the
    frontage is not free. Its front is the edge facing that street, even with
    a track or another road nearer one of its sides."""
    probe = at + away * (road_buffer + 9.0)
    seed = house_seed(probe)
    scale = 0.95 + 0.2 * ((seed >> 9) & 0xFF) / 255.0
    setback = 3.5 + 2.0 * ((seed >> 17) & 0xFF) / 255.0
    # Facing the street: the house's left is `away`, so the street is on its
    # front side (min y) and an L's wing runs out behind.
    yaw = float(np.arctan2(along[1], along[0]))
    local = house_ring(np.zeros(2), 0.0, scale, seed)
    center = at + away * (road_buffer + setback - float(local[:, 1].min()))
    if not _owns(ctx, center):
        return None
    if in_residential is not None and not in_residential(center):
        return None
    if _near_large_building(ctx, center):
        return None
    ring = house_ring(center, yaw, scale, seed)
    lo, hi = local.min(axis=0) - 1.0, local.max(axis=0) + 1.0
    xs, ys = np.meshgrid(
        np.arange(lo[0], hi[0] + 1e-9, 1.0), np.arange(lo[1], hi[1] + 1e-9, 1.0)
    )
    grid = _to_world(np.column_stack([xs.ravel(), ys.ravel()]), center, yaw)
    if ctx.region.exclude_selected(grid, others).any():
        return None
    plan = plan_building(
        ring, {"building": "house"}, seed, street_starts, street_ends
    )
    if plan is None:
        return None
    mesh = PlacedMesh(
        label="building",
        center=plan.center,
        size_scale=1.0,
        yaw=plan.yaw,
        archetype=BUILDING_ARCHETYPE,
        payload=plan.payload,
    )
    size = np.array([plan.length, plan.width]) + 1.0
    footprint = MeshFootprint(
        label="building",
        center=np.asarray(plan.center, dtype=np.float64),
        radius=float(0.5 * np.hypot(*size)),
        yaw=float(plan.yaw),
        box_size=size,
    )
    if ctx.claims.overlaps(footprint):
        return None
    # A house of its own making stands only with its garden.
    dressed = planner.plan(mesh)
    if not dressed.payload.lot:
        return None
    register_mesh(ctx, dressed, footprint)
    return dressed, float(np.ptp(local[:, 0]))
