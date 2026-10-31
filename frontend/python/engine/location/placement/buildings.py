"""OSM building footprints as the payloads the client's facade grammar grows
(Vernon/pcg/mesh/building_mesh.h): the footprint around its center along its
long axis, what the building is, how tall, its roof and its street side.

No `from __future__ import annotations` here: `Serialization` dispatches on
the real field types, and string annotations would break it.
"""

from dataclasses import dataclass, field
from enum import IntEnum
from typing import Any

import numpy as np

from engine.utils.serialization import F32, I32, U8, U32, Serialization

from .geometry import _min_area_rect, _segment_distances
from .models import PlacedMesh

BUILDING_ARCHETYPE = "building"
# Theme assets that only mark where a house stands; a procedural house grows
# there instead of the asset.
HOUSE_STAND_INS = frozenset({"simple_cottage"})
# building_mesh.h's building_payload_version; the client rejects others.
BUILDING_PAYLOAD_VERSION = 2
NO_FRONT = 255
# A footprint keeps at most this many points after simplification, so its
# front edge index fits a byte below NO_FRONT.
MAX_POINTS = 64
# Footprint points closer than this to the line through their neighbours go;
# OSM traces carry jitter the facade grammar would turn into slivers.
SIMPLIFY_M = 0.3
# A street farther than this from every edge leaves the longest edge as front.
FRONT_REACH_M = 60.0


class BuildingKind(IntEnum):
    HOUSE = 0
    APARTMENTS = 1
    CIVIC = 2
    GREENHOUSE = 3
    SHED = 4


class RoofKind(IntEnum):
    FLAT = 0
    GABLED = 1
    HIPPED = 2
    SPANS = 3


@Serialization.register(BUILDING_ARCHETYPE)
@dataclass(frozen=True)
class BuildingPayload:
    payload_version: I32
    kind: U8
    levels: U8
    roof: U8
    # The edge from ring point `front` to the next faces the street;
    # NO_FRONT when none does.
    front: U8
    seed: U32
    # x0, y0, x1, y1, ...: counterclockwise, meters along the heading (the
    # footprint's long axis) and to its left, around the site's center.
    ring: list[F32]
    # A house's garden, in the ring's frame: x0, y0, x1, y1 of the rectangle
    # the client dresses (lots.py), or empty for none.
    lot: list[F32] = field(default_factory=list)
    # LotFence values along the lot's street side and its other sides.
    front_fence: U8 = 0
    rest_fence: U8 = 0
    # Bit i fences side i: min y, max x, max y, min x.
    fence_sides: U8 = 0


_KINDS = {
    BuildingKind.HOUSE: {
        "house",
        "detached",
        "semidetached_house",
        "terrace",
        "bungalow",
        "villa",
        "farm",
        "cabin",
        "static_caravan",
    },
    BuildingKind.APARTMENTS: {"apartments", "dormitory", "flats", "hotel"},
    BuildingKind.GREENHOUSE: {"greenhouse", "glasshouse"},
    BuildingKind.SHED: {
        "shed",
        "garage",
        "garages",
        "hut",
        "barn",
        "farm_auxiliary",
        "carport",
        "roof",
        "kiosk",
        "toilets",
        "service",
        "storage_tank",
        "warehouse",
        "industrial",
    },
    BuildingKind.CIVIC: {
        "commercial",
        "retail",
        "office",
        "school",
        "kindergarten",
        "public",
        "civic",
        "hospital",
        "church",
        "chapel",
        "temple",
        "mosque",
        "university",
        "college",
        "supermarket",
        "government",
        "train_station",
        "sports_hall",
        "fire_station",
    },
}
_ROOF_SHAPES = {
    "flat": RoofKind.FLAT,
    "gabled": RoofKind.GABLED,
    "hipped": RoofKind.HIPPED,
    "pyramidal": RoofKind.HIPPED,
    "half-hipped": RoofKind.HIPPED,
}


def building_seed(osm_id: int) -> int:
    """SplitMix64 of the OSM id folded to 32 bits, the same in every process
    (Python's own hash is salted per run)."""
    mask = (1 << 64) - 1
    z = (int(osm_id) + 0x9E3779B97F4A7C15) & mask
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & mask
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & mask
    z ^= z >> 31
    return (z ^ (z >> 32)) & 0xFFFFFFFF


def building_kind(tags: dict[str, Any], area: float) -> BuildingKind:
    value = str(tags.get("building", "yes"))
    for kind, values in _KINDS.items():
        if value in values:
            return kind
    if value == "residential":
        return BuildingKind.HOUSE if area < 250.0 else BuildingKind.APARTMENTS
    if "amenity" in tags or "shop" in tags:
        return BuildingKind.CIVIC
    # Untyped buildings by size: sheds, houses, then blocks.
    if area < 40.0:
        return BuildingKind.SHED
    return BuildingKind.HOUSE if area < 250.0 else BuildingKind.CIVIC


def _tag_number(tags: dict[str, Any], key: str) -> float | None:
    try:
        return float(str(tags[key]).split(";")[0].replace("m", "").strip())
    except (KeyError, ValueError):
        return None


def building_levels(
    tags: dict[str, Any], kind: BuildingKind, area: float, seed: int
) -> int:
    """`building:levels`, else `height` over 3 m, else the kind's usual
    count, which apartments and civic buildings vary by seed and size."""
    levels = _tag_number(tags, "building:levels")
    if levels is None:
        height = _tag_number(tags, "height")
        levels = None if height is None else height / 3.0
    if levels is not None and levels >= 0.5:
        return int(np.clip(round(levels), 1, 12))
    if kind == BuildingKind.HOUSE:
        return 1 if area < 70.0 else 2
    if kind == BuildingKind.APARTMENTS:
        return 4 + seed % 3
    if kind == BuildingKind.CIVIC:
        return 2 + int(area > 800.0) + (seed >> 3) % 2
    return 1


def building_roof(
    tags: dict[str, Any], kind: BuildingKind, seed: int
) -> RoofKind:
    shape = _ROOF_SHAPES.get(str(tags.get("roof:shape", "")))
    if kind == BuildingKind.GREENHOUSE:
        return RoofKind.SPANS
    if shape is not None:
        return shape
    pick = (seed >> 8) % 4
    if kind == BuildingKind.HOUSE:
        return RoofKind.GABLED if pick < 2 else RoofKind.HIPPED
    if kind == BuildingKind.APARTMENTS:
        return RoofKind.HIPPED if pick == 0 else RoofKind.FLAT
    if kind == BuildingKind.SHED:
        return RoofKind.GABLED
    return RoofKind.FLAT


def clean_ring(ring: np.ndarray, tolerance: float = SIMPLIFY_M) -> np.ndarray:
    """`ring` open, counterclockwise and simplified: the point nearest the
    line through its neighbours goes while that is within `tolerance`, and
    until at most MAX_POINTS are left."""
    points = np.asarray(ring, dtype=np.float64).reshape(-1, 2)
    if len(points) > 1 and np.allclose(points[0], points[-1]):
        points = points[:-1]
    keep = np.ones(len(points), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(points, axis=0), axis=1) > 1e-6
    points = points[keep]
    area = 0.5 * np.sum(
        points[:, 0] * np.roll(points[:, 1], -1)
        - np.roll(points[:, 0], -1) * points[:, 1]
    )
    if area < 0.0:
        points = points[::-1]
    while len(points) > 3:
        prev = np.roll(points, 1, axis=0)
        succ = np.roll(points, -1, axis=0)
        base = succ - prev
        length = np.maximum(np.linalg.norm(base, axis=1), 1e-9)
        offset = (
            np.abs(
                base[:, 0] * (points[:, 1] - prev[:, 1])
                - base[:, 1] * (points[:, 0] - prev[:, 0])
            )
            / length
        )
        worst = int(np.argmin(offset))
        if offset[worst] > tolerance and len(points) <= MAX_POINTS:
            break
        points = np.delete(points, worst, axis=0)
    return points


def front_edge(
    ring: np.ndarray, road_starts: np.ndarray, road_ends: np.ndarray
) -> int:
    """The edge of counterclockwise `ring` whose outside lies nearest a road;
    the longest edge when no road is within FRONT_REACH_M."""
    edges = np.roll(ring, -1, axis=0) - ring
    lengths = np.linalg.norm(edges, axis=1)
    if len(road_starts) == 0:
        return int(np.argmax(lengths))
    outward = (
        np.column_stack([edges[:, 1], -edges[:, 0]])
        / np.maximum(lengths, 1e-9)[:, None]
    )
    probes = ring + 0.5 * edges + outward * 1.0
    distance = _segment_distances(probes, road_starts, road_ends)
    # Short edges (a bay window, a corner cut) do not take the entrance.
    distance = np.where(lengths >= 2.5, distance, np.inf)
    best = int(np.argmin(distance))
    if not np.isfinite(distance[best]) or distance[best] > FRONT_REACH_M:
        return int(np.argmax(lengths))
    return best


@dataclass(frozen=True)
class BuildingPlan:
    """A footprint ready to place: where its site stands and what it grows."""

    center: np.ndarray
    yaw: float
    length: float
    width: float
    payload: BuildingPayload


def plan_building(
    ring: np.ndarray,
    tags: dict[str, Any],
    osm_id: int,
    road_starts: np.ndarray,
    road_ends: np.ndarray,
) -> BuildingPlan | None:
    """The building on local-meter footprint `ring`; None when it is too
    degenerate to grow."""
    points = clean_ring(ring)
    if len(points) < 3:
        return None
    area = 0.5 * float(
        np.sum(
            points[:, 0] * np.roll(points[:, 1], -1)
            - np.roll(points[:, 0], -1) * points[:, 1]
        )
    )
    if area < 1.0:
        return None
    center, length, width, yaw = _min_area_rect(points)
    seed = building_seed(osm_id)
    kind = building_kind(tags, area)
    front = front_edge(points, road_starts, road_ends)
    c, s = np.cos(yaw), np.sin(yaw)
    rel = points - np.asarray(center)
    local = np.column_stack(
        [rel[:, 0] * c + rel[:, 1] * s, -rel[:, 0] * s + rel[:, 1] * c]
    )
    payload = BuildingPayload(
        payload_version=BUILDING_PAYLOAD_VERSION,
        kind=int(kind),
        levels=building_levels(tags, kind, area, seed),
        roof=int(building_roof(tags, kind, seed)),
        front=front,
        seed=seed,
        ring=[float(v) for v in local.astype(np.float32).ravel()],
    )
    return BuildingPlan(
        np.asarray(center, dtype=np.float64),
        float(yaw),
        float(length),
        float(width),
        payload,
    )


def grow_scattered_houses(
    meshes: list[PlacedMesh], road_starts: np.ndarray, road_ends: np.ndarray
) -> list[PlacedMesh]:
    """`meshes` with each house a theme scattered, a stand-in asset in
    HOUSE_STAND_INS, replaced by a procedural one in its reserved spot."""
    grown = []
    for mesh in meshes:
        plan = (
            plan_house(
                mesh.center, mesh.yaw, mesh.size_scale, road_starts, road_ends
            )
            if mesh.label in HOUSE_STAND_INS and not mesh.archetype
            else None
        )
        if plan is None:
            grown.append(mesh)
            continue
        grown.append(
            PlacedMesh(
                label="building",
                center=plan.center,
                size_scale=1.0,
                yaw=plan.yaw,
                archetype=BUILDING_ARCHETYPE,
                payload=plan.payload,
            )
        )
    return grown


def house_seed(center: np.ndarray) -> int:
    """A seed for a house no OSM way traces, from where it stands to the
    decimeter."""
    east, north = (int(round(float(v) * 10.0)) for v in center)
    return building_seed(((east & 0xFFFFFFFF) << 32) | (north & 0xFFFFFFFF))


def house_ring(
    center: np.ndarray, yaw: float, scale: float, seed: int
) -> np.ndarray:
    """The footprint of a house scattered without an OSM way, inside the
    `scale` x 12 m square a placed building reserves: a 7.6-8.8 x 6-6.8 m
    rectangle times `scale`, and two in five times an L with a back wing a
    third to a half as deep, the grammar's cross-hipped roof."""
    scale = float(np.clip(scale, 0.8, 1.4))
    length = (7.6 + 1.2 * ((seed >> 4) & 0xFF) / 255.0) * scale
    width = (6.0 + 0.8 * ((seed >> 12) & 0xFF) / 255.0) * scale
    if (seed >> 20) % 5 < 2:
        wing = length * (0.42 + 0.12 * ((seed >> 23) & 0xF) / 15.0)
        depth = width * (0.35 + 0.15 * ((seed >> 27) & 0xF) / 15.0)
        side = -1.0 if (seed >> 31) & 1 else 1.0
        x0, x1 = -length / 2, length / 2
        y0, y1 = -(width + depth) / 2, (width + depth) / 2
        # The wing runs behind (toward +y) from one end of the main range.
        wx = x1 - wing if side > 0 else x0 + wing
        local = (
            [
                (x0, y0),
                (x1, y0),
                (x1, y1),
                (wx, y1),
                (wx, y0 + width),
                (x0, y0 + width),
            ]
            if side > 0
            else [
                (x0, y0),
                (x1, y0),
                (x1, y0 + width),
                (wx, y0 + width),
                (wx, y1),
                (x0, y1),
            ]
        )
    else:
        local = [
            (-length / 2, -width / 2),
            (length / 2, -width / 2),
            (length / 2, width / 2),
            (-length / 2, width / 2),
        ]
    points = np.asarray(local, dtype=np.float64)
    c, s = np.cos(yaw), np.sin(yaw)
    rotated = np.column_stack(
        [
            points[:, 0] * c - points[:, 1] * s,
            points[:, 0] * s + points[:, 1] * c,
        ]
    )
    return rotated + np.asarray(center, dtype=np.float64)[None, :2]


def plan_house(
    center: np.ndarray,
    yaw: float,
    scale: float,
    road_starts: np.ndarray,
    road_ends: np.ndarray,
) -> BuildingPlan | None:
    """A house where a theme scattered a building, grown like a traced one."""
    seed = house_seed(center)
    ring = house_ring(center, yaw, scale, seed)
    return plan_building(
        ring, {"building": "house"}, seed, road_starts, road_ends
    )
