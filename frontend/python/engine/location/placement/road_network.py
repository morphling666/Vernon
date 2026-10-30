"""The road network a region's highways form: the ways that draw on the
ground, their junctions, the medians between dual carriageways, and the grade
line that lifts bridges over water.

Heights are meters above the sphere, as terrain heights are. A road point
stands at the ground's base relief there plus its lift. The lift is zero off
bridges and their ramps, and the terrain raises its ground by the same lift
(surface_fields.py), so road meshes and terrain agree by construction.

A dual carriageway is mapped as two oneway ways. They are paired here, and
the strip between their inner edges becomes a median island. Without the
pairing, each carriageway would be drawn as its own road, with a sidewalk and
a kerb in the median and a crossing on each side of it.
"""

from __future__ import annotations

import heapq
import math
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field

import numpy as np
from scipy import sparse
from scipy.spatial import cKDTree

from engine.planar import Area

from .field_kernels import Buckets, Polylines, Segments, blended
from .models import SemanticKind
from .road_profiles import RoadProfile, road_profile, road_reach_m

# OSM nodes are matched by their local position to the centimeter.
_NODE_SNAP = 100.0
# Ways are resampled at least this often, so lifts and pairings follow them.
_STEP_M = 2.0
# `WayField` blends the ways within this distance, weighting each by
# (1 - d / blend)^2 / (d + core)^2 at its nearest point, so a point on a way
# reads mostly that way.
_BLEND_M = 16.0
_BLEND_CORE_M = 0.5
# A deck carries its ramp on while the ramp's pavement comes within this of a
# ground street's that lies more than `_CARRY_STEP_M` above or below it, as
# much as road_mesh.cpp lets an edge drop before it draws a retaining wall.
_CARRY_CLEAR_M = 1.0
_CARRY_STEP_M = 0.6
# Two oneway ways pair as carriageways where they run within this angle of
# opposite, their inner edges this far apart, over at least this length.
_PAIR_COS = math.cos(math.radians(20.0))
_PAIR_GAP_M = (0.3, 30.0)
_PAIR_RUN_M = 8.0


@dataclass(frozen=True)
class GradeConfig:
    """How bridges lift a road over water and the streets it passes over."""

    # A deck's top stands this far above the water, whose level is 0.
    clearance_m: float = 1.5
    # Over its banks a deck stands at least this far above the ground.
    bank_m: float = 0.3
    # A long span rises at its middle by this share of its length, up to
    # `crown_max_m`, so it reads as a gentle hump.
    crown_share: float = 0.015
    crown_max_m: float = 0.5
    # A deck's underside clears a street it passes over by this much; the
    # deck is `deck_m` deep, as road_mesh.cpp's deck_slab draws it.
    street_clearance_m: float = 4.5
    deck_m: float = 0.5
    # Ramps fall from a deck to the ground at this grade along the network.
    grade: float = 0.06


@dataclass
class Way:
    points: np.ndarray
    profile: RoadProfile
    tags: dict
    # Whether a bridge deck carries it.
    span: bool = False
    # Whether its deck passes over another road, which then runs under it:
    # it is drawn as a layer of its own (road_areas.py).
    elevated: bool = False
    # The points where it passes over another road, and how far along it
    # that road reaches either side of each.
    over: list[tuple[np.ndarray, float]] = field(default_factory=list)
    # Per point, meters above the ground's base relief.
    lift: np.ndarray = field(default_factory=lambda: np.zeros(0))

    @property
    def length(self) -> float:
        return float(_arc(self.points)[-1])


@dataclass(frozen=True)
class Arm:
    """A way leaving a junction: from point `index` of way `way` toward
    `step` (+1 or -1) along it."""

    way: int
    index: int
    step: int
    direction: np.ndarray
    # How far along the way to the next junction node or its end.
    reach: float


@dataclass
class Junction:
    point: np.ndarray
    arms: list[Arm]


def _key(p: np.ndarray) -> tuple[int, int]:
    return (int(round(p[0] * _NODE_SNAP)), int(round(p[1] * _NODE_SNAP)))


def _keys(points: np.ndarray) -> list[tuple[int, int]]:
    """`_key` of every point; np.rint rounds half to even, as round does."""
    snapped = np.rint(np.asarray(points) * _NODE_SNAP).astype(np.int64)
    return list(map(tuple, snapped.tolist()))


def _packed_keys(snapped: np.ndarray) -> np.ndarray:
    """Snapped (n, 2) keys as one int64 each; local coordinates stay far
    inside the 2^31 snapped units this leaves each axis."""
    return snapped[:, 0] * (1 << 32) + snapped[:, 1]


def _unit(v: np.ndarray) -> np.ndarray:
    n = float(np.linalg.norm(v))
    return v / n if n > 1e-12 else np.array([1.0, 0.0])


def _clean(points: np.ndarray) -> np.ndarray:
    keep = [0]
    for i in range(1, points.shape[0]):
        if np.linalg.norm(points[i] - points[keep[-1]]) > 0.05:
            keep.append(i)
    return points[keep]


def _arc(points: np.ndarray) -> np.ndarray:
    steps = np.linalg.norm(np.diff(points, axis=0), axis=1)
    return np.concatenate([[0.0], np.cumsum(steps)])


def line_locate(line: np.ndarray, query: np.ndarray) -> np.ndarray:
    """How far along `line` the nearest point to each of `query` lies, the
    first segment's where several are as near."""
    a, d = line[:-1], np.diff(line, axis=0)
    length2 = np.einsum("ij,ij->i", d, d)
    arc = _arc(line)
    out = np.empty(query.shape[0])
    # In blocks, so a long way's segments by its points stay small.
    for lo in range(0, query.shape[0], 256):
        q = query[lo : lo + 256, None, :] - a[None]
        t = np.clip(
            np.einsum("qij,ij->qi", q, d) / np.maximum(length2, 1e-300),
            0.0,
            1.0,
        )
        gap = q - t[..., None] * d[None]
        k = np.argmin(np.einsum("qij,qij->qi", gap, gap), axis=1)
        rows = np.arange(k.shape[0])
        out[lo : lo + 256] = arc[k] + t[rows, k] * np.sqrt(length2[k])
    return out


def line_interpolate(line: np.ndarray, s) -> np.ndarray:
    """The points `s` along `line`, clamped to its ends; (n, 2), or (2,) for
    a scalar `s`."""
    arc = _arc(line)
    at = np.clip(np.asarray(s, dtype=np.float64), 0.0, arc[-1])
    k = np.clip(np.searchsorted(arc, at, side="right") - 1, 0, arc.size - 2)
    step = arc[k + 1] - arc[k]
    t = np.where(step > 0.0, (at - arc[k]) / np.maximum(step, 1e-300), 0.0)
    return line[k] + t[..., None] * (line[k + 1] - line[k])


def _densify(points: np.ndarray) -> np.ndarray:
    rows = [points[:1]]
    for a, b in zip(points[:-1], points[1:], strict=True):
        count = max(1, math.ceil(float(np.linalg.norm(b - a)) / _STEP_M))
        t = np.arange(1, count + 1, dtype=np.float64)[:, None] / count
        rows.append(a + (b - a) * t)
    return np.vstack(rows)


def oneway(tags: dict) -> int:
    """1 for a way driven along its drawn direction only, -1 against it, 0
    both ways."""
    value = str(tags.get("oneway", "no")).lower()
    if value == "-1":
        return -1
    return 1 if value in ("yes", "1", "true") else 0


def _layer(tags: dict) -> int:
    bridge = str(tags.get("bridge", "no")).lower() not in ("no", "")
    try:
        return int(str(tags.get("layer", "")).strip())
    except ValueError:
        return 1 if bridge else 0


def _is_span(tags: dict) -> bool:
    return (
        str(tags.get("bridge", "no")).lower() not in ("no", "")
        and _layer(tags) >= 1
    )


def _passing_over(
    ways: list[tuple[np.ndarray, dict]], layers: list[int]
) -> dict[int, list[tuple[np.ndarray, float]]]:
    """Per way crossing a road of a lower layer between nodes, which it
    passes over on a deck, the points where it does and how far along it the
    road below reaches either side of them."""
    if not ways:
        return {}
    starts = np.vstack([points[:-1] for points, _ in ways])
    ends = np.vstack([points[1:] for points, _ in ways])
    segment_layer = np.concatenate(
        [
            np.full(points.shape[0] - 1, layers[w])
            for w, (points, _) in enumerate(ways)
        ]
    )
    segment_reach = np.concatenate(
        [
            np.full(points.shape[0] - 1, road_reach_m(tags))
            for points, tags in ways
        ]
    )

    def cross(u: np.ndarray, v: np.ndarray) -> np.ndarray:
        return u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]

    over: dict[int, list[tuple[np.ndarray, float]]] = {}
    for w, (points, _) in enumerate(ways):
        below = segment_layer < layers[w]
        if layers[w] <= 0 or not np.any(below):
            continue
        a, b = points[:-1, None, :], points[1:, None, :]
        c, d = starts[below][None], ends[below][None]
        # Strictly inside both segments, so ways meeting at a node do not count.
        d1, d2 = cross(b - a, c - a), cross(b - a, d - a)
        d3, d4 = cross(d - c, a - c), cross(d - c, b - c)
        hit = (d1 * d2 < -1e-9) & (d3 * d4 < -1e-9)
        if np.any(hit):
            si, sj = np.nonzero(hit)
            t = d3[si, sj] / (d3[si, sj] - d4[si, sj])
            u = (b - a)[si, 0]
            v = (d - c)[0, sj]
            sine = np.abs(cross(u, v)) / np.maximum(
                np.linalg.norm(u, axis=1) * np.linalg.norm(v, axis=1), 1e-12
            )
            reach = segment_reach[below][sj] / np.maximum(sine, 0.3)
            over[w] = [
                (points[i] + (points[i + 1] - points[i]) * float(f), float(r))
                for i, f, r in zip(si, t, reach, strict=True)
            ]
    return over


def _node_crossings(
    ways: list[tuple[np.ndarray, dict]], layers: list[int]
) -> list[tuple[np.ndarray, dict]]:
    """`ways` with a shared point where two of a layer cross between their
    nodes, as OSM often has them, so they meet at a junction."""
    if len(ways) < 2:
        return ways
    lows = np.array([points.min(axis=0) for points, _ in ways])
    highs = np.array([points.max(axis=0) for points, _ in ways])
    layer = np.asarray(layers)
    # Per way, (segment, parameter along it, point) to insert.
    inserts: list[list[tuple[int, float, np.ndarray]]] = [[] for _ in ways]
    eps = 1e-6
    for i, (pi, _) in enumerate(ways):
        others = np.nonzero(
            (np.arange(len(ways)) > i)
            & (layer == layer[i])
            & np.all(lows <= highs[i], axis=1)
            & np.all(highs >= lows[i], axis=1)
        )[0]
        a, r = pi[:-1], np.diff(pi, axis=0)
        keys_i = set(_keys(pi))
        for j in others:
            pj = ways[j][0]
            c, s = pj[:-1], np.diff(pj, axis=0)
            # a + t r = c + u s per segment pair.
            denom = (
                r[:, None, 0] * s[None, :, 1] - r[:, None, 1] * s[None, :, 0]
            )
            ac = c[None, :, :] - a[:, None, :]
            with np.errstate(divide="ignore", invalid="ignore"):
                t = (
                    ac[..., 0] * s[None, :, 1] - ac[..., 1] * s[None, :, 0]
                ) / denom
                u = (
                    ac[..., 0] * r[:, None, 1] - ac[..., 1] * r[:, None, 0]
                ) / denom
            hit = (
                (np.abs(denom) > 1e-12)
                & (t >= -eps)
                & (t <= 1 + eps)
                & (u >= -eps)
                & (u <= 1 + eps)
            )
            keys_j = set(_keys(pj))
            for si, sj in zip(*np.nonzero(hit), strict=True):
                point = a[si] + r[si] * float(t[si, sj])
                key = _key(point)
                if key in keys_i and key in keys_j:
                    continue
                if key not in keys_i:
                    inserts[i].append((int(si), float(t[si, sj]), point))
                if key not in keys_j:
                    inserts[j].append((int(sj), float(u[si, sj]), point))
    noded = []
    for (points, tags), extra in zip(ways, inserts, strict=True):
        if not extra:
            noded.append((points, tags))
            continue
        rows = [(float(k), points[k]) for k in range(points.shape[0])]
        rows += [
            (segment + min(max(t, 0.0), 1.0), point)
            for segment, t, point in extra
        ]
        rows.sort(key=lambda row: row[0])
        noded.append((_clean(np.array([point for _, point in rows])), tags))
    return noded


def _directions(points: np.ndarray) -> np.ndarray:
    ahead = np.vstack([points[1:], points[-1:]])
    behind = np.vstack([points[:1], points[:-1]])
    d = ahead - behind
    return d / np.maximum(np.linalg.norm(d, axis=1, keepdims=True), 1e-12)


def _pairable(a: Way, b: Way) -> bool:
    ta, tb = a.tags, b.tags
    if not oneway(ta) or not oneway(tb):
        return False
    ha, hb = str(ta.get("highway", "")), str(tb.get("highway", ""))
    if ha != hb or ha.endswith("_link"):
        return False
    return ta.get("name") == tb.get("name")


def _median(a: Way, b: Way) -> list[Area]:
    """The strips between `a` and `b`'s inner edges where they run as the two
    carriageways of one road."""
    length_b = b.length
    pa = a.points
    # Only points this near b's box can be as near b as a median is wide.
    reach = _PAIR_GAP_M[1] + a.profile.half_width + b.profile.half_width
    lo, hi = b.points.min(axis=0) - reach, b.points.max(axis=0) + reach
    near = np.flatnonzero(np.all((pa >= lo) & (pa <= hi), axis=1))
    if near.size == 0:
        return []
    q = pa[near]
    s = line_locate(b.points, q)
    pb = np.zeros_like(pa)
    pb[near] = line_interpolate(b.points, s)
    ahead = line_interpolate(b.points, s + 0.5)
    behind = line_interpolate(b.points, s - 0.5)
    db = ahead - behind
    db /= np.maximum(np.linalg.norm(db, axis=1, keepdims=True), 1e-12)
    directions = _directions(pa)[near]
    da = directions * oneway(a.tags)
    db = db * oneway(b.tags)
    apart = pb[near] - q
    distance = np.linalg.norm(apart, axis=1)
    across = np.zeros_like(pa)
    across[near] = apart / np.maximum(distance[:, None], 1e-12)
    gap = distance - a.profile.half_width - b.profile.half_width
    ok = np.zeros(pa.shape[0], dtype=bool)
    ok[near] = (
        (np.einsum("ij,ij->i", da, db) < -_PAIR_COS)
        & (gap > _PAIR_GAP_M[0])
        & (gap < _PAIR_GAP_M[1])
        & (s > 0.2)
        & (s < length_b - 0.2)
        & (np.abs(np.einsum("ij,ij->i", across[near], directions)) < 0.5)
    )
    arc = _arc(pa)
    strips = []
    i = 0
    while i < ok.shape[0]:
        if not ok[i]:
            i += 1
            continue
        j = i
        while j + 1 < ok.shape[0] and ok[j + 1]:
            j += 1
        if arc[j] - arc[i] >= _PAIR_RUN_M:
            run = slice(i, j + 1)
            inner_a = pa[run] + across[run] * a.profile.half_width
            inner_b = pb[run] - across[run] * b.profile.half_width
            strip = Area.from_rings([np.vstack([inner_a, inner_b[::-1]])])
            if strip.area > 1.0:
                strips.append(strip)
        i = j + 1
    return strips


class RoadNetwork:
    """The ways of a region's roads, their junctions, medians and lifts."""

    def __init__(
        self,
        lines: Iterable[tuple[np.ndarray, dict]],
        base: Callable[[np.ndarray], np.ndarray] | None = None,
        grade: GradeConfig | None = None,
        water: Callable[[np.ndarray], np.ndarray] | None = None,
    ):
        """`lines` are highways in local meters with their tags; `base` the
        ground's base relief at local points, flat when None; `water` the
        signed distance to water there, negative inside, none when None.

        A bridge passing over a street is kept only where it crosses water
        too, and clears the street; flyovers over streets alone stay hidden,
        as viaducts do, until they are lifted over the streets."""
        self.grade = grade or GradeConfig()
        raw: list[tuple[np.ndarray, dict]] = []
        for points, tags in lines:
            if road_profile(tags) is None:
                continue
            points = _clean(np.asarray(points, dtype=np.float64))
            if points.shape[0] >= 2:
                raw.append((points, tags))
        layers = [_layer(tags) for _, tags in raw]
        over = _passing_over(raw, layers)
        wet = set()
        if water is not None:
            wet = {
                w
                for w in over
                if _is_span(raw[w][1])
                and np.any(water(_densify(raw[w][0])) < 0.0)
            }
        kept = [w for w in range(len(raw)) if w not in over or w in wet]
        noded = _node_crossings(
            [raw[w] for w in kept], [layers[w] for w in kept]
        )
        degree: dict[tuple[int, int], int] = {}
        for points, _ in noded:
            last = points.shape[0] - 1
            for i, k in enumerate(_keys(points)):
                degree[k] = degree.get(k, 0) + (1 if i in (0, last) else 2)
        self.ways = []
        for w, (points, tags) in zip(kept, noded, strict=True):
            way = Way(
                _densify(points), road_profile(tags), tags, _is_span(tags)
            )
            if w in wet:
                way.elevated = True
                way.over = over[w]
            self.ways.append(way)
        # Lifts come first: carrying a ramp on its deck splits it at a
        # 2-way node, which leaves the junctions and medians as they are.
        self._lift(base or (lambda p: np.zeros(p.shape[0])))
        self._carry_decks()
        self.junctions = self._junctions(
            {k for k, d in degree.items() if d >= 3}
        )
        self.medians = self._medians()
        self.bounds = np.array(
            [[*w.points.min(axis=0), *w.points.max(axis=0)] for w in self.ways]
        ).reshape(-1, 4)

    def __fingerprint__(self):
        return (self.grade, self.ways, self.junctions, self.medians)

    def ways_within(self, lo: np.ndarray, hi: np.ndarray) -> list[int]:
        """The ways whose bounding boxes reach the box `lo`..`hi`."""
        b = self.bounds
        return np.flatnonzero(
            np.all(b[:, 2:] >= lo, axis=1) & np.all(b[:, :2] <= hi, axis=1)
        ).tolist()

    @staticmethod
    def from_region(
        region,
        context: Iterable[tuple[np.ndarray, dict]] = (),
        base=None,
        grade=None,
        water=None,
    ):
        """The network of `region`'s highways and `context`'s, the highways of
        neighbouring partitions near this one, so both sides of a seam see
        the same roads."""
        lines = [
            (semantic.line, semantic.feature.tags)
            for semantic in region.regions_of_kind(SemanticKind.ROAD)
            if semantic.line is not None
        ]
        seen = {_line_key(points) for points, _ in lines}
        for points, tags in context:
            if _line_key(points) not in seen:
                lines.append((points, tags))
        return RoadNetwork(lines, base, grade, water)

    def _junctions(self, keys: set[tuple[int, int]]) -> list[Junction]:
        at: dict[tuple[int, int], list[tuple[int, int]]] = {}
        node_keys: list[list[tuple[int, int]]] = []
        for w, way in enumerate(self.ways):
            keys_w = _keys(way.points)
            node_keys.append(keys_w)
            for i, k in enumerate(keys_w):
                if k in keys:
                    at.setdefault(k, []).append((w, i))
        junctions = []
        for k in sorted(at):
            arms = []
            for w, i in at[k]:
                way = self.ways[w]
                arc = _arc(way.points)
                for step in (-1, 1):
                    j = i + step
                    if j < 0 or j >= way.points.shape[0]:
                        continue
                    # The arm runs to the next junction node or the way's end.
                    end = j
                    while (
                        0 < end < way.points.shape[0] - 1
                        and node_keys[w][end] not in keys
                    ):
                        end += step
                    probe = (
                        min(i + 2 * step, way.points.shape[0] - 1)
                        if step > 0
                        else max(i + 2 * step, 0)
                    )
                    arms.append(
                        Arm(
                            w,
                            i,
                            step,
                            _unit(way.points[probe] - way.points[i]),
                            abs(float(arc[end] - arc[i])),
                        )
                    )
            if len(arms) >= 3:
                junctions.append(
                    Junction(
                        self.ways[at[k][0][0]].points[at[k][0][1]].copy(), arms
                    )
                )
        return junctions

    def _medians(self):
        """The medians between paired carriageways; records the pairs in
        `pairs` and each pair's median strips in `strips`."""
        self.pairs: set[frozenset[int]] = set()
        self.strips: dict[frozenset[int], list[Area]] = {}
        strips: list[Area] = []
        boxes = np.array(
            [
                np.concatenate([w.points.min(axis=0), w.points.max(axis=0)])
                for w in self.ways
            ]
        ).reshape(-1, 4)
        reach = _PAIR_GAP_M[1] + 2.0 * max(
            (w.profile.half_width for w in self.ways), default=0.0
        )
        lo, hi = boxes[:, None, :2], boxes[None, :, 2:] + reach
        apart = np.any(lo > hi, axis=2)
        near = np.triu(~(apart | apart.T), 1)
        for a, b in np.argwhere(near).tolist():
            if _pairable(self.ways[a], self.ways[b]):
                found = _median(self.ways[a], self.ways[b])
                if found:
                    self.pairs.add(frozenset((a, b)))
                    self.strips[frozenset((a, b))] = found
                strips += found
        return Area.union_all(strips)

    def _lift(self, base: Callable[[np.ndarray], np.ndarray]) -> None:
        """Lifts spans to their decks and ramps down from them at the
        grade, spreading along the network, so a street merely passing near
        a bridge stays on the ground."""
        index: dict[tuple[int, int], int] = {}
        vertex = []
        for way in self.ways:
            rows = [index.setdefault(k, len(index)) for k in _keys(way.points)]
            vertex.append(np.asarray(rows, np.int64))
        count = len(index)
        positions = np.zeros((count, 2))
        for way, rows in zip(self.ways, vertex, strict=True):
            positions[rows] = way.points
        ground = (
            np.asarray(base(positions), dtype=np.float64)
            if count
            else np.zeros(0)
        )
        height = np.full(count, -np.inf)
        fixed = np.zeros(count, dtype=bool)
        neighbours: list[list[tuple[int, float]]] = [[] for _ in range(count)]
        cfg = self.grade
        for way, rows in zip(self.ways, vertex, strict=True):
            steps = np.linalg.norm(np.diff(way.points, axis=0), axis=1)
            ids = rows.tolist()
            for a, b, length in zip(
                ids[:-1], ids[1:], steps.tolist(), strict=True
            ):
                neighbours[a].append((b, length))
                neighbours[b].append((a, length))
            if not way.span:
                continue
            arc = _arc(way.points)
            t = arc / max(float(arc[-1]), 1e-9)
            crown = min(cfg.crown_share * float(arc[-1]), cfg.crown_max_m)
            deck = max(cfg.clearance_m, float(ground[rows].max()) + cfg.bank_m)
            profile = deck + crown * 4.0 * t * (1.0 - t)
            # Over a street the deck clears all of its width, and falls from
            # there along the span at the grade.
            if way.over:
                crossings = np.array([p for p, _ in way.over])
                reach = np.array([r for _, r in way.over])
                lows = np.asarray(base(crossings), dtype=np.float64)
                at = line_locate(way.points, crossings)
                need = lows + cfg.street_clearance_m + cfg.deck_m
                past = np.maximum(
                    np.abs(arc[:, None] - at[None, :]) - reach[None, :], 0.0
                )
                profile = np.maximum(
                    profile, np.max(need[None, :] - cfg.grade * past, axis=1)
                )
            height[rows] = np.maximum(height[rows], profile)
            fixed[rows] = True
        heap = [(-float(height[v]), int(v)) for v in np.flatnonzero(fixed)]
        heapq.heapify(heap)
        while heap:
            h, v = heapq.heappop(heap)
            h = -h
            if h < height[v] or (h <= ground[v] and not fixed[v]):
                continue
            for u, length in neighbours[v]:
                lowered = h - cfg.grade * length
                if lowered > height[u] and not fixed[u]:
                    height[u] = lowered
                    heapq.heappush(heap, (-lowered, u))
        lift = np.where(
            np.isfinite(height), np.maximum(height - ground, 0.0), 0.0
        )
        for way, rows in zip(self.ways, vertex, strict=True):
            way.lift = lift[rows]

    def _carry_decks(self) -> None:
        """Carries a ramp on from its elevated deck, as a deck too, while its
        pavement runs within `_CARRY_CLEAR_M` of a ground street's it stands
        a wall's height above: OSM ends a bridge just past the street it
        passes over, and the ground cannot hold the ramp beside the street
        when one surface is shared across the height between them."""
        changed = True
        while changed:
            changed = False
            ground = [w for w, way in enumerate(self.ways) if not way.elevated]
            if not ground or len(ground) == len(self.ways):
                return
            touches = self._touching_deck_ends()
            points = np.vstack([self.ways[w].points for w in ground])
            lifts = np.concatenate([self.ways[w].lift for w in ground])
            owner = np.concatenate(
                [np.full(self.ways[w].points.shape[0], w) for w in ground]
            )
            reach = np.array([way.profile.reach for way in self.ways])[owner]
            tree = cKDTree(points)
            widest = float(reach.max())
            for e, way in enumerate(self.ways):
                if not way.elevated:
                    continue
                for end in (way.points[0], way.points[-1]):
                    at = touches[_key(end)]
                    if len(at) != 2:
                        continue
                    g, i = next(t for t in at if t[0] != e)
                    ramp = self.ways[g]
                    last = ramp.points.shape[0] - 1
                    if ramp.elevated or i not in (0, last):
                        continue
                    order = (
                        np.arange(last + 1)
                        if i == 0
                        else np.arange(last, -1, -1)
                    )
                    own = ramp.profile.reach + _CARRY_CLEAR_M + _STEP_M * 0.5
                    near = tree.query_ball_point(
                        ramp.points[order], own + widest
                    )
                    run = 0
                    for row, found in zip(order, near, strict=True):
                        found = np.asarray(found, np.int64)
                        found = found[owner[found] != g]
                        d = np.linalg.norm(
                            points[found] - ramp.points[row], axis=1
                        )
                        if not np.any(
                            (d < own + reach[found])
                            & (
                                np.abs(lifts[found] - ramp.lift[row])
                                > _CARRY_STEP_M
                            )
                        ):
                            break
                        run += 1
                    if run == 0:
                        continue
                    self._split_off(g, order[: run + 1])
                    changed = True
                    break
                if changed:
                    break

    def _touching_deck_ends(
        self,
    ) -> dict[tuple[int, int], list[tuple[int, int]]]:
        """(way, point index) of every point at each elevated way's ends, in
        way then point order."""
        ends = {
            _key(p)
            for way in self.ways
            if way.elevated
            for p in (way.points[0], way.points[-1])
        }
        wanted = _packed_keys(
            np.array(sorted(ends), dtype=np.int64).reshape(-1, 2)
        )
        touches: dict[tuple[int, int], list[tuple[int, int]]] = {
            k: [] for k in ends
        }
        for w, way in enumerate(self.ways):
            snapped = np.rint(way.points * _NODE_SNAP).astype(np.int64)
            hit = np.flatnonzero(np.isin(_packed_keys(snapped), wanted))
            for i, k in zip(
                hit.tolist(), map(tuple, snapped[hit].tolist()), strict=True
            ):
                touches[k].append((w, i))
        return touches

    def _split_off(self, w: int, rows: np.ndarray) -> None:
        """Makes `rows` of way `w`, a run from one of its ends, an elevated
        way of their own, leaving the rest of `w` where it is."""
        way = self.ways[w]
        last = way.points.shape[0] - 1
        lo, hi = int(rows.min()), int(rows.max())
        if lo == 0 and hi == last:
            way.elevated = True
            return
        piece = Way(
            way.points[lo : hi + 1].copy(),
            way.profile,
            way.tags,
            elevated=True,
            lift=way.lift[lo : hi + 1].copy(),
        )
        keep = slice(hi, last + 1) if lo == 0 else slice(0, lo + 1)
        way.points = way.points[keep].copy()
        way.lift = way.lift[keep].copy()
        self.ways.append(piece)

    def points(
        self, ways: Iterable[int] | None = None
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """The points of `ways`, every way's when None, their lifts and their
        ways' indices."""
        chosen = list(range(len(self.ways))) if ways is None else list(ways)
        if not chosen:
            return np.zeros((0, 2)), np.zeros(0), np.zeros(0, np.int64)
        return (
            np.vstack([self.ways[i].points for i in chosen]),
            np.concatenate([self.ways[i].lift for i in chosen]),
            np.concatenate(
                [np.full(self.ways[i].points.shape[0], i) for i in chosen]
            ),
        )


class WayField:
    """A quantity given at ways' points, read anywhere near them: linear
    along each way, and blended by distance between the nearest way and the
    ways meeting it within `_BLEND_M`, so it is continuous across junctions,
    where arms of different lifts meet. A nearest-point lookup steps there
    by a grade's worth per point, enough for the terrain to show through the
    road. Ways that do not meet are not blended: a ramp starting beside a
    street it passes over would otherwise pull the street up toward it."""

    def __init__(self, ways: list[Way], values: list[np.ndarray]):
        meets = np.eye(len(ways), dtype=bool)
        if ways:
            snapped = np.rint(
                np.vstack([w.points for w in ways]) * _NODE_SNAP
            ).astype(np.int64)
            _, node = np.unique(snapped, axis=0, return_inverse=True)
            owner = np.repeat(
                np.arange(len(ways)), [w.points.shape[0] for w in ways]
            )
            touches = sparse.csr_matrix(
                (np.ones(node.shape[0], np.int32), (owner, node.ravel())),
                shape=(len(ways), int(node.max()) + 1),
            )
            meets |= (touches @ touches.T).toarray() > 0
        # Through one way between, as a junction complex's two nodes are,
        # so the blend does not step where the nearest arm changes there.
        meets = (meets.astype(np.int32) @ meets.astype(np.int32)) > 0
        a, b, value_ends, owner = [], [], [], []
        for i, (way, value) in enumerate(zip(ways, values, strict=True)):
            a.append(way.points[:-1])
            b.append(way.points[1:])
            value_ends.append(np.column_stack([value[:-1], value[1:]]))
            owner.append(np.full(way.points.shape[0] - 1, i))
        self._lines = (
            Polylines(
                Segments(
                    np.vstack(a), np.vstack(b), np.zeros(sum(map(len, a)))
                ),
                np.vstack(value_ends),
                np.concatenate(owner),
                meets,
            )
            if a and sum(map(len, a))
            else None
        )

    def __fingerprint__(self):
        return self._lines

    def __call__(self, points: np.ndarray) -> np.ndarray:
        return WayField.read([(self, points)])[0]

    @staticmethod
    def read(queries: list[tuple[WayField, np.ndarray]]) -> list[np.ndarray]:
        """Each field at its points, all in one pass of the kernels."""
        points = [np.asarray(p, np.float64).reshape(-1, 2) for _, p in queries]
        out = [np.zeros(p.shape[0]) for p in points]
        live = [
            i
            for i, (f, _) in enumerate(queries)
            if f._lines is not None and points[i].shape[0]
        ]
        found = blended(
            [(Buckets.scatter(points[i]), queries[i][0]._lines) for i in live],
            _BLEND_M,
            _BLEND_CORE_M,
        )
        for i, values in zip(live, found, strict=True):
            out[i] = values
        return out


def _line_key(points: np.ndarray) -> tuple:
    points = np.asarray(points, dtype=np.float64)
    return (_key(points[0]), _key(points[-1]), points.shape[0])
