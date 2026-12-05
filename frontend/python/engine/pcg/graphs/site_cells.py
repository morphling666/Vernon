"""Round 1 of site selection: per-cell ranked candidates, owner-evaluated.

Every cell lies in exactly one partition (cells are clamped to
`lod >= partition_lod`), and that partition's context alone decides the
cell's density level, candidates, filters and ranking (C6). Any partition
that needs the cell asks for the owner's result instead of recomputing it in
its own chart, so results agree bit for bit across bakes.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

from engine.pcg.context.partition import PartitionContext
from engine.pcg.geometry import closest_on_segments
from engine.pcg.graph import Fallback
from engine.pcg.graphs.sites_spec import (
    CLEARANCE_FULL_M,
    MAX_HALF_WIDTH_M,
    SiteSpec,
)
from engine.pcg.grid import GRID_BITS, CellKey, as_canonical
from engine.pcg.keys import hash_rows, quantize_score, stable_hash64, uniform

GRAPH_ID = "sites"

_MEAN_SAMPLES = 4
_SYNTHETIC_JITTER = 0.8
RING_POINTS = 8
_FACE_SEARCH_M = 100.0
# Walkable length within the walk radius that scores 1.0: four radii is a
# street every ~110 m (about 9 km/km^2), a well connected urban grid.
_WALK_FULL_RADII = 4.0

EMPTY = ""
NO_CANDIDATES = "no_candidates"
BELOW_MIN_URBANITY = "below_min_urbanity"

# Candidate filters in evaluation order; a candidate reports the first failure.
NO_FRONTAGE = "no_frontage"
SENSITIVE_POI = "sensitive_poi"
OVERRIDE_FORBID = "override_forbid"
ACCESS_MASK = "access_mask"
FOOTPRINT_BUILDING = "footprint_building"
FOOTPRINT_ROAD = "footprint_road"


def cell_site_key(world_id: str, kind: str, cell: CellKey) -> int:
    """Site identity: position-independent, so a shifted site keeps it."""
    return stable_hash64(world_id, GRAPH_ID, kind, cell, 0)


@dataclass(frozen=True, eq=False)
class CandidateTrace:
    """Every round-1 candidate of one owner, kept only for `pcg explain`."""

    key: np.ndarray
    cell: np.ndarray
    source_q: np.ndarray
    anchor_q: np.ndarray
    reason: tuple[str, ...]
    score: np.ndarray
    synthetic: np.ndarray
    source_id: tuple[str, ...]


@dataclass(frozen=True, eq=False)
class OwnerCells:
    """Round-1 result of one site kind over the cells of one owner partition.

    Cell rows are sorted by `(lod, u, v)`. `cause[c]` is EMPTY when the cell
    has ranked candidates, else why it has none.

    Candidate rows are sorted by `(cell, rank)` and hold at most
    `spec.refill_depth` candidates per cell; rank 0 is the cell winner.
    `face_q` is the frontage point the site faces, kept canonical so the
    emitting partition (which may differ from the owner when an anchor snaps
    across a border) computes yaw in its own chart.
    """

    owner: CellKey
    kind: str
    cells: np.ndarray
    level: np.ndarray
    spacing_m: np.ndarray
    site_key: np.ndarray
    cause: tuple[str, ...]
    cand_cell: np.ndarray
    cand_rank: np.ndarray
    q: np.ndarray
    face_q: np.ndarray
    key: np.ndarray
    score_q: np.ndarray
    synthetic: np.ndarray
    source_id: tuple[str, ...]
    rejected: dict[str, int]
    trace: CandidateTrace | None = None

    @property
    def n_cells(self) -> int:
        return self.cells.shape[0]

    def cell_key(self, index: int) -> CellKey:
        return CellKey(*(int(x) for x in self.cells[index]))

    def validate(self, refill_depth: int) -> None:
        c, m = self.n_cells, self.q.shape[0]
        if self.cells.shape != (c, 4) or len(self.cause) != c:
            raise ValueError("cell columns disagree")
        if not (
            self.level.shape
            == self.spacing_m.shape
            == self.site_key.shape
            == (c,)
        ):
            raise ValueError("cell columns disagree")
        order = np.lexsort(self.cells[:, :0:-1].T)
        if not np.array_equal(order, np.arange(c)):
            raise ValueError("cells are not sorted by (lod, u, v)")
        if np.any(self.cells[:, 1] < self.owner.lod):
            raise ValueError("cell coarser than its owner partition")
        shift = self.cells[:, 1] - self.owner.lod
        if np.any(self.cells[:, 0] != self.owner.space) or np.any(
            (self.cells[:, 2] >> shift != self.owner.u)
            | (self.cells[:, 3] >> shift != self.owner.v)
        ):
            raise ValueError("cell outside its owner partition")
        columns = (
            self.cand_cell,
            self.cand_rank,
            self.key,
            self.score_q,
            self.synthetic,
        )
        if any(a.shape != (m,) for a in columns) or len(self.source_id) != m:
            raise ValueError("candidate columns disagree")
        if self.q.shape != (m, 3) or self.face_q.shape != (m, 3):
            raise ValueError("candidate positions disagree")
        if np.unique(self.key).shape[0] != m:
            raise ValueError("candidate keys are not unique")
        if m:
            if self.cand_cell.min() < 0 or self.cand_cell.max() >= c:
                raise ValueError("candidate references a missing cell")
            if np.any(np.diff(self.cand_cell) < 0):
                raise ValueError("candidates are not grouped by cell")
            if self.cand_rank.max() >= refill_depth:
                raise ValueError("more candidates than refill_depth")
        counts = np.bincount(self.cand_cell, minlength=c)
        has = np.array([cause == EMPTY for cause in self.cause])
        if np.any((counts > 0) != has):
            raise ValueError("cell cause disagrees with its candidates")
        start = np.concatenate([[0], np.cumsum(counts)[:-1]])
        expected = np.arange(m) - np.repeat(start, counts)
        if not np.array_equal(self.cand_rank, expected):
            raise ValueError("candidate ranks are not 0..k-1 per cell")


# --- density -----------------------------------------------------------------


def _level_lods(ctx: PartitionContext, spec: SiteSpec, domain) -> list[int]:
    lods, prev = [], ctx.partition.lod
    for level in spec.density.levels:
        prev = max(prev, domain.lod_for_size(level.cell_m, ctx.partition))
        lods.append(prev)
    return lods


def _cell_samples(space: int, lod: int, u: np.ndarray, v: np.ndarray):
    span = 1 << (GRID_BITS - lod)
    m = _MEAN_SAMPLES
    offset = (2 * np.arange(m, dtype=np.int64) + 1) * span // (2 * m)
    i = (u[:, None] * span + offset[None, :])[:, :, None]
    j = (v[:, None] * span + offset[None, :])[:, None, :]
    i, j = np.broadcast_arrays(i, j)
    return np.column_stack(
        [np.full(i.size, space, np.int64), i.ravel(), j.ravel()]
    )


def _cell_means(
    ctx: PartitionContext, field: str, lod: int, u: np.ndarray, v: np.ndarray
) -> np.ndarray:
    if u.size == 0:
        return np.zeros(0)
    q = _cell_samples(ctx.partition.space, lod, u, v)
    values = ctx.fields.sample(field, ctx.chart.to_local(q))
    return values.reshape(u.size, -1).mean(axis=1)


def _density_cells(ctx: PartitionContext, spec: SiteSpec, domain):
    """Final cells `(lod, u, v, level, mean)` of the owner, sorted."""
    density = spec.density
    if density.field not in ctx.fields.layers:
        raise ValueError(
            f"{spec.kind}: unknown density field {density.field!r}; "
            f"have {sorted(ctx.fields.layers)}"
        )
    lods = _level_lods(ctx, spec, domain)
    p = ctx.partition
    n = 1 << (lods[0] - p.lod)
    grid = np.arange(n, dtype=np.int64)
    u = np.repeat(p.u * n + grid, n)
    v = np.tile(p.v * n + grid, n)
    out = []
    for k, lod in enumerate(lods):
        mean = _cell_means(ctx, density.field, lod, u, v)
        last = k + 1 == len(lods)
        split = (
            np.zeros(u.size, np.bool_)
            if last
            else mean > density.levels[k + 1].threshold
        )
        stay = ~split
        out.append(
            (np.full(int(stay.sum()), lod), u[stay], v[stay], k, mean[stay])
        )
        if last:
            break
        f = 1 << (lods[k + 1] - lod)
        sub = np.arange(f, dtype=np.int64)
        u = (u[split, None, None] * f + sub[None, :, None]).repeat(f, 2)
        v = (v[split, None, None] * f + sub[None, None, :]).repeat(f, 1)
        u, v = u.ravel(), v.ravel()
    lod = np.concatenate([o[0] for o in out]).astype(np.int64)
    u = np.concatenate([o[1] for o in out])
    v = np.concatenate([o[2] for o in out])
    level = np.concatenate([np.full(o[1].size, o[3]) for o in out])
    mean = np.concatenate([o[4] for o in out])
    order = np.lexsort((v, u, lod))
    return lod[order], u[order], v[order], level[order], mean[order]


def _pack(space: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
    return (space << (2 * GRID_BITS)) | (u << GRID_BITS) | v


def locate(cells: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Row of the (disjoint) cell containing each point, or -1."""
    q = as_canonical(q)
    out = np.full(q.shape[0], -1, np.int64)
    if q.shape[0] == 0 or cells.shape[0] == 0:
        return out
    for lod in np.unique(cells[:, 1]):
        rows = np.flatnonzero(cells[:, 1] == lod)
        shift = GRID_BITS - int(lod)
        group = _pack(cells[rows, 0], cells[rows, 2], cells[rows, 3])
        order = np.argsort(group)
        sorted_group = group[order]
        pg = _pack(q[:, 0], q[:, 1] >> shift, q[:, 2] >> shift)
        pos = np.clip(np.searchsorted(sorted_group, pg), 0, rows.size - 1)
        hit = sorted_group[pos] == pg
        out[hit] = rows[order[pos[hit]]]
    return out


def _in_cells(cells: np.ndarray, q: np.ndarray) -> np.ndarray:
    """Points inside any of `cells` (rows may overlap or be any lod)."""
    hit = np.zeros(q.shape[0], np.bool_)
    for space, lod, u, v in cells:
        hit |= CellKey(int(space), int(lod), int(u), int(v)).contains(q)
    return hit


# --- candidates --------------------------------------------------------------


@dataclass
class _Candidates:
    q: np.ndarray
    en: np.ndarray
    cell: np.ndarray
    key: np.ndarray
    strength: np.ndarray
    synthetic: np.ndarray
    poi: np.ndarray
    source_id: list[str]


def _poi_candidates(
    ctx: PartitionContext,
    spec: SiteSpec,
    cells: np.ndarray,
    active: np.ndarray,
    seed: int,
) -> _Candidates:
    pois = ctx.pois
    strength = np.full(len(pois), -np.inf)
    for rule in spec.poi_rules:
        index = pois.select(rule.query)
        if index.size:
            strength[index] = np.maximum(strength[index], rule.strength)
    index = np.flatnonzero(np.isfinite(strength))
    cell = locate(cells, pois.q[index])
    ok = cell >= 0
    ok[ok] = active[cell[ok]]
    index, cell = index[ok], cell[ok]
    ids = [pois.source_ids[i] for i in index]
    key = np.array([stable_hash64(seed, s) for s in ids], dtype=np.uint64)
    return _Candidates(
        q=pois.q[index],
        en=pois.en[index],
        cell=cell,
        key=key,
        strength=strength[index],
        synthetic=np.zeros(index.size, np.bool_),
        poi=index,
        source_id=ids,
    )


def _synthetic_candidates(
    ctx: PartitionContext,
    spec: SiteSpec,
    cells: np.ndarray,
    active: np.ndarray,
    seed: int,
) -> _Candidates:
    rows = np.flatnonzero(active)
    f = spec.synthetic.samples_per_side
    shift = f.bit_length() - 1
    sub = np.arange(f, dtype=np.int64)
    space = cells[rows, 0]
    lod = cells[rows, 1] + shift
    su = (cells[rows, 2, None, None] << shift) + sub[None, :, None]
    sv = (cells[rows, 3, None, None] << shift) + sub[None, None, :]
    su, sv = np.broadcast_arrays(su, sv)
    k = f * f
    ids = np.column_stack(
        [np.repeat(space, k), np.repeat(lod, k), su.ravel(), sv.ravel()]
    )
    cell = np.repeat(rows, k)
    # Same scheme as `ops.sources.jittered_grid`, inlined to skip building
    # CellKey objects for every sub-cell.
    base = hash_rows(seed, ids)
    offsets = uniform(seed, np.stack([base, base ^ np.uint64(1)], axis=1))
    span = np.left_shift(np.int64(1), GRID_BITS - ids[:, 1])
    delta = np.floor(
        (offsets - 0.5) * _SYNTHETIC_JITTER * span[:, None]
    ).astype(np.int64)
    local = np.clip((span >> 1)[:, None] + delta, 0, span[:, None] - 1)
    q = np.column_stack(
        [
            ids[:, 0],
            ids[:, 2] * span + local[:, 0],
            ids[:, 3] * span + local[:, 1],
        ]
    )
    n = q.shape[0]
    return _Candidates(
        q=q,
        en=ctx.chart.to_local(q),
        cell=cell,
        key=hash_rows(seed ^ 0x5157, ids),
        strength=np.zeros(n),
        synthetic=np.ones(n, np.bool_),
        poi=np.full(n, -1, np.int64),
        source_id=[""] * n,
    )


def _concat(parts: Sequence[_Candidates]) -> _Candidates:
    if not parts:
        return _Candidates(
            q=np.zeros((0, 3), np.int64),
            en=np.zeros((0, 2)),
            cell=np.zeros(0, np.int64),
            key=np.zeros(0, np.uint64),
            strength=np.zeros(0),
            synthetic=np.zeros(0, np.bool_),
            poi=np.zeros(0, np.int64),
            source_id=[],
        )
    return _Candidates(
        q=np.concatenate([p.q for p in parts]).reshape(-1, 3),
        en=np.concatenate([p.en for p in parts]).reshape(-1, 2),
        cell=np.concatenate([p.cell for p in parts]).astype(np.int64),
        key=np.concatenate([p.key for p in parts]).astype(np.uint64),
        strength=np.concatenate([p.strength for p in parts]),
        synthetic=np.concatenate([p.synthetic for p in parts]),
        poi=np.concatenate([p.poi for p in parts]).astype(np.int64),
        source_id=[s for p in parts for s in p.source_id],
    )


# --- anchoring ---------------------------------------------------------------


def _anchor(ctx: PartitionContext, spec: SiteSpec, en: np.ndarray):
    """(anchor, face point, has_frontage) per candidate in chart meters.

    Candidates standing in open public space (a plaza or park, outside any
    building) keep their position. Everything else moves onto the frontage of
    the nearest walkable edge: `half_width + r + gap` from its centerline, on
    the candidate's side, facing the edge.
    """
    n = en.shape[0]
    anchor = en.copy()
    face = en.copy()
    ok = np.ones(n, np.bool_)
    if n == 0:
        return anchor, face, ok
    in_building = ctx.building_ring_set.first(en) >= 0
    in_public = ctx.public_ring_set.first(en) >= 0
    keep = in_public & ~in_building
    segments = ctx.roads.walk_segments
    radius = np.where(keep, _FACE_SEARCH_M, spec.frontage.max_snap_m)
    dist, seg = segments.nearest(en, float(radius.max()))
    found = (seg >= 0) & (dist <= radius)
    ok = keep | found
    idx = np.flatnonzero(found)
    if idx.size == 0:
        return anchor, face, ok
    a, b = segments.a[seg[idx]], segments.b[seg[idx]]
    p = closest_on_segments(en[idx], a, b)
    normal = en[idx] - p
    norm = np.linalg.norm(normal, axis=1)
    tangent = (b - a) / np.linalg.norm(b - a, axis=1, keepdims=True)
    left = np.column_stack([-tangent[:, 1], tangent[:, 0]])
    with np.errstate(invalid="ignore", divide="ignore"):
        unit = np.where((norm > 1e-6)[:, None], normal / norm[:, None], left)
    half = np.minimum(
        ctx.roads.half_width[segments.tag[seg[idx]]], MAX_HALF_WIDTH_M
    )
    offset = half + spec.footprint_radius_m + spec.frontage.gap_m
    snap = ~keep[idx]
    anchor[idx[snap]] = p[snap] + unit[snap] * offset[snap, None]
    face[idx] = p
    return anchor, face, ok


def _footprint_category(
    ctx: PartitionContext, en: np.ndarray, radius: float
) -> np.ndarray:
    """First access category blocking the footprint disc, or -1.

    Tests the center and `RING_POINTS` points on the rim; buffers of at
    least a few meters make the gaps between rim points irrelevant.
    """
    n = en.shape[0]
    if n == 0:
        return np.zeros(0, np.int64)
    angle = 2.0 * np.pi * np.arange(RING_POINTS) / RING_POINTS
    rim = np.column_stack([np.cos(angle), np.sin(angle)]) * radius
    probes = np.concatenate([en[:, None, :], en[:, None, :] + rim[None]], 1)
    category = ctx.access.query(probes.reshape(-1, 2)).reshape(n, -1)
    big = np.iinfo(np.int64).max
    first = np.where(category >= 0, category, big).min(axis=1)
    return np.where(first == big, -1, first)


# --- evaluation --------------------------------------------------------------


def evaluate_owner(
    ctx: PartitionContext,
    domain,
    world_id: str,
    world_seed: int,
    spec: SiteSpec,
    fallbacks: frozenset[Fallback],
    forbid_cells: np.ndarray,
    detailed: bool = False,
) -> OwnerCells:
    """Round 1 for one kind over the cells of `ctx.partition`."""
    r = spec.footprint_radius_m
    lod, u, v, level, mean = _density_cells(ctx, spec, domain)
    space = np.full(lod.size, ctx.partition.space, np.int64)
    cells = np.column_stack([space, lod, u, v])
    cause = np.where(
        mean < spec.density.min_urbanity, BELOW_MIN_URBANITY, EMPTY
    ).astype(object)
    active = cause == EMPTY
    seed = stable_hash64(world_seed, GRAPH_ID, "candidates", spec.kind)

    parts = []
    if spec.poi_rules and Fallback.SYNTHETIC_ONLY not in fallbacks:
        parts.append(_poi_candidates(ctx, spec, cells, active, seed))
    if spec.synthetic is not None:
        parts.append(_synthetic_candidates(ctx, spec, cells, active, seed))
    cand = _concat(parts)
    n = cand.q.shape[0]

    anchor_en, face_en, has_frontage = _anchor(ctx, spec, cand.en)
    anchor_q = ctx.chart.quantize(anchor_en) if n else cand.q
    anchor_en = ctx.chart.to_local(anchor_q) if n else anchor_en
    categories = ctx.access.policy.categories

    reason = np.full(n, EMPTY, dtype=object)

    def fail(mask: np.ndarray, code: object) -> None:
        open_ = (reason == EMPTY) & mask
        reason[open_] = code if isinstance(code, str) else code[open_]

    fail(~has_frontage, NO_FRONTAGE)
    is_poi = cand.poi >= 0
    if is_poi.any():
        sensitive = np.full(n, -1, np.int64)
        sensitive[is_poi] = ctx.access.query(cand.en[is_poi])
        names = np.array(
            [f"{SENSITIVE_POI}:{c}" for c in categories] + [EMPTY], object
        )
        fail(sensitive >= 0, names[sensitive])
    if forbid_cells.shape[0]:
        fail(_in_cells(forbid_cells, anchor_q), OVERRIDE_FORBID)
    open_ = np.flatnonzero(reason == EMPTY)
    category = np.full(n, -1, np.int64)
    category[open_] = _footprint_category(ctx, anchor_en[open_], r)
    names = np.array(
        [f"{ACCESS_MASK}:{c}" for c in categories] + [EMPTY], object
    )
    fail(category >= 0, names[category])
    open_ = np.flatnonzero(reason == EMPTY)
    building = np.zeros(n, np.bool_)
    clearance_dist = np.full(n, np.inf)
    if open_.size:
        en_open = anchor_en[open_]
        inside = ctx.building_ring_set.first(en_open) >= 0
        dist, _ = ctx.building_edges.nearest(
            en_open, r + max(spec.clearance_m, CLEARANCE_FULL_M)
        )
        clearance_dist[open_] = np.where(inside, 0.0, dist)
        building[open_] = inside | (dist < r + spec.clearance_m)
    # A POI-backed site is the existing shop: its realizer adds an NPC and a
    # sign at the frontage, not a new structure, so neighbouring facades are
    # expected. Roads and the access mask still apply to it.
    fail(building & ~is_poi, FOOTPRINT_BUILDING)
    open_ = np.flatnonzero(reason == EMPTY)
    road = np.zeros(n, np.bool_)
    if open_.size:
        road[open_] = ctx.roads.carriageways.covers(anchor_en[open_], extra=r)
    fail(road, FOOTPRINT_ROAD)

    valid = reason == EMPTY
    score = np.zeros(n)
    idx = np.flatnonzero(valid)
    if idx.size:
        score[idx] = _scores(
            ctx, spec, cells, cand, idx, anchor_en[idx], clearance_dist[idx]
        )
    score_q = quantize_score(score)

    rejected: dict[str, int] = {}
    for code in reason[~valid]:
        rejected[code] = rejected.get(code, 0) + 1

    order = idx[np.lexsort((cand.key[idx], -score_q[idx], cand.cell[idx]))]
    cell_sorted = cand.cell[order]
    start = np.ones(order.size, np.bool_)
    start[1:] = cell_sorted[1:] != cell_sorted[:-1]
    first = np.maximum.accumulate(np.where(start, np.arange(order.size), 0))
    rank = np.arange(order.size) - first
    keep = rank < spec.refill_depth
    order, rank = order[keep], rank[keep]

    ranked = np.bincount(cand.cell[order], minlength=cells.shape[0]) > 0
    generated = np.bincount(cand.cell, minlength=cells.shape[0]) > 0
    for c in np.flatnonzero(active & ~ranked):
        if not generated[c]:
            cause[c] = NO_CANDIDATES
            continue
        codes = reason[cand.cell == c]
        names, counts = np.unique(codes.astype(str), return_counts=True)
        cause[c] = f"all_rejected:{names[np.argmax(counts)]}"

    trace = None
    if detailed:
        trace = CandidateTrace(
            key=cand.key,
            cell=cand.cell,
            source_q=cand.q,
            anchor_q=anchor_q,
            reason=tuple(str(x) for x in reason),
            score=score,
            synthetic=cand.synthetic,
            source_id=tuple(cand.source_id),
        )
    face_q = ctx.chart.quantize(face_en[order]) if order.size else cand.q[:0]
    return OwnerCells(
        owner=ctx.partition,
        kind=spec.kind,
        cells=cells,
        level=level.astype(np.int8),
        spacing_m=np.array(
            [spec.density.levels[k].min_spacing_m for k in level], np.float64
        ).reshape(-1),
        site_key=np.array(
            [
                cell_site_key(world_id, spec.kind, CellKey(*map(int, row)))
                for row in cells
            ],
            dtype=np.uint64,
        ).reshape(-1),
        cause=tuple(str(c) for c in cause),
        cand_cell=cand.cell[order],
        cand_rank=rank.astype(np.int64),
        q=anchor_q[order],
        face_q=face_q,
        key=cand.key[order],
        score_q=score_q[order],
        synthetic=cand.synthetic[order],
        source_id=tuple(cand.source_id[i] for i in order),
        rejected=dict(sorted(rejected.items())),
        trace=trace,
    )


def _scores(
    ctx: PartitionContext,
    spec: SiteSpec,
    cells: np.ndarray,
    cand: _Candidates,
    idx: np.ndarray,
    en: np.ndarray,
    building_dist: np.ndarray,
) -> np.ndarray:
    weights = spec.scorers
    total = np.zeros(idx.size)
    if weights.get("tag_strength"):
        total += weights["tag_strength"] * cand.strength[idx]
    if weights.get("walk_access"):
        radius = spec.walk_radius_m
        length = ctx.roads.walkable_length_within(en, radius)
        node, _ = ctx.roads.nearest_walkable_node(en)
        component = np.where(
            node >= 0, ctx.roads.component_weight[np.maximum(node, 0)], 0.0
        )
        access = np.minimum(length / (_WALK_FULL_RADII * radius), 1.0)
        total += weights["walk_access"] * access * component
    if weights.get("cell_center"):
        rows = cells[cand.cell[idx]]
        span = np.left_shift(np.int64(1), GRID_BITS - rows[:, 1])
        lo = np.column_stack([rows[:, 0], rows[:, 2] * span, rows[:, 3] * span])
        hi = lo + np.column_stack([np.zeros_like(span), span - 1, span - 1])
        lo_en, hi_en = ctx.chart.to_local(lo), ctx.chart.to_local(hi)
        half_diag = 0.5 * np.linalg.norm(hi_en - lo_en, axis=1)
        center = 0.5 * (lo_en + hi_en)
        off = np.linalg.norm(en - center, axis=1) / half_diag
        total += weights["cell_center"] * (1.0 - np.minimum(off, 1.0))
    if weights.get("clearance"):
        room = (building_dist - spec.footprint_radius_m) / CLEARANCE_FULL_M
        total += weights["clearance"] * np.clip(room, 0.0, 1.0)
    if weights.get("urbanity"):
        total += weights["urbanity"] * ctx.fields.sample(spec.density.field, en)
    return total - spec.synthetic_penalty * cand.synthetic[idx]
