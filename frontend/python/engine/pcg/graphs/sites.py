"""Sites graph: rounds 2-3 over owner results, footprints, overrides, emission.

Round 1 (`site_cells`) ranks candidates per cell inside the cell's owner
partition. Bake partition P then gathers the owner results of every
partition its sites can depend on and runs, per kind in spec order:

2. Simultaneous suppression: a round-1 winner loses to any other winner
   closer than `min(spacing_a, spacing_b)` with a better `(score_q, key)`.
3. Refill: a suppressed cell takes its best-ranked candidate that keeps the
   pair threshold to every round-1 winner of other cells (not only round-2
   survivors; see `reach_m`). Conflicting refills are resolved by the same
   priority and losers stay empty.

Then sites of a later kind whose footprint overlaps an earlier kind's site
are dropped, aliases are applied, and moderation overrides last.
"""

from __future__ import annotations

import pickle
import time
from collections import OrderedDict
from collections.abc import Iterable, Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

from engine.pcg.context.partition import (
    ContextCache,
    ContextConfig,
    PartitionContext,
    context_cells,
)
from engine.pcg.domain import Chart, Domain
from engine.pcg.feature import Capability
from engine.pcg.geometry import points_ring_distance, ring_distance
from engine.pcg.graph import (
    DEFAULT_REGISTRY,
    Fallback,
    GraphDef,
    GraphRegistry,
    GraphStage,
    pcg_graph,
)
from engine.pcg.graphs.site_cells import (
    EMPTY,
    GRAPH_ID,
    RING_POINTS,
    OwnerCells,
    evaluate_owner,
)
from engine.pcg.graphs.sites_spec import SiteSpec, SitesSpec
from engine.pcg.grid import CellKey
from engine.pcg.keys import stable_hash_hex
from engine.pcg.overrides import (
    NO_OVERRIDES,
    OverrideError,
    SiteOverrides,
    format_site_key,
)
from engine.pcg.world import World

WINNER = "winner"
REFILL = "refill"

SUPPRESSED = "suppressed"
REFILL_CONFLICT = "refill_conflict"
FOOTPRINT_CONFLICT = "footprint_conflict"
OVERRIDE_REMOVE = "override_remove"

_MAX_OWNER_RINGS = 8
# Chart distances only prefilter pairs; the exact decision uses
# `pair_distance`, so the prefilter radius just needs headroom for chart
# distortion over a few kilometers.
_PREFILTER_SLACK = 1e-3
_PREFILTER_PAD_M = 1.0
# Neighbor partitions of the same LOD differ in size (most near cube-face
# corners); the first gather assumes they are at most this much larger and
# `_gather` widens when the gathered cells prove otherwise.
_NEIGHBOR_SIZE_FACTOR = 1.05


def context_config(spec: SitesSpec) -> ContextConfig:
    default = ContextConfig()
    return ContextConfig(margin_m=max(default.margin_m, spec.context_margin_m))


def reach_m(spec: SitesSpec, cell_diag_m: Mapping[str, float]) -> float:
    """Distance from P within which owner partitions can affect P's sites.

    For a kind with spacing s and candidate extent E (largest cell diagonal
    plus twice the anchor offset), a site's final status depends on:
    - suppression: winners within s;
    - refill: its cell's winner (within E), that winner's suppressors (s),
      and competing refills within s whose own cells reach E + s further.
    Hence 2s + E. Checking refills against every round-1 winner instead of
    round-2 survivors is what keeps this bounded; survivors would add
    another s per hop.

    A later kind also depends on earlier kinds' sites within r_k + r_j.
    Sites P must know lie within max footprint radius (halo) plus
    `max_move_m` (an override can move a site into P), and a candidate lies
    up to one anchor offset outside its owner partition.
    """
    chains: dict[str, float] = {}
    for k, site in enumerate(spec.sites):
        extent = cell_diag_m[site.kind] + 2.0 * site.anchor_offset_m
        own = 2.0 * site.density.max_spacing_m + extent
        inherited = [
            site.footprint_radius_m
            + other.footprint_radius_m
            + chains[other.kind]
            for other in spec.sites[:k]
        ]
        chains[site.kind] = max([own, *inherited])
    radius = max(s.footprint_radius_m for s in spec.sites)
    offset = max(s.anchor_offset_m for s in spec.sites)
    return max(chains.values()) + radius + spec.max_move_m + offset


# --- results -----------------------------------------------------------------


@dataclass(frozen=True, eq=False)
class SiteTable:
    """Final sites, columnar. `site_key` is the published identity (after
    aliases); `facing` is the vector from `from_q` to `face_q`, which stays
    the original anchor's facing when an override moves a site."""

    kind: tuple[str, ...]
    site_key: np.ndarray
    q: np.ndarray
    from_q: np.ndarray
    face_q: np.ndarray
    cell: np.ndarray
    level: np.ndarray
    spacing_m: np.ndarray
    footprint_m: np.ndarray
    score_q: np.ndarray
    synthetic: np.ndarray
    source_id: tuple[str, ...]
    status: tuple[str, ...]
    moved: np.ndarray
    owned: np.ndarray

    def __len__(self) -> int:
        return self.site_key.shape[0]

    def take(self, index: np.ndarray) -> SiteTable:
        index = np.asarray(index)
        if index.dtype == np.bool_:
            index = np.flatnonzero(index)
        return SiteTable(
            kind=tuple(self.kind[i] for i in index),
            site_key=self.site_key[index],
            q=self.q[index],
            from_q=self.from_q[index],
            face_q=self.face_q[index],
            cell=self.cell[index],
            level=self.level[index],
            spacing_m=self.spacing_m[index],
            footprint_m=self.footprint_m[index],
            score_q=self.score_q[index],
            synthetic=self.synthetic[index],
            source_id=tuple(self.source_id[i] for i in index),
            status=tuple(self.status[i] for i in index),
            moved=self.moved[index],
            owned=self.owned[index],
        )

    def yaw(self, chart: Chart) -> np.ndarray:
        """Counter-clockwise from chart east; 0 when no frontage is known."""
        if len(self) == 0:
            return np.zeros(0)
        d = chart.to_local(self.face_q) - chart.to_local(self.from_q)
        yaw = np.arctan2(d[:, 1], d[:, 0])
        return np.where(np.hypot(d[:, 0], d[:, 1]) > 1e-3, yaw, 0.0)

    def digest_rows(self) -> list[tuple]:
        return sorted(
            (
                self.kind[i],
                int(self.site_key[i]),
                tuple(int(x) for x in self.q[i]),
                tuple(int(x) for x in self.face_q[i]),
                self.status[i],
                bool(self.owned[i]),
            )
            for i in range(len(self))
        )


@dataclass(frozen=True)
class EmptyCell:
    kind: str
    cell: CellKey
    cause: str


@dataclass(frozen=True, eq=False)
class SitesResult:
    partition: CellKey
    sites: SiteTable
    empty: tuple[EmptyCell, ...]
    owners: tuple[CellKey, ...]
    reach_m: float
    fallbacks: frozenset[Fallback]
    graph_hash: str
    rejected: Mapping[str, Mapping[str, int]]
    timing_ms: Mapping[str, float] = field(default_factory=dict)

    @property
    def owned(self) -> SiteTable:
        return self.sites.take(self.sites.owned)

    @property
    def halo(self) -> SiteTable:
        return self.sites.take(~self.sites.owned)

    def outputs_hash(self) -> str:
        return stable_hash_hex(repr(self.owned.digest_rows()))


# --- memo --------------------------------------------------------------------


class CellsMemo:
    """Round-1 results per owner partition; in-memory LRU over an optional
    on-disk cache. Both are derived data and safe to delete."""

    def __init__(self, capacity: int = 4096, directory: Path | None = None):
        if capacity <= 0:
            raise ValueError("capacity must be positive")
        self._capacity = capacity
        self._entries: OrderedDict[str, tuple[OwnerCells, ...]] = OrderedDict()
        self._directory = directory
        self.hits = 0
        self.misses = 0

    def __len__(self) -> int:
        return len(self._entries)

    def get(self, key: str) -> tuple[OwnerCells, ...] | None:
        hit = self._entries.get(key)
        if hit is None and self._directory is not None:
            path = self._directory / f"{key}.pkl"
            if path.exists():
                with path.open("rb") as handle:
                    hit = pickle.load(handle)
                self._remember(key, hit)
        if hit is None:
            self.misses += 1
            return None
        self.hits += 1
        self._entries.move_to_end(key)
        return hit

    def put(self, key: str, value: tuple[OwnerCells, ...]) -> None:
        self._remember(key, value)
        if self._directory is not None:
            self._directory.mkdir(parents=True, exist_ok=True)
            tmp = self._directory / f"{key}.tmp"
            with tmp.open("wb") as handle:
                pickle.dump(value, handle, protocol=pickle.HIGHEST_PROTOCOL)
            tmp.replace(self._directory / f"{key}.pkl")

    def _remember(self, key: str, value: tuple[OwnerCells, ...]) -> None:
        self._entries[key] = value
        self._entries.move_to_end(key)
        while len(self._entries) > self._capacity:
            self._entries.popitem(last=False)


# --- selection ---------------------------------------------------------------


def _pairs(en: np.ndarray, radius: float) -> tuple[np.ndarray, np.ndarray]:
    if en.shape[0] < 2:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    pairs = cKDTree(en).query_pairs(radius, output_type="ndarray")
    return pairs[:, 0].astype(np.int64), pairs[:, 1].astype(np.int64)


def _cross_pairs(
    en_a: np.ndarray, en_b: np.ndarray, radius: float
) -> tuple[np.ndarray, np.ndarray]:
    if en_a.shape[0] == 0 or en_b.shape[0] == 0:
        return np.zeros(0, np.int64), np.zeros(0, np.int64)
    lists = cKDTree(en_b).query_ball_point(en_a, radius)
    counts = np.fromiter((len(x) for x in lists), np.int64, len(lists))
    i = np.repeat(np.arange(en_a.shape[0]), counts)
    j = np.fromiter((k for x in lists for k in x), np.int64, int(counts.sum()))
    return i, j


def _prefilter(radius: float) -> float:
    return radius * (1.0 + _PREFILTER_SLACK) + _PREFILTER_PAD_M


def _beats(score_q, key, i, j) -> np.ndarray:
    """Row-wise: does candidate i outrank candidate j?"""
    return (score_q[i] > score_q[j]) | (
        (score_q[i] == score_q[j]) & (key[i] < key[j])
    )


@dataclass
class _Kind:
    """One kind's owner results concatenated in owner order."""

    spec: SiteSpec
    cells: np.ndarray
    spacing: np.ndarray
    level: np.ndarray
    site_key: np.ndarray
    cause: list[str]
    cell: np.ndarray
    rank: np.ndarray
    q: np.ndarray
    face_q: np.ndarray
    key: np.ndarray
    score_q: np.ndarray
    synthetic: np.ndarray
    source_id: list[str]

    @classmethod
    def gather(cls, spec: SiteSpec, results: Sequence[OwnerCells]) -> _Kind:
        offsets = np.cumsum([0, *(r.n_cells for r in results)])[:-1]
        return cls(
            spec=spec,
            cells=np.concatenate([r.cells for r in results]),
            spacing=np.concatenate([r.spacing_m for r in results]),
            level=np.concatenate([r.level for r in results]),
            site_key=np.concatenate([r.site_key for r in results]),
            cause=[c for r in results for c in r.cause],
            cell=np.concatenate(
                [r.cand_cell + o for r, o in zip(results, offsets, strict=True)]
            ),
            rank=np.concatenate([r.cand_rank for r in results]),
            q=np.concatenate([r.q for r in results]).reshape(-1, 3),
            face_q=np.concatenate([r.face_q for r in results]).reshape(-1, 3),
            key=np.concatenate([r.key for r in results]),
            score_q=np.concatenate([r.score_q for r in results]),
            synthetic=np.concatenate([r.synthetic for r in results]),
            source_id=[s for r in results for s in r.source_id],
        )

    def _conflicts(
        self, domain: Domain, a: np.ndarray, b: np.ndarray
    ) -> np.ndarray:
        if a.size == 0:
            return np.zeros(0, np.bool_)
        d = domain.pair_distance(self.q[a], self.q[b])
        threshold = np.minimum(
            self.spacing[self.cell[a]], self.spacing[self.cell[b]]
        )
        return d < threshold

    def select(self, domain: Domain, en: np.ndarray) -> np.ndarray:
        """Indices of selected candidates; updates `cause` of empty cells."""
        radius = _prefilter(float(self.spacing.max()))
        winners = np.flatnonzero(self.rank == 0)
        i, j = _pairs(en[winners], radius)
        a, b = winners[i], winners[j]
        hit = self._conflicts(domain, a, b)
        a, b = a[hit], b[hit]
        loser = np.where(_beats(self.score_q, self.key, a, b), b, a)
        suppressed = np.zeros(self.rank.shape[0], np.bool_)
        suppressed[loser] = True
        survivors = winners[~suppressed[winners]]

        lost_cells = np.unique(self.cell[loser])
        pool = np.flatnonzero(np.isin(self.cell, lost_cells) & (self.rank > 0))
        i, j = _cross_pairs(en[pool], en[winners], radius)
        a, b = pool[i], winners[j]
        other = self.cell[a] != self.cell[b]
        a, b = a[other], b[other]
        blocked = np.zeros(self.rank.shape[0], np.bool_)
        blocked[a[self._conflicts(domain, a, b)]] = True
        valid = pool[~blocked[pool]]
        # Candidates are grouped by (cell, rank), so the first valid row of
        # each cell is its best remaining candidate.
        first = np.ones(valid.size, np.bool_)
        first[1:] = self.cell[valid[1:]] != self.cell[valid[:-1]]
        picks = valid[first]

        i, j = _pairs(en[picks], radius)
        a, b = picks[i], picks[j]
        hit = self._conflicts(domain, a, b)
        a, b = a[hit], b[hit]
        refill_lost = np.where(_beats(self.score_q, self.key, a, b), b, a)
        kept = picks[~np.isin(picks, refill_lost)]

        for c in lost_cells:
            self.cause[c] = SUPPRESSED
        for c in self.cell[refill_lost]:
            self.cause[c] = REFILL_CONFLICT
        for c in self.cell[kept]:
            self.cause[c] = EMPTY
        return np.concatenate([survivors, kept])


def _diag(chart: Chart, row: np.ndarray) -> float:
    ring = chart.cell_polygon(CellKey(*(int(x) for x in row)))
    return float(
        max(
            np.linalg.norm(ring[2] - ring[0]),
            np.linalg.norm(ring[3] - ring[1]),
        )
    )


# --- runner ------------------------------------------------------------------


class SitesRunner:
    """Bakes the sites graph for partitions of one world.

    Holds the context cache and round-1 memo, so baking neighboring
    partitions with one runner reuses every owner's work (the warm path).
    """

    def __init__(
        self,
        world: World,
        spec: SitesSpec,
        overrides: SiteOverrides = NO_OVERRIDES,
        contexts: ContextCache | None = None,
        memo: CellsMemo | None = None,
        registry: GraphRegistry = DEFAULT_REGISTRY,
    ):
        self.world = world
        self.spec = spec
        self.overrides = overrides
        self.graph: GraphDef = registry.get(GRAPH_ID)
        self.fallbacks = self.graph.active_fallbacks(world.source.capabilities)
        self.config = context_config(spec)
        self.graph_hash = self.graph.hash(spec, overrides.input_hashes())
        # Round 1 sees overrides only through the owner's forbidden cells
        # (part of each memo key), so remove/move/alias edits keep the memo.
        self._round1_hash = self.graph.hash(spec, {})
        self.contexts = contexts if contexts is not None else ContextCache(64)
        self.memo = memo if memo is not None else CellsMemo()

    # Round 1 -------------------------------------------------------------

    def memo_keys(self, owners: Sequence[CellKey]) -> list[str]:
        groups = [context_cells(self.world, o, self.config) for o in owners]
        source = self.world.source
        # Sources may batch the lookup (one DB round trip for all owners).
        batched = getattr(source, "inputs_hashes", None)
        inputs = (
            batched(groups)
            if batched is not None
            else [source.inputs_hash(g) for g in groups]
        )
        fallbacks = sorted(str(f) for f in self.fallbacks)
        return [
            stable_hash_hex(
                self.world.world_id,
                self.world.domain.domain_id,
                self.world.seed,
                owner,
                digest,
                self.config.hash(),
                self._round1_hash,
                fallbacks,
                self.overrides.forbid_within(owner).tolist(),
            )
            for owner, digest in zip(owners, inputs, strict=True)
        ]

    def inputs_hash(self, owners: Sequence[CellKey]) -> str:
        """Source digest of every cell the owners' contexts read; a result
        over these owners is stale exactly when this changes."""
        cells = {
            cell
            for owner in owners
            for cell in context_cells(self.world, owner, self.config)
        }
        return self.world.source.inputs_hash(sorted(cells))

    def owner_cells(
        self,
        owner: CellKey,
        detailed: bool = False,
        memo_key: str | None = None,
    ) -> tuple[OwnerCells, ...]:
        """Round-1 results of every kind for `owner`, in spec order.

        Detailed (traced) results bypass the memo in both directions.
        """
        key = None
        if not detailed:
            key = memo_key or self.memo_keys([owner])[0]
        if key is not None:
            hit = self.memo.get(key)
            if hit is not None:
                return hit
        ctx = self.contexts.get(self.world, owner, self.config)
        forbid = self.overrides.forbid_within(owner)
        result = tuple(
            evaluate_owner(
                ctx,
                self.world.domain,
                self.world.world_id,
                self.world.seed,
                site,
                self.fallbacks,
                forbid,
                detailed=detailed,
            )
            for site in self.spec.sites
        )
        if key is not None:
            self.memo.put(key, result)
        return result

    # Owners ---------------------------------------------------------------

    def _owners_within(
        self, partition: CellKey, chart: Chart, distance: float
    ) -> list[CellKey]:
        domain = self.world.domain
        border = chart.cell_polygon(partition)
        owners, seen = [partition], {partition}
        for ring in range(1, _MAX_OWNER_RINGS + 1):
            fresh = [
                c for c in domain.neighbors(partition, ring) if c not in seen
            ]
            seen.update(fresh)
            near = [
                c
                for c in fresh
                if ring_distance(border, chart.cell_polygon(c)) <= distance
            ]
            if not near:
                return sorted(owners)
            owners.extend(near)
        raise ValueError(
            f"sites reach {distance:.0f} m needs more than {_MAX_OWNER_RINGS} "
            f"partition rings around {partition}; reduce spacing or cell sizes"
        )

    def _initial_diag(
        self, partition: CellKey, chart: Chart
    ) -> dict[str, float]:
        domain = self.world.domain
        ring = chart.cell_polygon(partition)
        diag = max(
            np.linalg.norm(ring[2] - ring[0]), np.linalg.norm(ring[3] - ring[1])
        )
        out = {}
        for site in self.spec.sites:
            lod = max(
                partition.lod,
                domain.lod_for_size(site.density.levels[0].cell_m, partition),
            )
            out[site.kind] = (
                float(diag)
                * _NEIGHBOR_SIZE_FACTOR
                / (1 << (lod - partition.lod))
            )
        return out

    def _gather(
        self, partition: CellKey, chart: Chart
    ) -> tuple[list[CellKey], dict[CellKey, tuple[OwnerCells, ...]], float]:
        """Owners within reach, widening until the reach computed from the
        gathered cells is covered."""
        diag = self._initial_diag(partition, chart)
        results: dict[CellKey, tuple[OwnerCells, ...]] = {}
        while True:
            reach = reach_m(self.spec, diag)
            owners = self._owners_within(partition, chart, reach)
            fresh = [o for o in owners if o not in results]
            for owner, key in zip(fresh, self.memo_keys(fresh), strict=True):
                results[owner] = self.owner_cells(owner, memo_key=key)
            actual = {}
            for k, site in enumerate(self.spec.sites):
                biggest = 0.0
                for owner in owners:
                    cells = results[owner][k].cells
                    row = cells[np.argmin(cells[:, 1])]
                    biggest = max(biggest, _diag(chart, row))
                actual[site.kind] = biggest
            if all(actual[k] <= diag[k] for k in diag):
                return owners, results, reach
            diag = {k: max(diag[k], actual[k]) for k in diag}

    # Rounds 2-3 and the rest --------------------------------------------

    def run(self, partition: CellKey) -> SitesResult:
        if partition.lod != self.world.partition_lod:
            raise ValueError(
                f"partition lod {partition.lod} != world partition_lod "
                f"{self.world.partition_lod}"
            )
        domain = self.world.domain
        t0 = time.perf_counter()
        chart = domain.chart(partition)
        owners, results, reach = self._gather(partition, chart)
        t1 = time.perf_counter()

        border = chart.cell_polygon(partition)
        # Sites far from P are computed from incomplete neighborhoods; they
        # only feed decisions inside the reach and are dropped at emission.
        tables: list[SiteTable] = []
        causes: list[tuple[str, np.ndarray, list[str]]] = []
        for k, site in enumerate(self.spec.sites):
            kind = _Kind.gather(site, [results[o][k] for o in owners])
            en = chart.to_local(kind.q)
            chosen = (
                kind.select(domain, en)
                if kind.q.shape[0]
                else np.zeros(0, np.int64)
            )
            chosen = self._drop_footprint_conflicts(
                kind, chosen, en, tables, chart
            )
            tables.append(self._table(kind, chosen))
            causes.append((site.kind, kind.cells, kind.cause))

        sites = concat_tables(tables)
        sites, removed = self._apply_overrides(sites)
        owned = partition.contains(sites.q)
        en = chart.to_local(sites.q)
        radius = sites.footprint_m * (1.0 + _PREFILTER_SLACK) + _PREFILTER_PAD_M
        halo = ~owned & (points_ring_distance(en, border) <= radius)
        sites = _with_owned(sites, owned).take(owned | halo)
        empty = self._empty_cells(partition, causes, removed)
        t2 = time.perf_counter()
        rejected = {
            site.kind: results[partition][k].rejected
            for k, site in enumerate(self.spec.sites)
        }
        result = SitesResult(
            partition=partition,
            sites=sites,
            empty=empty,
            owners=tuple(owners),
            reach_m=reach,
            fallbacks=self.fallbacks,
            graph_hash=self.graph_hash,
            rejected=rejected,
            timing_ms={
                "gather": (t1 - t0) * 1e3,
                "select": (t2 - t1) * 1e3,
                "total": (t2 - t0) * 1e3,
            },
        )
        return result

    def _drop_footprint_conflicts(
        self,
        kind: _Kind,
        chosen: np.ndarray,
        en: np.ndarray,
        earlier: list[SiteTable],
        chart: Chart,
    ) -> np.ndarray:
        """Earlier kinds win footprint overlaps (spec order is priority)."""
        domain = self.world.domain
        r = kind.spec.footprint_radius_m
        for table in earlier:
            if len(table) == 0 or chosen.size == 0:
                continue
            reach = r + float(table.footprint_m.max())
            ref = table.q
            i, j = _cross_pairs(
                en[chosen], chart.to_local(ref), _prefilter(reach)
            )
            d = domain.pair_distance(kind.q[chosen[i]], ref[j])
            hit = d < r + table.footprint_m[j]
            lost = np.unique(i[hit])
            for c in kind.cell[chosen[lost]]:
                kind.cause[c] = f"{FOOTPRINT_CONFLICT}:{table.kind[0]}"
            chosen = np.delete(chosen, lost)
        return chosen

    def _table(self, kind: _Kind, chosen: np.ndarray) -> SiteTable:
        n = chosen.size
        cell = kind.cell[chosen]
        return SiteTable(
            kind=(kind.spec.kind,) * n,
            site_key=kind.site_key[cell],
            q=kind.q[chosen],
            from_q=kind.q[chosen],
            face_q=kind.face_q[chosen],
            cell=kind.cells[cell],
            level=kind.level[cell],
            spacing_m=kind.spacing[cell],
            footprint_m=np.full(n, kind.spec.footprint_radius_m),
            score_q=kind.score_q[chosen],
            synthetic=kind.synthetic[chosen],
            source_id=tuple(kind.source_id[i] for i in chosen),
            status=tuple(
                WINNER if kind.rank[i] == 0 else REFILL for i in chosen
            ),
            moved=np.zeros(n, np.bool_),
            owned=np.zeros(n, np.bool_),
        )

    def _apply_overrides(
        self, sites: SiteTable
    ) -> tuple[SiteTable, set[tuple[str, CellKey]]]:
        o = self.overrides
        keys = sites.site_key.copy()
        for i, key in enumerate(keys.tolist()):
            keys[i] = o.aliases.get(key, key)
        removed = np.array([k in o.remove for k in keys.tolist()], np.bool_)
        removed_cells = {
            (sites.kind[i], CellKey(*(int(x) for x in sites.cell[i])))
            for i in np.flatnonzero(removed)
        }
        q = sites.q.copy()
        moved = sites.moved.copy()
        for i, key in enumerate(keys.tolist()):
            target = o.move.get(key)
            if target is None:
                continue
            target = np.array([target], dtype=np.int64)
            shift = float(
                self.world.domain.pair_distance(q[i : i + 1], target)[0]
            )
            if shift > self.spec.max_move_m:
                raise OverrideError(
                    f"move of {format_site_key(key)} is {shift:.0f} m; "
                    f"max_move_m is {self.spec.max_move_m:.0f}"
                )
            q[i] = target[0]
            moved[i] = True
        sites = SiteTable(
            **{**sites.__dict__, "site_key": keys, "q": q, "moved": moved}
        )
        return sites.take(~removed), removed_cells

    def _empty_cells(
        self,
        partition: CellKey,
        causes: list[tuple[str, np.ndarray, list[str]]],
        removed: set[tuple[str, CellKey]],
    ) -> tuple[EmptyCell, ...]:
        out = []
        for kind, cells, cause in causes:
            shift = cells[:, 1] - partition.lod
            mine = (
                (cells[:, 0] == partition.space)
                & (cells[:, 2] >> shift == partition.u)
                & (cells[:, 3] >> shift == partition.v)
            )
            for c in np.flatnonzero(mine):
                key = CellKey(*(int(x) for x in cells[c]))
                if (kind, key) in removed:
                    out.append(EmptyCell(kind, key, OVERRIDE_REMOVE))
                elif cause[c] != EMPTY:
                    out.append(EmptyCell(kind, key, cause[c]))
        return tuple(out)

    # Validation ---------------------------------------------------------

    def validate(self, result: SitesResult, check_safety: bool = True) -> None:
        """Invariants of one partition's result; raises on the first breach.

        Checks unique keys, at most one site per (kind, cell), pair
        thresholds within each kind and footprint separation across kinds
        (including halo sites), owned sites inside the partition, and, for
        real-world worlds, that no unmoved footprint touches the access mask.
        """
        sites = result.sites
        domain = self.world.domain
        if np.unique(sites.site_key).shape[0] != len(sites):
            raise ValueError("duplicate site keys")
        slots = {
            (sites.kind[i], tuple(sites.cell[i])) for i in range(len(sites))
        }
        if len(slots) != len(sites):
            raise ValueError("more than one site in a cell")
        if not np.array_equal(sites.owned, result.partition.contains(sites.q)):
            raise ValueError("owned flag disagrees with partition membership")
        n = len(sites)
        if n >= 2:
            en = domain.chart(result.partition).to_local(sites.q)
            reach = max(
                float(sites.spacing_m.max()), 2 * sites.footprint_m.max()
            )
            i, j = _pairs(en, _prefilter(reach))
            d = domain.pair_distance(sites.q[i], sites.q[j])
            kind = np.array(sites.kind, dtype=object)
            same = kind[i] == kind[j]
            unmoved = ~(sites.moved[i] | sites.moved[j])
            threshold = np.minimum(sites.spacing_m[i], sites.spacing_m[j])
            bad = same & unmoved & (d < threshold)
            if bad.any():
                k = int(np.flatnonzero(bad)[0])
                raise ValueError(
                    f"{kind[i[k]]} sites {d[k]:.1f} m apart, threshold "
                    f"{threshold[k]:.1f} m"
                )
            overlap = (
                ~same
                & unmoved
                & (d < sites.footprint_m[i] + sites.footprint_m[j])
            )
            if overlap.any():
                raise ValueError("footprints of different kinds overlap")
        if check_safety and self.world.real_world and n:
            ctx = self.contexts.get(self.world, result.partition, self.config)
            bad = footprint_violations(ctx, sites)
            if bad:
                key, category = bad[0]
                raise ValueError(
                    f"site {format_site_key(key)} touches the access mask "
                    f"({category})"
                )


def footprint_violations(
    ctx: PartitionContext, sites: SiteTable
) -> list[tuple[int, str]]:
    """(site_key, category) of unmoved owned sites whose footprint touches
    the access mask; moderators own the positions of moved sites.

    Probes the same center + rim points as the round-1 filter, so a
    violation here means a bug, not sampling noise."""
    index = np.flatnonzero(sites.owned & ~sites.moved)
    if index.size == 0:
        return []
    en = ctx.chart.to_local(sites.q[index])
    angle = 2.0 * np.pi * np.arange(RING_POINTS) / RING_POINTS
    rim = np.column_stack([np.cos(angle), np.sin(angle)])
    probes = en[:, None, :] + rim[None] * sites.footprint_m[index, None, None]
    probes = np.concatenate([en[:, None, :], probes], axis=1)
    category = ctx.access.query(probes.reshape(-1, 2)).reshape(index.size, -1)
    names = ctx.access.policy.categories
    out = []
    for row, i in enumerate(index):
        hit = category[row][category[row] >= 0]
        if hit.size:
            out.append((int(sites.site_key[i]), names[int(hit.min())]))
    return out


def concat_tables(tables: Iterable[SiteTable]) -> SiteTable:
    tables = list(tables)
    return SiteTable(
        kind=tuple(k for t in tables for k in t.kind),
        site_key=np.concatenate([t.site_key for t in tables]).astype(np.uint64),
        q=np.concatenate([t.q for t in tables]).reshape(-1, 3),
        from_q=np.concatenate([t.from_q for t in tables]).reshape(-1, 3),
        face_q=np.concatenate([t.face_q for t in tables]).reshape(-1, 3),
        cell=np.concatenate([t.cell for t in tables]).reshape(-1, 4),
        level=np.concatenate([t.level for t in tables]),
        spacing_m=np.concatenate([t.spacing_m for t in tables]),
        footprint_m=np.concatenate([t.footprint_m for t in tables]),
        score_q=np.concatenate([t.score_q for t in tables]),
        synthetic=np.concatenate([t.synthetic for t in tables]),
        source_id=tuple(s for t in tables for s in t.source_id),
        status=tuple(s for t in tables for s in t.status),
        moved=np.concatenate([t.moved for t in tables]),
        owned=np.concatenate([t.owned for t in tables]),
    )


def _with_owned(sites: SiteTable, owned: np.ndarray) -> SiteTable:
    return SiteTable(**{**sites.__dict__, "owned": np.asarray(owned, np.bool_)})


# --- outputs and registration ------------------------------------------------


@dataclass(frozen=True)
class SitesBake:
    """Graph context for `sites_graph`: the runner and the partition."""

    runner: SitesRunner
    partition: CellKey


@pcg_graph(
    GRAPH_ID,
    version=1,
    stage=GraphStage.STRUCTURE,
    requires={
        Capability.POIS: Fallback.SYNTHETIC_ONLY,
        Capability.WALKABILITY: Fallback.ALL_WALKABLE,
    },
)
def sites_graph(bake: SitesBake, _spec: Any) -> SitesResult:
    return bake.runner.run(bake.partition)
