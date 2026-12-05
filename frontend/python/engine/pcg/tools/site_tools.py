"""Review tools for the sites graph: `pcg explain` traces and `pcg stats`."""

from __future__ import annotations

import time
from collections import Counter
from collections.abc import Mapping, Sequence
from typing import Any

import numpy as np

from engine.pcg.context.partition import PartitionContext
from engine.pcg.domain import Domain
from engine.pcg.geometry import ring_distance
from engine.pcg.graphs.site_cells import OwnerCells
from engine.pcg.graphs.sites import (
    SitesResult,
    SitesRunner,
    SiteTable,
    concat_tables,
    footprint_violations,
)
from engine.pcg.grid import CellKey, cells_of
from engine.pcg.overrides import format_site_key

# Urbanity classes for realism and coverage metrics (lower bounds).
URBANITY_CLASSES = (("rural", 0.0), ("town", 0.3), ("city", 0.6))
_COVERAGE_LIMIT_M = 3000.0


def urbanity_class(value: np.ndarray) -> np.ndarray:
    names = np.array([name for name, _ in URBANITY_CLASSES], dtype=object)
    bounds = np.array([lo for _, lo in URBANITY_CLASSES])
    index = np.searchsorted(bounds, np.asarray(value), side="right") - 1
    return names[np.maximum(index, 0)]


def spacing_ratios(domain: Domain, sites: SiteTable) -> np.ndarray:
    """Nearest same-kind distance / pair threshold per site (inf if alone)."""
    out = np.full(len(sites), np.inf)
    kinds = np.array(sites.kind, dtype=object)
    for kind in sorted(set(sites.kind)):
        idx = np.flatnonzero(kinds == kind)
        if idx.size < 2:
            continue
        a, b = np.triu_indices(idx.size, 1)
        d = domain.pair_distance(sites.q[idx[a]], sites.q[idx[b]])
        thr = np.minimum(sites.spacing_m[idx[a]], sites.spacing_m[idx[b]])
        np.minimum.at(out, idx[a], d / thr)
        np.minimum.at(out, idx[b], d / thr)
    return out


def walk_coverage(
    ctx: PartitionContext, sites: SiteTable, kind: str
) -> tuple[np.ndarray, np.ndarray]:
    """(walk distance to the nearest `kind` site, urbanity) per walkable node
    inside the partition; inf beyond the loaded road graph or the limit."""
    roads = ctx.roads
    labels = roads.walkable_components()
    nodes = np.flatnonzero((labels >= 0) & ctx.in_partition(roads.node_en))
    urbanity = ctx.fields.sample("urbanity", roads.node_en[nodes])
    mine = np.flatnonzero(np.array(sites.kind, dtype=object) == kind)
    if mine.size == 0 or nodes.size == 0:
        return np.full(nodes.size, np.inf), urbanity
    source, _ = roads.nearest_walkable_node(ctx.chart.to_local(sites.q[mine]))
    dist = roads.walk_distances(source[source >= 0], _COVERAGE_LIMIT_M)
    return dist[nodes], urbanity


def _percentiles(values: np.ndarray) -> dict[str, Any]:
    if values.size == 0:
        return {"nodes": 0}
    finite = np.isfinite(values)

    def pct(q: float) -> float | None:
        # Unreached nodes are inf; a percentile among them is reported as
        # None (inf - inf interpolation would only produce nan).
        with np.errstate(invalid="ignore"):
            v = float(np.percentile(values, q))
        return round(v, 1) if np.isfinite(v) else None

    return {
        "nodes": int(values.size),
        "p50_m": pct(50),
        "p95_m": pct(95),
        "unreached": round(float(1.0 - finite.mean()), 4),
    }


def site_stats(
    runner: SitesRunner, partitions: Sequence[CellKey]
) -> dict[str, Any]:
    """Quality metrics over `partitions`, plus cold and warm timing.

    Cold is the first pass with the runner's caches as given; with a fresh
    runner that is a region bake from scratch, where each owner's round 1 runs
    once and is shared by its neighbors. Warm is a second pass, which must
    reproduce the first exactly.
    """
    partitions = sorted(set(partitions))
    results: dict[CellKey, SitesResult] = {}
    cold, warm = [], []
    for p in partitions:
        t = time.perf_counter()
        results[p] = runner.run(p)
        cold.append((time.perf_counter() - t) * 1e3)
    for p in partitions:
        t = time.perf_counter()
        again = runner.run(p)
        warm.append((time.perf_counter() - t) * 1e3)
        if again.outputs_hash() != results[p].outputs_hash():
            raise AssertionError(f"warm rerun of {p} changed its outputs")

    kinds = [s.kind for s in runner.spec.sites]
    domain = runner.world.domain
    violations = []
    gaps = {k: Counter() for k in kinds}
    counts = {k: Counter() for k in kinds}
    real = {k: Counter() for k in kinds}
    coverage = {k: {name: [] for name, _ in URBANITY_CLASSES} for k in kinds}
    min_ratio = np.inf
    fallbacks: set[str] = set()
    for p, result in results.items():
        runner.validate(result, check_safety=False)
        ctx = runner.contexts.get(runner.world, p, runner.config)
        violations += [
            {"partition": str(p), "site_key": format_site_key(k), "category": c}
            for k, c in footprint_violations(ctx, result.sites)
        ]
        ratios = spacing_ratios(domain, result.sites)
        if ratios.size:
            min_ratio = min(min_ratio, float(ratios.min()))
        fallbacks.update(str(f) for f in result.fallbacks)
        for cell in result.empty:
            gaps[cell.kind][cell.cause.split(":")[0]] += 1
        owned = result.owned
        if len(owned):
            cls = urbanity_class(
                ctx.fields.sample("urbanity", ctx.chart.to_local(owned.q))
            )
            for i in range(len(owned)):
                counts[owned.kind[i]][cls[i]] += 1
                real[owned.kind[i]][cls[i]] += int(not owned.synthetic[i])
        nearby = _sites_near(results, runner, p)
        for kind in kinds:
            dist, urbanity = walk_coverage(ctx, nearby, kind)
            cls = urbanity_class(urbanity)
            for name, _ in URBANITY_CLASSES:
                coverage[kind][name].append(dist[cls == name])

    report: dict[str, Any] = {
        "partitions": len(results),
        "fallbacks": sorted(fallbacks),
        "safety_violations": violations,
        "min_spacing_ratio": (
            round(min_ratio, 4) if np.isfinite(min_ratio) else None
        ),
        "timing_ms": {
            "cold_mean": round(float(np.mean(cold)), 1),
            "cold_first": round(cold[0], 1),
            "cold_max": round(float(np.max(cold)), 1),
            "warm_mean": round(float(np.mean(warm)), 1),
            "warm_max": round(float(np.max(warm)), 1),
        },
        "owners_per_partition": round(
            float(np.mean([len(r.owners) for r in results.values()])), 1
        ),
        "reach_m": round(max(r.reach_m for r in results.values()), 1),
        "memo": {"hits": runner.memo.hits, "misses": runner.memo.misses},
        "kinds": {},
    }
    for kind in kinds:
        total = sum(counts[kind].values())
        report["kinds"][kind] = {
            "sites": total,
            "by_urbanity": dict(sorted(counts[kind].items())),
            "real_poi_rate": (
                round(sum(real[kind].values()) / total, 4) if total else None
            ),
            "real_poi_rate_by_urbanity": {
                c: round(real[kind][c] / n, 4)
                for c, n in sorted(counts[kind].items())
            },
            "empty_cells": dict(sorted(gaps[kind].items())),
            "coverage_walk": {
                name: _percentiles(np.concatenate(parts))
                for name, parts in coverage[kind].items()
            },
        }
    return report


def _sites_near(
    results: Mapping[CellKey, SitesResult], runner: SitesRunner, p: CellKey
) -> SiteTable:
    """Owned sites of P and its baked neighbors plus P's halo: the sites a
    walker inside P can plausibly reach first."""
    near = {p, *runner.world.domain.neighbors(p, 1)}
    tables = [results[c].owned for c in sorted(near) if c in results]
    return concat_tables([*tables, results[p].halo])


# --- explain -----------------------------------------------------------------


def explain(
    runner: SitesRunner, q: np.ndarray, radius_m: float = 150.0
) -> dict[str, Any]:
    """Trace every candidate within `radius_m` of `q` through all rounds."""
    domain = runner.world.domain
    q = np.asarray(q, dtype=np.int64).reshape(1, 3)
    partition = cells_of(q, runner.world.partition_lod)[0]
    chart = domain.chart(partition)
    point = chart.to_local(q)
    offset = max(s.anchor_offset_m for s in runner.spec.sites)
    owners = [partition] + [
        c
        for c in domain.neighbors(partition, 1)
        if ring_distance(point, chart.cell_polygon(c)) <= radius_m + offset
    ]
    picked: dict[tuple[str, tuple[int, ...]], str] = {}
    causes: dict[tuple[str, CellKey], str] = {}
    for owner in owners:
        result = runner.run(owner)
        for e in result.empty:
            causes[(e.kind, e.cell)] = e.cause
        sites = result.owned
        for i in range(len(sites)):
            picked[(sites.kind[i], tuple(sites.from_q[i].tolist()))] = (
                sites.status[i]
            )
    rows: list[dict[str, Any]] = []
    for owner in sorted(owners):
        for cells in runner.owner_cells(owner, detailed=True):
            rows += _trace_rows(domain, cells, q, radius_m, picked, causes)
    rows.sort(key=lambda r: (r["distance_m"], r["kind"], r["candidate_key"]))
    return {"partition": str(partition), "candidates": rows}


def _trace_rows(
    domain: Domain,
    cells: OwnerCells,
    q: np.ndarray,
    radius_m: float,
    picked: Mapping[tuple[str, tuple[int, ...]], str],
    causes: Mapping[tuple[str, CellKey], str],
) -> list[dict[str, Any]]:
    trace = cells.trace
    n = len(trace.key)
    if n == 0:
        return []
    target = np.repeat(q, n, axis=0)
    to_anchor = domain.pair_distance(trace.anchor_q, target)
    near = np.minimum(domain.pair_distance(trace.source_q, target), to_anchor)
    ranks = dict(zip(cells.key.tolist(), cells.cand_rank.tolist(), strict=True))
    rows = []
    for i in np.flatnonzero(near <= radius_m):
        cell = cells.cell_key(int(trace.cell[i]))
        reason = trace.reason[i]
        if reason:
            round1, final = reason, "rejected"
        else:
            rank = ranks.get(int(trace.key[i]))
            round1 = "beyond_refill_depth" if rank is None else f"rank {rank}"
            status = picked.get((cells.kind, tuple(trace.anchor_q[i].tolist())))
            final = (
                f"site:{status}"
                if status
                else causes.get((cells.kind, cell), "lost_in_cell")
            )
        rows.append(
            {
                "kind": cells.kind,
                "candidate_key": format_site_key(trace.key[i]),
                "source_id": trace.source_id[i] or None,
                "synthetic": bool(trace.synthetic[i]),
                "cell": str(cell),
                "site_key": format_site_key(cells.site_key[trace.cell[i]]),
                "distance_m": round(float(to_anchor[i]), 1),
                "round1": round1,
                "score": round(float(trace.score[i]), 4),
                "final": final,
            }
        )
    return rows
