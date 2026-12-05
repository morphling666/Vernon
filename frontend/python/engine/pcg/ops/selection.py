"""Deterministic ranking and per-cell selection."""

from __future__ import annotations

import numpy as np

from engine.pcg.keys import quantize_score
from engine.pcg.ops.cells import cell_columns
from engine.pcg.ops.context import OpContext
from engine.pcg.pointset import PointSet


def rank_order(points: PointSet, score_attr: str = "score") -> np.ndarray:
    """Indices best-first by `(score_q desc, key asc)`; total and stable."""
    score_q = quantize_score(points.attr(score_attr))
    return np.lexsort((points.key, -score_q))


def top_k_per_cell(
    points: PointSet,
    ctx: OpContext,
    k: int = 1,
    score_attr: str = "score",
) -> PointSet:
    """Best `k` points per assigned cell (see `assign_cells`).

    Output is ordered by cell, then rank, independent of input order.
    """
    if k < 1:
        raise ValueError("k must be >= 1")
    if len(points) == 0:
        return points
    cells = cell_columns(points)
    score_q = quantize_score(points.attr(score_attr))
    order = np.lexsort(
        (
            points.key,
            -score_q,
            cells[:, 3],
            cells[:, 2],
            cells[:, 1],
            cells[:, 0],
        )
    )
    sorted_cells = cells[order]
    starts = np.ones(len(order), dtype=np.bool_)
    starts[1:] = np.any(sorted_cells[1:] != sorted_cells[:-1], axis=1)
    group_start = np.maximum.accumulate(
        np.where(starts, np.arange(len(order)), 0)
    )
    rank = np.arange(len(order)) - group_start
    winners = order[rank < k]
    ctx.reject(
        "top_k_per_cell", "outranked_in_cell", points.key[order[rank >= k]]
    )
    return points.take(winners)
