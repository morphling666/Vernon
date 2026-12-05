"""Filters. Every rejection is recorded with a reason code (C9)."""

from __future__ import annotations

from collections.abc import Sequence

import numpy as np

from engine.pcg.grid import CellKey
from engine.pcg.ops.context import OpContext
from engine.pcg.pointset import PointSet


def keep_where(
    points: PointSet,
    ctx: OpContext,
    mask: np.ndarray,
    reason: str,
    stage: str = "keep_where",
) -> PointSet:
    mask = np.asarray(mask, dtype=np.bool_)
    if mask.shape != (len(points),):
        raise ValueError(f"mask shape {mask.shape} != ({len(points)},)")
    ctx.reject(stage, reason, points.key[~mask])
    return points.take(mask)


def inside_cells(
    points: PointSet,
    ctx: OpContext,
    cells: Sequence[CellKey],
    core_fraction: float = 1.0,
) -> PointSet:
    """Keep points inside the centered `core_fraction` square of any cell.

    Margins are integer grid steps, so membership is exact and identical in
    every partition.
    """
    if not 0.0 < core_fraction <= 1.0:
        raise ValueError("core_fraction must be in (0, 1]")
    keep = np.zeros(len(points), dtype=np.bool_)
    q = points.q
    for cell in cells:
        i0, j0, i1, j1 = cell.grid_bounds()
        margin = int(cell.span * (1.0 - core_fraction)) >> 1
        keep |= (
            (q[:, 0] == cell.space)
            & (q[:, 1] >= i0 + margin)
            & (q[:, 1] < i1 - margin)
            & (q[:, 2] >= j0 + margin)
            & (q[:, 2] < j1 - margin)
        )
    return keep_where(points, ctx, keep, "outside_cells", "inside_cells")
