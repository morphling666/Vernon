"""Cell membership attributes."""

from __future__ import annotations

import numpy as np

from engine.pcg.grid import GRID_BITS, CellKey
from engine.pcg.pointset import PointSet

CELL_ATTRS = ("cell_lod", "cell_u", "cell_v")


def assign_cells(points: PointSet, lod: int | np.ndarray) -> PointSet:
    """Add `cell_lod`, `cell_u`, `cell_v` from exact grid shifts.

    `lod` may be per point, which is how density levels give neighboring
    points different cell sizes.
    """
    lod = np.broadcast_to(np.asarray(lod, dtype=np.int64), (len(points),))
    if np.any((lod < 0) | (lod > GRID_BITS)):
        raise ValueError("cell lod out of range")
    shift = GRID_BITS - lod
    return (
        points.with_attr("cell_lod", lod.astype(np.int8))
        .with_attr("cell_u", points.q[:, 1] >> shift)
        .with_attr("cell_v", points.q[:, 2] >> shift)
    )


def cell_columns(points: PointSet) -> np.ndarray:
    """(N, 4) int64 rows `(space, lod, u, v)` of the assigned cells."""
    return np.column_stack(
        [
            points.q[:, 0],
            points.attr("cell_lod").astype(np.int64),
            points.attr("cell_u"),
            points.attr("cell_v"),
        ]
    )


def cell_keys_of(points: PointSet) -> list[CellKey]:
    """Distinct assigned cells, sorted."""
    unique = np.unique(cell_columns(points), axis=0)
    return [CellKey(*(int(x) for x in row)) for row in unique]
