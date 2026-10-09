"""Point generators."""

from __future__ import annotations

from collections.abc import Mapping, Sequence

import numpy as np

from engine.pcg.grid import GRID_BITS, CellKey, as_canonical
from engine.pcg.keys import hash_rows, uniform
from engine.pcg.ops.context import OpContext
from engine.pcg.pointset import PointSet


def from_positions(
    ctx: OpContext,
    q: np.ndarray,
    source: str,
    attrs: Mapping[str, np.ndarray] | None = None,
) -> PointSet:
    """Wrap canonical positions; keys depend on (graph, source, position)."""
    q = as_canonical(q)
    return PointSet(
        q=q,
        en=ctx.chart.to_local(q),
        key=hash_rows(ctx.stream_seed("points", source), q),
        attrs=attrs or {},
    )


def jittered_grid(
    ctx: OpContext,
    cells: Sequence[CellKey],
    jitter: float = 1.0,
    stream: str = "grid",
) -> PointSet:
    """One point per cell, jittered inside it in integer grid space.

    A cell's point depends only on (seed, stream, cell), so every partition
    that evaluates the cell produces the same point. `jitter` is the fraction
    of the cell span the offset may cover, centered on the cell center.
    """
    if not 0.0 <= jitter <= 1.0:
        raise ValueError("jitter must be in [0, 1]")
    if not cells:
        return PointSet.empty({"synthetic": np.bool_})
    ids = np.array([(c.space, c.lod, c.u, c.v) for c in cells], dtype=np.int64)
    if np.unique(ids, axis=0).shape[0] != ids.shape[0]:
        raise ValueError("jittered_grid cells must be distinct")
    seed = ctx.stream_seed("jitter", stream)
    base = hash_rows(seed, ids)
    offsets = uniform(seed, np.stack([base, base ^ np.uint64(1)], axis=1))
    span = np.left_shift(np.int64(1), GRID_BITS - ids[:, 1])
    half = span >> 1
    # Offsets stay within [0, span) so the point never leaves its cell.
    delta = np.floor((offsets - 0.5) * jitter * span[:, None]).astype(np.int64)
    local = np.clip(half[:, None] + delta, 0, span[:, None] - 1)
    q = np.column_stack(
        [
            ids[:, 0],
            ids[:, 2] * span + local[:, 0],
            ids[:, 3] * span + local[:, 1],
        ]
    )
    return PointSet(
        q=q,
        en=ctx.chart.to_local(q),
        key=hash_rows(ctx.stream_seed("points", "synthetic", stream), ids),
        attrs={"synthetic": np.ones(len(cells), dtype=np.bool_)},
    )
