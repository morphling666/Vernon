"""Grid modules and input windowing.

A module with `grid` set runs over a batch of cells: its first argument is
the cells, and every other input that is `Windowed` reaches its `forward` as
one window per cell, cut to the cell's bounds grown by the module's `halo`.
The halo is what a cell's output depends on beyond its bounds (a blend
radius, an influence reach), declared once on the module instead of each
stage cutting its inputs by hand.
"""

from __future__ import annotations

from collections.abc import Sequence
from dataclasses import dataclass
from typing import Any, Protocol, runtime_checkable

import numpy as np


@dataclass(frozen=True, eq=False)
class Cell:
    """A grid cell: `key` names it in its grid, `lo`/`hi` bound what its
    output covers, in the meters of the inputs it windows."""

    key: tuple
    lo: np.ndarray
    hi: np.ndarray


@runtime_checkable
class Windowed(Protocol):
    def window(self, lo: np.ndarray, hi: np.ndarray) -> Any:
        """The part of this value that reaches box [`lo`, `hi`]."""
        ...


def windowed(
    cells: Sequence[Cell], halo: float, args: tuple, kwargs: dict
) -> tuple[tuple, dict]:
    """`args` and `kwargs` with each `Windowed` value cut per cell."""
    if not all(isinstance(cell, Cell) for cell in cells):
        raise TypeError("a grid module's first argument is its cells")

    def cut(value: Any) -> Any:
        if not isinstance(value, Windowed):
            return value
        return [value.window(c.lo - halo, c.hi + halo) for c in cells]

    return (
        tuple(cut(a) for a in args),
        {name: cut(value) for name, value in kwargs.items()},
    )
