"""Canonical integer grid shared by every domain.

A canonical position is an int64 row `(space, i, j)` with `i, j` in
`[0, GRID_SIZE)`. The grid is aligned to the quadtree, so the cell of a point
at any LOD is an exact bit shift and never depends on floating point.
"""

from __future__ import annotations

import re
from dataclasses import dataclass

import numpy as np

GRID_BITS = 30
GRID_SIZE = 1 << GRID_BITS
MAX_SPACES = 8

_CELL_KEY_RE = re.compile(r"^s(\d+)_l(\d+)_u(\d+)_v(\d+)$")


@dataclass(frozen=True, order=True)
class CellKey:
    """Quadtree cell; `(lod, u, v)` matches C++ `utils::QuadNodeIndex`."""

    space: int
    lod: int
    u: int
    v: int

    def __post_init__(self) -> None:
        if not 0 <= self.space < MAX_SPACES:
            raise ValueError(f"space out of range: {self.space}")
        if not 0 <= self.lod <= GRID_BITS:
            raise ValueError(f"lod out of range: {self.lod}")
        side = 1 << self.lod
        if not (0 <= self.u < side and 0 <= self.v < side):
            raise ValueError(f"cell index out of range: {self}")

    def __str__(self) -> str:
        return f"s{self.space}_l{self.lod}_u{self.u}_v{self.v}"

    @classmethod
    def parse(cls, text: str) -> CellKey:
        match = _CELL_KEY_RE.fullmatch(text)
        if match is None:
            raise ValueError(f"invalid cell key: {text!r}")
        return cls(*(int(group) for group in match.groups()))

    @property
    def span(self) -> int:
        """Grid steps covered by this cell along each axis."""
        return 1 << (GRID_BITS - self.lod)

    def grid_bounds(self) -> tuple[int, int, int, int]:
        """Half-open grid rectangle `(i0, j0, i1, j1)`."""
        span = self.span
        i0 = self.u * span
        j0 = self.v * span
        return i0, j0, i0 + span, j0 + span

    def center_q(self) -> np.ndarray:
        i0, j0, _, _ = self.grid_bounds()
        half = self.span >> 1
        return np.array([self.space, i0 + half, j0 + half], dtype=np.int64)

    def corners_q(self) -> np.ndarray:
        """Counter-clockwise corners in grid space, open ring of 4."""
        i0, j0, i1, j1 = self.grid_bounds()
        # Corners use the last valid grid index on the far side so they stay
        # inside [0, GRID_SIZE) for border cells.
        i1 -= 1
        j1 -= 1
        return np.array(
            [
                [self.space, i0, j0],
                [self.space, i1, j0],
                [self.space, i1, j1],
                [self.space, i0, j1],
            ],
            dtype=np.int64,
        )

    def parent(self, lod: int) -> CellKey:
        if lod > self.lod:
            raise ValueError("parent lod must not exceed cell lod")
        shift = self.lod - lod
        return CellKey(self.space, lod, self.u >> shift, self.v >> shift)

    def children(self) -> tuple[CellKey, ...]:
        lod = self.lod + 1
        u = self.u << 1
        v = self.v << 1
        return (
            CellKey(self.space, lod, u, v),
            CellKey(self.space, lod, u + 1, v),
            CellKey(self.space, lod, u, v + 1),
            CellKey(self.space, lod, u + 1, v + 1),
        )

    def contains(self, q: np.ndarray) -> np.ndarray:
        q = as_canonical(q)
        i0, j0, i1, j1 = self.grid_bounds()
        return (
            (q[:, 0] == self.space)
            & (q[:, 1] >= i0)
            & (q[:, 1] < i1)
            & (q[:, 2] >= j0)
            & (q[:, 2] < j1)
        )


def as_canonical(q: np.ndarray) -> np.ndarray:
    """View `q` as an (N, 3) int64 array, validating shape and dtype."""
    q = np.asarray(q)
    if q.ndim == 1:
        q = q.reshape(1, -1)
    if q.ndim != 2 or q.shape[1] != 3:
        raise ValueError(f"canonical positions must be (N, 3), got {q.shape}")
    if q.dtype != np.int64:
        if not np.issubdtype(q.dtype, np.integer):
            raise TypeError("canonical positions must be integers")
        q = q.astype(np.int64)
    return q


def cell_uv(q: np.ndarray, lod: int) -> tuple[np.ndarray, np.ndarray]:
    q = as_canonical(q)
    shift = GRID_BITS - lod
    return q[:, 1] >> shift, q[:, 2] >> shift


def cell_group(q: np.ndarray, lod: int) -> np.ndarray:
    """Pack `(space, u, v)` at `lod` into one int64 per point for grouping."""
    q = as_canonical(q)
    u, v = cell_uv(q, lod)
    return (q[:, 0] << (2 * GRID_BITS)) | (u << GRID_BITS) | v


def group_to_cell(group: int, lod: int) -> CellKey:
    mask = GRID_SIZE - 1
    return CellKey(
        int(group >> (2 * GRID_BITS)),
        lod,
        int((group >> GRID_BITS) & mask),
        int(group & mask),
    )


def cells_of(q: np.ndarray, lod: int) -> list[CellKey]:
    """Distinct cells containing `q`, sorted."""
    groups = np.unique(cell_group(q, lod))
    return [group_to_cell(int(group), lod) for group in groups]
