"""Domain (topology + projection) and Chart (flat metric patch) protocols."""

from __future__ import annotations

from collections.abc import Mapping
from typing import Any, Protocol

import numpy as np

from engine.pcg.grid import CellKey


class Chart(Protocol):
    """Flat metric patch centered on one partition.

    All operator geometry happens in chart meters. Charts of different
    partitions disagree in the last float bits, so decisions spanning two
    cells must go through `Domain.pair_distance` on canonical positions.
    """

    @property
    def owner(self) -> CellKey: ...

    def to_local(self, q: np.ndarray) -> np.ndarray:
        """Canonical (N, 3) int64 -> (N, 2) float64 meters."""
        ...

    def quantize(self, en: np.ndarray) -> np.ndarray:
        """(N, 2) meters -> canonical (N, 3) int64, rounded to nearest."""
        ...

    def cell_polygon(self, key: CellKey) -> np.ndarray:
        """Open counter-clockwise ring of 4 corners in chart meters."""
        ...


class Domain(Protocol):
    """Topology and projection of a world surface.

    Nothing here is meant to be called per point from hot operator loops
    except the vectorized `pair_distance`.
    """

    @property
    def domain_id(self) -> str: ...

    @property
    def lod_num(self) -> int: ...

    @property
    def spaces(self) -> tuple[int, ...]: ...

    def cell_size_m(self, key: CellKey) -> float: ...

    def lod_for_size(self, size_m: float, partition: CellKey) -> int:
        """LOD whose cells near `partition` are closest to `size_m`.

        Must depend only on `partition`, so every evaluator agrees.
        """
        ...

    def neighbors(self, key: CellKey, ring: int = 1) -> list[CellKey]:
        """Same-LOD cells within `ring` steps, excluding `key`, sorted."""
        ...

    def chart(self, partition: CellKey) -> Chart: ...

    def pair_distance(self, q_a: np.ndarray, q_b: np.ndarray) -> np.ndarray:
        """Exact, chart-independent meters between canonical positions."""
        ...

    def parse_position(self, data: Mapping[str, Any]) -> np.ndarray:
        """Authored position (`{lat, lon}` or `{x, y}`) -> (1, 3) canonical."""
        ...


def lod_from_ratio(
    base_lod: int, base_size_m: float, size_m: float, lod_num: int
) -> int:
    if size_m <= 0.0:
        raise ValueError("size_m must be positive")
    lod = base_lod + int(round(float(np.log2(base_size_m / size_m))))
    return int(min(max(lod, 0), lod_num - 1))
