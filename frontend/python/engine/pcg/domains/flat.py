"""Single square landscape, mirroring C++ `Landscape`."""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field
from typing import Any

import numpy as np

from engine.pcg.domain import lod_from_ratio
from engine.pcg.grid import GRID_SIZE, CellKey, as_canonical


@dataclass(frozen=True)
class FlatDomain:
    """Landscape `[0, length_m)^2` in meters, origin at the min corner."""

    length_m: float
    lod_num: int

    def __post_init__(self) -> None:
        if self.length_m <= 0.0:
            raise ValueError("length_m must be positive")
        if not 1 <= self.lod_num <= 30:
            raise ValueError("lod_num must be in [1, 30]")

    @property
    def domain_id(self) -> str:
        return f"flat:l{float(self.length_m)!r}:lod{self.lod_num}"

    @property
    def spaces(self) -> tuple[int, ...]:
        return (0,)

    @property
    def step_m(self) -> float:
        return self.length_m / GRID_SIZE

    def cell_size_m(self, key: CellKey) -> float:
        return self.length_m / (1 << key.lod)

    def lod_for_size(self, size_m: float, partition: CellKey) -> int:
        return lod_from_ratio(
            partition.lod, self.cell_size_m(partition), size_m, self.lod_num
        )

    def neighbors(self, key: CellKey, ring: int = 1) -> list[CellKey]:
        if ring < 1:
            raise ValueError("ring must be >= 1")
        side = 1 << key.lod
        u_range = range(max(0, key.u - ring), min(side, key.u + ring + 1))
        v_range = range(max(0, key.v - ring), min(side, key.v + ring + 1))
        return sorted(
            CellKey(key.space, key.lod, u, v)
            for u in u_range
            for v in v_range
            if (u, v) != (key.u, key.v)
        )

    def chart(self, partition: CellKey) -> FlatChart:
        return FlatChart(self, partition)

    def pair_distance(self, q_a: np.ndarray, q_b: np.ndarray) -> np.ndarray:
        q_a = as_canonical(q_a)
        q_b = as_canonical(q_b)
        delta = (q_a[:, 1:] - q_b[:, 1:]).astype(np.float64)
        return np.hypot(delta[:, 0], delta[:, 1]) * self.step_m

    def to_canonical(self, xy_m: np.ndarray) -> np.ndarray:
        """Landscape meters (from the min corner) -> canonical."""
        xy_m = np.asarray(xy_m, dtype=np.float64).reshape(-1, 2)
        ij = np.rint(xy_m / self.step_m).astype(np.int64)
        ij = np.clip(ij, 0, GRID_SIZE - 1)
        zeros = np.zeros((ij.shape[0], 1), dtype=np.int64)
        return np.hstack([zeros, ij])

    def to_landscape_m(self, q: np.ndarray) -> np.ndarray:
        q = as_canonical(q)
        return q[:, 1:].astype(np.float64) * self.step_m

    def parse_position(self, data: Mapping[str, Any]) -> np.ndarray:
        """`{x, y}` in landscape meters from the min corner."""
        if set(data) != {"x", "y"}:
            raise ValueError(f"flat position needs exactly x, y: {data}")
        xy = np.array([[float(data["x"]), float(data["y"])]])
        if np.any(xy < 0.0) or np.any(xy >= self.length_m):
            raise ValueError(f"position {data} outside the landscape")
        return self.to_canonical(xy)


@dataclass(frozen=True)
class FlatChart:
    domain: FlatDomain
    owner: CellKey
    _origin_m: np.ndarray = field(init=False, repr=False, compare=False)

    def __post_init__(self) -> None:
        center = self.domain.to_landscape_m(self.owner.center_q())[0]
        object.__setattr__(self, "_origin_m", center)

    def to_local(self, q: np.ndarray) -> np.ndarray:
        return self.domain.to_landscape_m(q) - self._origin_m

    def quantize(self, en: np.ndarray) -> np.ndarray:
        en = np.asarray(en, dtype=np.float64).reshape(-1, 2)
        return self.domain.to_canonical(en + self._origin_m)

    def cell_polygon(self, key: CellKey) -> np.ndarray:
        return self.to_local(key.corners_q())
