"""The ground the deformables' and the continuum's steps hold their material above."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class Plane:
    normal: tuple[float, float, float] = (0.0, 0.0, 1.0)
    offset: float = 0.0


@dataclass(frozen=True)
class Heightmap:
    """Heights over a grid centered on `center`, rows along y and columns along x, as geometry::Heightmap."""

    heights: np.ndarray
    cell: tuple[float, float]
    center: tuple[float, float, float] = (0.0, 0.0, 0.0)


FLAT_GROUND = Plane()
