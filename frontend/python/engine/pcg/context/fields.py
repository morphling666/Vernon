"""Scalar fields on a regular chart grid: density inputs and urbanity."""

from __future__ import annotations

from collections.abc import Mapping, Sequence
from dataclasses import dataclass

import numpy as np
from scipy.ndimage import gaussian_filter, map_coordinates

from engine.pcg.context.projection import ProjectedFeature
from engine.pcg.geometry import points_in_ring, sample_polyline
from engine.pcg.tags import TagQuery

GREEN = TagQuery.of(
    {
        "leisure": ["park", "garden", "nature_reserve", "pitch", "golf_course"],
        "landuse": [
            "grass",
            "forest",
            "meadow",
            "recreation_ground",
            "village_green",
            "orchard",
        ],
        "natural": ["wood", "grassland", "scrub", "wetland", "heath"],
    }
)

_SUPERSAMPLE = 2
_ROAD_SAMPLE_M = 5.0


@dataclass(frozen=True)
class FieldConfig:
    """Urbanity = clip(w_b * B + w_r * R) * (1 - green_damping * G).

    B and R are smoothed building coverage and road density, each normalized
    by the value of a dense city block; G is smoothed green coverage.
    """

    cell_m: float = 25.0
    smoothing_m: float = 100.0
    building_full: float = 0.30
    road_full_km_per_km2: float = 15.0
    building_weight: float = 0.6
    road_weight: float = 0.4
    green_damping: float = 0.5

    def to_json(self) -> dict[str, float]:
        return dict(self.__dict__)


@dataclass(frozen=True)
class FieldGrid:
    """Cell (ix, iy) covers `origin + [ix, ix+1) x [iy, iy+1) * cell_m`.

    `origin` is a multiple of `cell_m` in chart meters, so grids of the same
    chart line up regardless of extent.
    """

    origin: np.ndarray
    cell_m: float
    shape: tuple[int, int]

    @classmethod
    def covering(
        cls, lo: np.ndarray, hi: np.ndarray, cell_m: float
    ) -> FieldGrid:
        start = np.floor(np.asarray(lo) / cell_m) * cell_m
        end = np.ceil(np.asarray(hi) / cell_m) * cell_m
        shape = np.maximum(1, np.rint((end - start) / cell_m).astype(int))
        return cls(start, cell_m, (int(shape[0]), int(shape[1])))

    def centers(self, supersample: int = 1) -> np.ndarray:
        step = self.cell_m / supersample
        xs = (
            self.origin[0]
            + (np.arange(self.shape[0] * supersample) + 0.5) * step
        )
        ys = (
            self.origin[1]
            + (np.arange(self.shape[1] * supersample) + 0.5) * step
        )
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        return np.column_stack([gx.ravel(), gy.ravel()])

    def fractional_index(self, en: np.ndarray) -> np.ndarray:
        """Continuous (ix, iy) where integer values are cell centers."""
        return (
            np.asarray(en, dtype=np.float64) - self.origin
        ) / self.cell_m - 0.5


@dataclass(frozen=True, eq=False)
class ScalarFields:
    grid: FieldGrid
    layers: Mapping[str, np.ndarray]

    def sample(self, name: str, en: np.ndarray) -> np.ndarray:
        """Bilinear sample; points outside the grid take the nearest edge."""
        layer = self.layers[name]
        idx = self.grid.fractional_index(np.asarray(en).reshape(-1, 2))
        return map_coordinates(layer, idx.T, order=1, mode="nearest")

    @classmethod
    def build(
        cls,
        projected: Sequence[ProjectedFeature],
        lo: np.ndarray,
        hi: np.ndarray,
        config: FieldConfig,
    ) -> ScalarFields:
        grid = FieldGrid.covering(lo, hi, config.cell_m)
        buildings = [
            ring
            for p in projected
            if p.feature.kind == "building" and p.is_area
            for ring in p.parts
        ]
        greens = [
            ring
            for p in projected
            if p.is_area and GREEN.matches(p.feature.tags)
            for ring in p.parts
        ]
        roads = [
            part
            for p in projected
            if p.feature.kind == "road"
            for part in p.parts
            if part.shape[0] >= 2
        ]
        building = _coverage(grid, buildings)
        green = _coverage(grid, greens)
        road = _line_density(grid, roads)
        sigma = config.smoothing_m / config.cell_m
        b_s = gaussian_filter(building, sigma, mode="nearest")
        r_s = gaussian_filter(road, sigma, mode="nearest")
        g_s = gaussian_filter(green, sigma, mode="nearest")
        urbanity = np.clip(
            config.building_weight * np.minimum(b_s / config.building_full, 1.0)
            + config.road_weight
            * np.minimum(r_s / config.road_full_km_per_km2, 1.0),
            0.0,
            1.0,
        ) * (1.0 - config.green_damping * np.clip(g_s, 0.0, 1.0))
        return cls(
            grid,
            {
                "building_density": building,
                "road_density": road,
                "green_fraction": green,
                "urbanity": urbanity,
            },
        )


def _coverage(grid: FieldGrid, rings: list[np.ndarray]) -> np.ndarray:
    """Union coverage fraction per cell from supersampled cell centers."""
    s = _SUPERSAMPLE
    nx, ny = grid.shape[0] * s, grid.shape[1] * s
    hit = np.zeros((nx, ny), dtype=np.bool_)
    step = grid.cell_m / s
    for ring in rings:
        if ring.shape[0] < 3:
            continue
        lo = np.floor((ring.min(axis=0) - grid.origin) / step - 0.5).astype(int)
        hi = np.ceil((ring.max(axis=0) - grid.origin) / step - 0.5).astype(int)
        x0, y0 = max(lo[0], 0), max(lo[1], 0)
        x1, y1 = min(hi[0] + 1, nx), min(hi[1] + 1, ny)
        if x0 >= x1 or y0 >= y1:
            continue
        xs = grid.origin[0] + (np.arange(x0, x1) + 0.5) * step
        ys = grid.origin[1] + (np.arange(y0, y1) + 0.5) * step
        gx, gy = np.meshgrid(xs, ys, indexing="ij")
        inside = points_in_ring(np.column_stack([gx.ravel(), gy.ravel()]), ring)
        hit[x0:x1, y0:y1] |= inside.reshape(gx.shape)
    return hit.reshape(grid.shape[0], s, grid.shape[1], s).mean(axis=(1, 3))


def _line_density(grid: FieldGrid, lines: list[np.ndarray]) -> np.ndarray:
    """Line length per area in km/km^2 (numerically equal to 1000 m/m^2)."""
    if not lines:
        return np.zeros(grid.shape)
    samples = [sample_polyline(line, _ROAD_SAMPLE_M) for line in lines]
    points = np.concatenate([s[0] for s in samples])
    weights = np.concatenate([s[1] for s in samples])
    edges_x = grid.origin[0] + np.arange(grid.shape[0] + 1) * grid.cell_m
    edges_y = grid.origin[1] + np.arange(grid.shape[1] + 1) * grid.cell_m
    length, _, _ = np.histogram2d(
        points[:, 0], points[:, 1], bins=[edges_x, edges_y], weights=weights
    )
    return length / (grid.cell_m**2) * 1000.0
