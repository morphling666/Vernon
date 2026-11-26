"""A curriculum grid of training terrain, as legged_gym's: one heightmap of square tiles, a row of tiles per level of
difficulty along x and a column per kind of terrain along y, inside a flat border.

Every tile keeps a flat platform at its center, where a robot starts and from which it walks outward: a pyramid
slope rises (or sinks into a pit) toward it, stairs climb (or descend) to it in square rings, and random rectangular
blocks surround it. The grid is the engine's heightmap layout (`geometry::Heightmap`): rows along y, columns along
x, vertex (row, col) at (col * cell, row * cell) from the grid's low corner.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import torch
from scipy.interpolate import RegularGridInterpolator

KINDS = (
    "flat",
    "slope",
    "pit",
    "rough",
    "stairs_up",
    "stairs_down",
    "obstacles",
)


@dataclass(frozen=True)
class TerrainCfg:
    """`proportions` gives each kind's share of the columns, in column order. A quantity given as (easiest, hardest)
    grows linearly from the first level to the last."""

    levels: int = 10
    columns: int = 10
    tile: float = 8.0
    cell: float = 0.1
    border: float = 3.0
    platform: float = 3.0
    proportions: tuple[tuple[str, float], ...] = (
        ("slope", 0.05),
        ("pit", 0.05),
        ("rough", 0.1),
        ("stairs_up", 0.35),
        ("stairs_down", 0.25),
        ("obstacles", 0.2),
    )
    slope: tuple[float, float] = (0.0, 0.4)
    step_height: tuple[float, float] = (0.05, 0.18)
    step_width: float = 0.31
    obstacle_height: tuple[float, float] = (0.05, 0.2)
    obstacles: int = 20
    obstacle_size: tuple[float, float] = (1.0, 2.0)
    # The amplitude of rough terrain's bumps and their spacing, over the slope of its level.
    roughness: float = 0.05
    bump_spacing: float = 0.2
    friction: float = 1.0
    # Robots start on the levels below this one.
    start_levels: int = 5
    seed: int = 0


@dataclass(frozen=True)
class Terrain:
    cfg: TerrainCfg
    # The vertex heights, rows along y and columns along x.
    heights: np.ndarray
    # Per level and column the center of its tile's platform, on the platform.
    origins: np.ndarray
    # Per column its kind.
    kinds: tuple[str, ...]

    @property
    def size(self) -> tuple[float, float]:
        rows, cols = self.heights.shape
        return (cols - 1) * self.cfg.cell, (rows - 1) * self.cfg.cell

    @property
    def center(self) -> tuple[float, float, float]:
        """Where the heightmap's center sits, as the engine places a heightmap by its center."""
        x, y = self.size
        return x / 2.0, y / 2.0, 0.0

    def height_at(self, x, y) -> np.ndarray:
        """The surface's height over world points (x, y) on the grid, on the triangles the engine splits each cell
        into: (row, col), (row, col + 1), (row + 1, col) and (row + 1, col + 1), (row + 1, col), (row, col + 1)."""
        h = self.heights.astype(np.float64)
        gx = np.asarray(x, dtype=np.float64) / self.cfg.cell
        gy = np.asarray(y, dtype=np.float64) / self.cfg.cell
        return _on_triangles(h, gx, gy, np)


class HeightLookup:
    """`Terrain.height_at` on torch tensors, on the device the batch steps on."""

    def __init__(self, terrain: Terrain, device: torch.device) -> None:
        self.heights = torch.tensor(terrain.heights, device=device)
        self.cell = terrain.cfg.cell

    def __call__(self, x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
        return _on_triangles(
            self.heights, x.float() / self.cell, y.float() / self.cell, torch
        )


def _on_triangles(h, gx, gy, xp):
    """Heights `h` (rows along y) at grid coordinates (gx, gy), in numpy or torch (`xp`)."""
    rows, cols = h.shape
    col = xp.clip(xp.floor(gx), 0, cols - 2)
    row = xp.clip(xp.floor(gy), 0, rows - 2)
    u, v = gx - col, gy - row
    if xp is np:
        col, row = col.astype(int), row.astype(int)
    else:
        col, row = col.long(), row.long()
    h00, h01 = h[row, col], h[row, col + 1]
    h10, h11 = h[row + 1, col], h[row + 1, col + 1]
    return xp.where(
        u + v <= 1.0,
        h00 + u * (h01 - h00) + v * (h10 - h00),
        h11 + (1.0 - u) * (h10 - h11) + (1.0 - v) * (h01 - h11),
    )


def _cells(length: float, cell: float, what: str) -> int:
    count = round(length / cell)
    if count < 1 or abs(count * cell - length) > 1e-9 * max(length, 1.0):
        raise ValueError(f"the terrain's {what} is a whole number of cells")
    return count


def _column_kinds(cfg: TerrainCfg) -> tuple[str, ...]:
    names = [name for name, _ in cfg.proportions]
    shares = np.array([share for _, share in cfg.proportions], dtype=np.float64)
    if unknown := set(names) - set(KINDS):
        raise ValueError(f"unknown terrain kinds {sorted(unknown)}")
    if shares.size == 0 or np.any(shares < 0.0) or shares.sum() <= 0.0:
        raise ValueError(
            "the terrain's proportions are nonnegative and not all 0"
        )
    bounds = np.cumsum(shares / shares.sum())
    picks = np.searchsorted(
        bounds, (np.arange(cfg.columns) + 0.5) / cfg.columns, side="right"
    )
    return tuple(names[min(int(k), len(names) - 1)] for k in picks)


def _tile(
    cfg: TerrainCfg, kind: str, difficulty: float, rng: np.random.Generator
) -> np.ndarray:
    """A tile's (n + 1) x (n + 1) vertex heights, its platform at height 0 unless a slope or stairs raise it."""
    n = _cells(cfg.tile, cfg.cell, "tile")
    half = cfg.tile / 2.0
    u = np.arange(n + 1) * cfg.cell - half
    dx, dy = np.meshgrid(u, u)
    # How far inside the tile's edge a vertex is, measured along the nearer axis, and that of the platform's edge.
    depth = half - np.maximum(np.abs(dx), np.abs(dy))
    rim = half - cfg.platform / 2.0

    def grow(bounds):
        return bounds[0] + (bounds[1] - bounds[0]) * difficulty

    if kind == "flat":
        return np.zeros_like(dx)
    if kind in ("slope", "pit", "rough"):
        sign = -1.0 if kind == "pit" else 1.0
        heights = sign * grow(cfg.slope) * np.clip(depth, 0.0, rim)
        if kind == "rough":
            spacing = _cells(cfg.bump_spacing, cfg.cell, "bump spacing")
            coarse = np.arange(0, n + spacing, spacing) * cfg.cell - half
            bumps = rng.uniform(
                -cfg.roughness, cfg.roughness, (coarse.size, coarse.size)
            )
            interpolate = RegularGridInterpolator(
                (coarse, coarse), bumps, bounds_error=False, fill_value=None
            )
            heights = heights + interpolate(np.stack([dy, dx], axis=-1))
        return heights
    if kind in ("stairs_up", "stairs_down"):
        sign = 1.0 if kind == "stairs_up" else -1.0
        top = np.floor(rim / cfg.step_width)
        rings = np.minimum(
            np.floor(np.maximum(depth, 0.0) / cfg.step_width), top
        )
        return sign * grow(cfg.step_height) * rings
    height = grow(cfg.obstacle_height)
    heights = np.zeros_like(dx)
    choices = np.array([-height, -height / 2.0, height / 2.0, height])
    for _ in range(cfg.obstacles):
        width, length = rng.uniform(*cfg.obstacle_size, size=2)
        cx, cy = rng.uniform(-half, half, size=2)
        inside = (np.abs(dx - cx) <= width / 2.0) & (
            np.abs(dy - cy) <= length / 2.0
        )
        heights[inside] = rng.choice(choices)
    heights[depth >= rim] = 0.0
    return heights


def generate(cfg: TerrainCfg) -> Terrain:
    if (
        cfg.levels < 1
        or cfg.columns < 1
        or not 0 < cfg.start_levels <= cfg.levels
    ):
        raise ValueError(
            "a terrain has levels and columns, and robots start on some of its levels"
        )
    if not 0.0 < cfg.platform < cfg.tile:
        raise ValueError("a tile's platform lies inside it")
    n = _cells(cfg.tile, cfg.cell, "tile")
    if n % 2:
        raise ValueError(
            "a tile has an even number of cells, so its center is a vertex"
        )
    border = _cells(cfg.border, cfg.cell, "border") if cfg.border > 0.0 else 0
    kinds = _column_kinds(cfg)
    rng = np.random.default_rng(cfg.seed)
    heights = np.zeros(
        (2 * border + cfg.columns * n + 1, 2 * border + cfg.levels * n + 1)
    )
    origins = np.zeros((cfg.levels, cfg.columns, 3))
    for level in range(cfg.levels):
        difficulty = level / (cfg.levels - 1) if cfg.levels > 1 else 1.0
        for column, kind in enumerate(kinds):
            x0, y0 = border + level * n, border + column * n
            tile = _tile(cfg, kind, difficulty, rng)
            heights[y0 : y0 + n + 1, x0 : x0 + n + 1] = tile
            origins[level, column] = (
                (x0 + n // 2) * cfg.cell,
                (y0 + n // 2) * cfg.cell,
                tile[n // 2, n // 2],
            )
    return Terrain(cfg, heights.astype(np.float32), origins, kinds)
