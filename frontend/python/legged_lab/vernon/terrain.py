"""A curriculum grid of training terrain, as legged_gym's: one heightmap of square tiles, a row of tiles per level of
difficulty along x and a column per kind of terrain along y, inside a flat border.

Every tile keeps a flat platform at its center, where a robot starts and from which it walks outward: a pyramid
slope rises (or sinks into a pit) toward it, stairs climb (or descend) to it in square rings, and random rectangular
blocks surround it. The grid is the engine's heightmap layout (`geometry::Heightmap`): rows along y, columns along
x, vertex (row, col) at (col * cell, row * cell) from the grid's low corner.

With `stair_boxes` stairs are static boxes over the heightmap rather than heights in it. A heightmap's riser is a
ramp one cell wide, 39 degrees at 8 cm steps on 10 cm cells, and its treads snap to the cells; a box has a
vertical riser and a sharp nose at the step's exact width, as real stairs do. A pyramid's steps are stacked slabs
on a flat tile, and a pit's rings are four boxes each over the tile lowered to the pit's floor. The surface is the
higher of the heightmap and the boxes' tops (`height_at`).
"""

from __future__ import annotations

from dataclasses import dataclass, field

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
    stair_boxes: bool = True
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
    # Static axis-aligned boxes on the grid, (k, 6): center and full size along x, y and z.
    boxes: np.ndarray = field(default_factory=lambda: np.zeros((0, 6)))
    # Per level and column its tile's boxes, padded with zero-size boxes, (levels, columns, most, 6).
    tile_boxes: np.ndarray = field(
        default_factory=lambda: np.zeros((0, 0, 0, 6))
    )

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
        """The surface's height over world points (x, y) on the grid: the higher of the boxes' tops over the point
        and the heightmap on the triangles the engine splits each cell into, (row, col), (row, col + 1),
        (row + 1, col) and (row + 1, col + 1), (row + 1, col), (row, col + 1)."""
        x = np.asarray(x, dtype=np.float64)
        y = np.asarray(y, dtype=np.float64)
        h = self.heights.astype(np.float64)
        ground = _on_triangles(h, x / self.cfg.cell, y / self.cfg.cell, np)
        return _over_boxes(ground, self.tile_boxes, self.cfg, x, y, np)


class HeightLookup:
    """`Terrain.height_at` on torch tensors, on the device the batch steps on."""

    def __init__(self, terrain: Terrain, device: torch.device) -> None:
        self.heights = torch.tensor(terrain.heights, device=device)
        self.tile_boxes = torch.tensor(
            terrain.tile_boxes, dtype=torch.float32, device=device
        )
        self.cfg = terrain.cfg

    def __call__(self, x: torch.Tensor, y: torch.Tensor) -> torch.Tensor:
        x, y = x.float(), y.float()
        cell = self.cfg.cell
        ground = _on_triangles(self.heights, x / cell, y / cell, torch)
        return _over_boxes(ground, self.tile_boxes, self.cfg, x, y, torch)


def _over_boxes(ground, tile_boxes, cfg: TerrainCfg, x, y, xp):
    """`ground` raised to the top of any box over (x, y), looking only at the boxes of the tile each point is on."""
    levels, columns, most = tile_boxes.shape[:3]
    if most == 0:
        return ground
    level = xp.floor((x - cfg.border) / cfg.tile)
    column = xp.floor((y - cfg.border) / cfg.tile)
    on = (level >= 0) & (level < levels) & (column >= 0) & (column < columns)
    if xp is np:
        level = np.clip(level, 0, levels - 1).astype(int)
        column = np.clip(column, 0, columns - 1).astype(int)
    else:
        level = level.clamp(0, levels - 1).long()
        column = column.clamp(0, columns - 1).long()
    boxes = tile_boxes[level, column]
    over = (
        (xp.abs(x[..., None] - boxes[..., 0]) <= boxes[..., 3] / 2.0)
        & (xp.abs(y[..., None] - boxes[..., 1]) <= boxes[..., 4] / 2.0)
        & (boxes[..., 5] > 0.0)
        & on[..., None]
    )
    tops = xp.where(over, boxes[..., 2] + boxes[..., 5] / 2.0, -np.inf)
    highest = tops.max(axis=-1) if xp is np else tops.amax(dim=-1)
    return xp.maximum(
        ground,
        highest.astype(ground.dtype) if xp is np else highest.to(ground.dtype),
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


def _stairs(
    cfg: TerrainCfg, kind: str, difficulty: float
) -> tuple[np.ndarray, np.ndarray]:
    """A stairs tile as boxes: its (n + 1) x (n + 1) vertex heights under them, and the boxes about its center,
    (k, 6). Ring k from the tile's edge, `step_width` wide, stands k steps above the edge's height (a pyramid) or
    below it (a pit), up to the platform's `top` steps, as `_tile`'s heights do at its vertices."""
    n = _cells(cfg.tile, cfg.cell, "tile")
    half = cfg.tile / 2.0
    width = cfg.step_width
    if width <= cfg.cell:
        raise ValueError(
            "a step is wider than a cell, so a pit's outer ring covers the heightmap's drop to its floor"
        )
    step = (
        cfg.step_height[0]
        + (cfg.step_height[1] - cfg.step_height[0]) * difficulty
    )
    top = int(np.floor((half - cfg.platform / 2.0) / width))
    boxes = []
    if kind == "stairs_up":
        # Slab k covers the square inside ring k, between steps k - 1 and k.
        for k in range(1, top + 1):
            side = 2.0 * (half - k * width)
            boxes.append((0.0, 0.0, (k - 0.5) * step, side, side, step))
        return np.zeros((n + 1, n + 1)), np.asarray(boxes).reshape(-1, 6)
    floor = -top * step
    for k in range(top):
        # Ring k spans from the floor to k steps down, between half-sizes `outer` and `inner`.
        outer, inner = half - k * width, half - (k + 1) * width
        thick = (top - k) * step
        z = floor + thick / 2.0
        middle, band = (outer + inner) / 2.0, outer - inner
        boxes += [
            (0.0, middle, z, 2.0 * outer, band, thick),
            (0.0, -middle, z, 2.0 * outer, band, thick),
            (middle, 0.0, z, band, 2.0 * inner, thick),
            (-middle, 0.0, z, band, 2.0 * inner, thick),
        ]
    heights = np.full((n + 1, n + 1), floor)
    # The tile's edge stays at 0, where it meets its neighbors; its drop to the floor lies under the outer ring.
    heights[[0, -1], :] = 0.0
    heights[:, [0, -1]] = 0.0
    return heights, np.asarray(boxes).reshape(-1, 6)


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
    tiles = [[np.zeros((0, 6)) for _ in kinds] for _ in range(cfg.levels)]
    for level in range(cfg.levels):
        difficulty = level / (cfg.levels - 1) if cfg.levels > 1 else 1.0
        for column, kind in enumerate(kinds):
            x0, y0 = border + level * n, border + column * n
            center = np.array(
                [(x0 + n // 2) * cfg.cell, (y0 + n // 2) * cfg.cell]
            )
            if cfg.stair_boxes and kind in ("stairs_up", "stairs_down"):
                tile, boxes = _stairs(cfg, kind, difficulty)
                boxes[:, 0:2] += center
                tiles[level][column] = boxes
            else:
                tile = _tile(cfg, kind, difficulty, rng)
            heights[y0 : y0 + n + 1, x0 : x0 + n + 1] = tile
            origins[level, column] = (*center, tile[n // 2, n // 2])
    most = max(len(boxes) for row in tiles for boxes in row)
    tile_boxes = np.zeros((cfg.levels, cfg.columns, most, 6))
    for level, row in enumerate(tiles):
        for column, boxes in enumerate(row):
            tile_boxes[level, column, : len(boxes)] = boxes
    terrain = Terrain(
        cfg,
        heights.astype(np.float32),
        origins,
        kinds,
        np.concatenate([boxes for row in tiles for boxes in row]),
        tile_boxes,
    )
    # A platform on boxes stands on its top slab.
    origins[..., 2] = terrain.height_at(origins[..., 0], origins[..., 1])
    return terrain
