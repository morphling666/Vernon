"""Generates the tileable building textures the facade grammar's material slots sample
(Vernon/pcg/mesh/building_mesh.cpp) and road slots (road_mesh.cpp): plaster, roof tiles, stone, wood, asphalt and
paving, each an albedo near white, which the vertex colors tint, and a tangent-space normal map.

Each texture is drawn in world-up orientation, then stored flipped, because the grammar's v axis runs up walls and up
roof slopes while a texture's v runs down its rows. Every pattern is periodic in its tile, so the textures repeat
without seams.

    python scripts/make_building_textures.py
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = (
    Path(__file__).resolve().parents[1]
    / "assets"
    / "builtin"
    / "textures"
    / "building"
)
SIZE = 512


def periodic_noise(
    rng: np.random.Generator, size: int, cells: int
) -> np.ndarray:
    """Value noise in [0, 1] with `cells` lattice cells per tile, smooth and periodic."""
    lattice = rng.random((cells, cells))
    coords = np.arange(size) * cells / size
    i0 = np.floor(coords).astype(int)
    f = coords - i0
    f = f * f * (3.0 - 2.0 * f)
    i1 = (i0 + 1) % cells
    rows0 = (
        lattice[i0][:, i0] * (1 - f)[None, :] + lattice[i0][:, i1] * f[None, :]
    )
    rows1 = (
        lattice[i1][:, i0] * (1 - f)[None, :] + lattice[i1][:, i1] * f[None, :]
    )
    return rows0 * (1 - f)[:, None] + rows1 * f[:, None]


def fbm(
    rng: np.random.Generator, size: int, base: int, octaves: int
) -> np.ndarray:
    total = np.zeros((size, size))
    weight = 0.0
    for octave in range(octaves):
        amplitude = 0.5**octave
        total += amplitude * periodic_noise(rng, size, base * 2**octave)
        weight += amplitude
    return total / weight


def normal_map(
    height: np.ndarray, meters: float, strength: float
) -> np.ndarray:
    """Tangent-space normals of `height` (meters, rows world-up) on a tile `meters` wide."""
    step = meters / height.shape[0]
    du = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) / (2 * step)
    dv = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) / (2 * step)
    n = np.stack(
        [-du * strength, -dv * strength, np.ones_like(height)], axis=-1
    )
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    return n * 0.5 + 0.5


def plaster(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """4 m of rendered wall: broad trowel blotches and a fine grain."""
    blotch = fbm(rng, SIZE, 4, 4)
    grain = fbm(rng, SIZE, 64, 2)
    albedo = 0.90 + 0.07 * blotch + 0.04 * (grain - 0.5)
    height = 0.0015 * blotch + 0.0006 * grain
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        height, 4.0, 1.0
    )


def roof_tiles(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """2 m of a tiled roof: 8 courses of 6 tiles, each course half a tile over from the last, each tile thickening
    toward its lower edge where it laps the course below."""
    rows, cols = 8, 6
    y = (np.arange(SIZE) + 0.5) / SIZE * rows
    x = (np.arange(SIZE) + 0.5) / SIZE * cols
    course = np.floor(y).astype(int)
    fy = y - course
    shift = np.where(course % 2 == 1, 0.5, 0.0)
    xs = x[None, :] + shift[:, None]
    column = np.floor(xs).astype(int) % cols
    fx = xs - np.floor(xs)
    tone = rng.uniform(0.84, 1.04, size=(rows, cols))[course[:, None], column]
    # Rows run up the slope: a tile is thickest at its bottom (fy = 0) and thins up under the next course.
    lap = 0.018 * (1.0 - fy)[:, None] ** 1.5
    camber = 0.004 * np.sin(np.pi * fx)
    gap = np.clip(np.minimum(fx, 1 - fx) / 0.04, 0, 1)
    height = (lap + camber) * gap
    # The course above shades the top of each tile, and each tile's lower edge throws a thin shadow line.
    lapped = np.where(
        fy > 0.93, 0.55, 0.72 + 0.28 * np.clip((0.93 - fy) / 0.93, 0, 1) ** 0.5
    )
    shade = lapped[:, None] * (0.55 + 0.45 * gap)
    speckle = fbm(rng, SIZE, 32, 2)
    albedo = tone * shade * (0.94 + 0.08 * speckle)
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        height, 2.0, 1.0
    )


def stone(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """2 m of coursed ashlar: 8 courses of 4 blocks, alternate courses half a block over, in lighter mortar."""
    rows, cols = 8, 4
    y = (np.arange(SIZE) + 0.5) / SIZE * rows
    x = (np.arange(SIZE) + 0.5) / SIZE * cols
    course = np.floor(y).astype(int)
    fy = y - course
    shift = np.where(course % 2 == 1, 0.5, 0.0)
    xs = x[None, :] + shift[:, None]
    column = np.floor(xs).astype(int) % cols
    fx = xs - np.floor(xs)
    tone = rng.uniform(0.86, 1.02, size=(rows, cols))[course[:, None], column]
    edge = np.minimum(
        np.minimum(fx, 1 - fx) * 2.0, np.minimum(fy, 1 - fy)[:, None]
    )
    face = np.clip(edge / 0.06, 0, 1)
    rough = fbm(rng, SIZE, 16, 3)
    height = 0.008 * face + 0.002 * rough
    albedo = np.where(face > 0.2, tone * (0.92 + 0.1 * rough), 1.05)
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        height, 2.0, 1.0
    )


def wood(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """1 m of vertical boards 0.125 m wide with a grain along them."""
    boards = 8
    x = (np.arange(SIZE) + 0.5) / SIZE * boards
    board = np.floor(x).astype(int)
    fx = x - board
    tone = rng.uniform(0.85, 1.02, size=boards)[board]
    streak = fbm(rng, SIZE, 8, 3)
    # Stretch the noise along the boards: sample it 16 times slower up them.
    grain = streak[
        (np.arange(SIZE) // 16)[:, None] % SIZE, np.arange(SIZE)[None, :]
    ]
    groove = np.clip(np.minimum(fx, 1 - fx) / 0.05, 0, 1)
    albedo = (
        tone[None, :] * (0.86 + 0.14 * grain) * (0.6 + 0.4 * groove[None, :])
    )
    height = 0.003 * groove[None, :] + 0.0005 * grain
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        np.broadcast_to(height, (SIZE, SIZE)), 1.0, 1.0
    )


def asphalt(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """4 m of worn asphalt (Vernon/pcg/mesh/road_mesh.cpp): broad patches of wear, a fine aggregate of pale and dark
    stones, and a few darker repair patches."""
    wear = fbm(rng, SIZE, 3, 3)
    grain = fbm(rng, SIZE, 96, 2)
    stones = rng.random((SIZE, SIZE))
    pale = (stones > 0.985).astype(np.float64)
    dark = (stones < 0.02).astype(np.float64)
    repair = np.clip((fbm(rng, SIZE, 2, 2) - 0.66) / 0.04, 0.0, 1.0)
    albedo = (
        0.9
        + 0.08 * (wear - 0.5)
        + 0.07 * (grain - 0.5)
        + 0.12 * pale
        - 0.12 * dark
    ) * (1.0 - 0.12 * repair)
    height = 0.0015 * grain + 0.0008 * pale - 0.0008 * dark
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        height, 4.0, 1.0
    )


def paving(rng: np.random.Generator) -> tuple[np.ndarray, np.ndarray]:
    """2 m of a sidewalk: 4 rows of 4 square slabs in narrow joints, each slab a shade of its own, its edges eased."""
    rows = cols = 4
    y = (np.arange(SIZE) + 0.5) / SIZE * rows
    x = (np.arange(SIZE) + 0.5) / SIZE * cols
    row = np.floor(y).astype(int)
    column = np.floor(x).astype(int)
    fy = y - row
    fx = x - column
    tone = rng.uniform(0.9, 1.02, size=(rows, cols))[
        row[:, None], column[None, :]
    ]
    edge = np.minimum(
        np.minimum(fx, 1 - fx)[None, :], np.minimum(fy, 1 - fy)[:, None]
    )
    face = np.clip(edge / 0.03, 0, 1)
    rough = fbm(rng, SIZE, 24, 3)
    height = 0.004 * face**0.5 + 0.0008 * rough
    albedo = tone * (0.93 + 0.08 * rough) * (0.7 + 0.3 * face)
    return np.repeat(albedo[..., None], 3, axis=-1), normal_map(
        height, 2.0, 1.0
    )


def save(name: str, albedo: np.ndarray, normal: np.ndarray) -> None:
    for suffix, usage, image in (
        ("", "color", albedo),
        ("_normal", "normal", normal),
    ):
        directory = ROOT / f"{name}{suffix}"
        directory.mkdir(parents=True, exist_ok=True)
        pixels = (np.clip(np.flipud(image), 0.0, 1.0) * 255.0 + 0.5).astype(
            np.uint8
        )
        Image.fromarray(pixels, "RGB").save(directory / f"{name}{suffix}.png")
        descriptor = {
            "schema_version": 3,
            "type": "texture",
            "id": f"textures/building/{name}{suffix}",
            "dimension": "2d",
            "usage": usage,
            "source": f"{name}{suffix}.png",
            "streaming": "resident",
            "sampler": {
                "address_u": "repeat",
                "address_v": "repeat",
                "min_filter": "linear",
                "mag_filter": "linear",
                "mipmap_mode": "linear",
            },
        }
        (directory / f"{name}{suffix}.texture.json").write_text(
            json.dumps(descriptor, indent=2) + "\n"
        )


def main() -> None:
    rng = np.random.default_rng(20261028)
    for name, make in (
        ("plaster", plaster),
        ("roof_tiles", roof_tiles),
        ("stone", stone),
        ("wood", wood),
        ("asphalt", asphalt),
        ("paving", paving),
    ):
        albedo, normal = make(rng)
        save(name, albedo, normal)
        print(f"{name}: albedo mean {albedo.mean():.3f}")


if __name__ == "__main__":
    main()
