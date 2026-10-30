"""Rocks, grass, flowers and hedges of the stylized kit (kit.py's conventions).

blender -b --factory-startup --python nature.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kit  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Vector  # noqa: E402

LEAF_DARK = srgb(0.10, 0.36, 0.20)
LEAF_LIGHT = srgb(0.58, 0.84, 0.33)
BARK_DARK = srgb(0.30, 0.18, 0.12)
BARK_LIGHT = srgb(0.58, 0.38, 0.24)
STONE_DARK = srgb(0.40, 0.40, 0.45)
STONE_LIGHT = srgb(0.72, 0.69, 0.62)
MOSS = srgb(0.42, 0.62, 0.24)
GRASS_DARK = srgb(0.22, 0.42, 0.14)
GRASS_LIGHT = srgb(0.64, 0.82, 0.30)
REED_LIGHT = srgb(0.70, 0.78, 0.38)
CATTAIL = srgb(0.45, 0.28, 0.16)
PETALS = {
    "red": (srgb(0.95, 0.27, 0.33), srgb(1.0, 0.86, 0.35)),
    "yellow": (srgb(1.0, 0.84, 0.22), srgb(0.95, 0.52, 0.15)),
    "blue": (srgb(0.40, 0.58, 0.98), srgb(1.0, 0.96, 0.80)),
}


def _rock(name: str, center, radii, seed: int, tris: int, moss: float = 1.0):
    stone = kit.material("Stone", roughness=0.9)
    rock = kit.blob(
        name,
        center,
        radii,
        stone,
        seed=seed,
        bumps=0.28,
        frequency=1.1,
        floor=0.0,
    )
    kit.decimate(rock, tris)
    lo, hi = kit.bounds(rock)
    return kit.paint(
        rock, kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, lo.z, hi.z, moss)
    )


def rock_small(_rng: random.Random):
    _rock(
        "rock", (0.0, 0.0, 0.16), (0.42, 0.36, 0.30), seed=5, tris=320, moss=0.6
    )
    return kit.finish("rock_small"), 400


def rock_medium(_rng: random.Random):
    _rock("rock", (0.0, 0.0, 0.38), (0.95, 0.80, 0.68), seed=8, tris=700)
    return kit.finish("rock_medium"), 800


def rock_stack(rng: random.Random):
    z = 0.0
    for i, (r, h) in enumerate(((0.80, 0.55), (0.60, 0.45), (0.40, 0.35))):
        shift = Vector((rng.uniform(-0.1, 0.1), rng.uniform(-0.1, 0.1), 0.0))
        _rock(
            f"stone{i}",
            Vector((0.0, 0.0, z + h * 0.45)) + shift,
            (r, r * 0.9, h * 0.55),
            seed=13 + i,
            tris=320,
        )
        z += h * 0.8
    return kit.finish("rock_stack"), 1100


def _blades(
    rng: random.Random,
    count: int,
    spread: float,
    heights: tuple[float, float],
    width: float,
    mat,
    name: str = "blade",
) -> list:
    """Tapered three-sided blades leaning out from a tuft's center."""
    blades = []
    for i in range(count):
        a = rng.uniform(0.0, 2.0 * math.pi)
        out = Vector((math.cos(a), math.sin(a), 0.0))
        foot = out * spread * math.sqrt(rng.random())
        h = rng.uniform(*heights)
        lean = rng.uniform(0.15, 0.45) * h
        blades.append(
            kit.tube(
                f"{name}{i}",
                [
                    foot,
                    foot + out * lean * 0.3 + Vector((0, 0, h * 0.5)),
                    foot + out * lean + Vector((0, 0, h)),
                ],
                [width, width * 0.7, 0.0],
                mat,
                sides=3,
            )
        )
    return blades


def _tuft(
    name: str,
    rng: random.Random,
    count: int,
    spread: float,
    heights: tuple[float, float],
    width: float,
):
    grass = kit.material("Grass", roughness=0.85, engine="materials/grass")
    tuft = kit.join(
        "blades", _blades(rng, count, spread, heights, width, grass)
    )
    kit.paint(tuft, kit.vertical(GRASS_DARK, GRASS_LIGHT, 0.0, heights[1]))
    return kit.finish(name)


def grass_tuft_a(rng: random.Random):
    return _tuft("grass_tuft_a", rng, 22, 0.35, (0.30, 0.55), 0.035), 600


def grass_tuft_b(rng: random.Random):
    return _tuft("grass_tuft_b", rng, 30, 0.45, (0.18, 0.34), 0.03), 700


def _flowers(name: str, rng: random.Random, color: str):
    petal_color, heart_color = PETALS[color]
    stems = kit.material("Grass", roughness=0.85, engine="materials/grass")
    petals = kit.material("Petals", roughness=0.6, engine="materials/grass")
    leaves = _blades(rng, 7, 0.12, (0.12, 0.22), 0.03, stems, "leaf")
    for i, (x, y, _a) in enumerate(kit.around(rng, 3, 0.12)):
        h = rng.uniform(0.32, 0.45)
        tip = Vector((x * 1.3, y * 1.3, h))
        leaves.append(
            kit.tube(
                f"stem{i}",
                [(x, y, 0.0), (x * 1.15, y * 1.15, h * 0.5), tip],
                [0.014, 0.012, 0.01],
                stems,
                sides=5,
            )
        )
        heads = []
        for k in range(5):
            a = 2.0 * math.pi * k / 5 + i
            out = Vector((math.cos(a), math.sin(a), 0.0))
            heads.append(
                kit.blob(
                    f"petal{i}_{k}",
                    tip + out * 0.055 + Vector((0, 0, 0.01)),
                    (0.05, 0.05, 0.018),
                    petals,
                    seed=k,
                    bumps=0.05,
                    subdivisions=1,
                )
            )
        bloom = kit.join(f"bloom{i}", heads)
        kit.paint(bloom, kit.flat(petal_color))
        heart = kit.blob(
            f"heart{i}",
            tip + Vector((0, 0, 0.022)),
            (0.028, 0.028, 0.02),
            petals,
            seed=i,
            bumps=0.0,
            subdivisions=2,
        )
        kit.paint(heart, kit.flat(heart_color))
    greens = kit.join("greens", leaves)
    kit.paint(greens, kit.vertical(GRASS_DARK, GRASS_LIGHT, 0.0, 0.4))
    return kit.finish(name)


def flower_red(rng: random.Random):
    return _flowers("flower_red", rng, "red"), 1200


def flower_yellow(rng: random.Random):
    return _flowers("flower_yellow", rng, "yellow"), 1200


def flower_blue(rng: random.Random):
    return _flowers("flower_blue", rng, "blue"), 1200


def reeds(rng: random.Random):
    grass = kit.material("Grass", roughness=0.85, engine="materials/grass")
    stalks = _blades(rng, 16, 0.3, (0.9, 1.4), 0.03, grass)
    heads = []
    for i, (x, y, _a) in enumerate(kit.around(rng, 4, 0.18)):
        h = rng.uniform(1.15, 1.5)
        stalks.append(
            kit.tube(
                f"stalk{i}",
                [(x, y, 0.0), (x * 1.1, y * 1.1, h)],
                [0.015, 0.012],
                grass,
                sides=5,
            )
        )
        heads.append(
            kit.tube(
                f"cattail{i}",
                [
                    (x * 1.1, y * 1.1, h - 0.02),
                    (x * 1.1, y * 1.1, h + 0.05),
                    (x * 1.1, y * 1.1, h + 0.22),
                    (x * 1.1, y * 1.1, h + 0.3),
                ],
                [0.03, 0.045, 0.045, 0.0],
                grass,
                sides=7,
            )
        )
    green = kit.join("stalks", stalks)
    kit.paint(green, kit.vertical(GRASS_DARK, REED_LIGHT, 0.0, 1.4))
    kit.paint(kit.join("heads", heads), kit.flat(CATTAIL))
    return kit.finish("reeds"), 1200


def hedge(rng: random.Random):
    leaves = kit.material("Foliage", roughness=0.85)
    clumps = [
        kit.blob(
            "core",
            (0.0, 0.0, 0.5),
            (1.45, 0.42, 0.42),
            leaves,
            seed=2,
            bumps=0.08,
            floor=0.0,
        )
    ]
    for i in range(7):
        x = -1.3 + 2.6 * i / 6 + rng.uniform(-0.08, 0.08)
        r = rng.uniform(0.36, 0.44)
        clumps.append(
            kit.blob(
                f"clump{i}",
                (x, rng.uniform(-0.05, 0.05), 0.68 + rng.uniform(0, 0.12)),
                (r, r, r * 0.9),
                leaves,
                seed=i + 3,
                bumps=0.15,
                floor=0.0,
            )
        )
    body = kit.settle(
        kit.fuse("hedge", clumps, voxel=0.06, smooth=6, target_tris=1800)
    )
    lo, hi = kit.bounds(body)
    kit.paint(
        body,
        kit.foliage(
            LEAF_DARK, LEAF_LIGHT, Vector((0, 0, 0.45)), 1.5, lo.z, hi.z
        ),
    )
    return kit.finish("hedge"), 2000


BUILDERS: dict[str, kit.Builder] = {
    "rock_small": rock_small,
    "rock_medium": rock_medium,
    "rock_stack": rock_stack,
    "grass_tuft_a": grass_tuft_a,
    "grass_tuft_b": grass_tuft_b,
    "flower_red": flower_red,
    "flower_yellow": flower_yellow,
    "flower_blue": flower_blue,
    "reeds": reeds,
    "hedge": hedge,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
