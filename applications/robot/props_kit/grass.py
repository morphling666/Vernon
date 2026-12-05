"""Ground-cover grass of the stylized kit (kit.py's conventions): clumps of
three crossed quads cut out by a blade texture, which the planet scatters by
the thousand, so a clump costs 24 triangles.

blender -b --factory-startup --python grass.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import bpy  # noqa: E402
import kit  # noqa: E402
import numpy as np  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Vector  # noqa: E402

UP = Vector((0.0, 0.0, 1.0))
# Roots near the terrain's lit grass layer, so a carpet reads as the ground
# growing rather than a darker layer laid on it; tips lighter, catching sun.
ROOT = srgb(0.46, 0.56, 0.22)
TIP = srgb(0.74, 0.86, 0.36)
TALL_ROOT = srgb(0.16, 0.36, 0.12)
TALL_TIP = srgb(0.42, 0.68, 0.22)
# How far the shading normals bend from a card's toward the sky: grass lit as
# the ground it covers, not as upright cards, which go dark seen edge-on.
NORMAL_BEND = 0.85
# Rows of vertices up each card: the wind bends by height squared
# (wind.py), which a card curves to only with a row between root and tip.
ROWS = 3
# Cards reach below the ground, so slopes and the terrain's coarser heights
# show no gap under a clump.
SINK = 0.02


def blade_texture(
    rng: random.Random,
    size: int = 256,
    count: int = 16,
    widths: tuple[float, float] = (0.022, 0.04),
) -> np.ndarray:
    """Tapered, gently curving blades growing from the bottom row, near-white
    sRGB values darkening toward the roots, for the vertex colors to tint."""
    ys, xs = np.mgrid[0:size, 0:size].astype(np.float32) + 0.5
    x, y = xs / size, ys / size
    color = np.zeros((size, size, 3), np.float32)
    alpha = np.zeros((size, size), np.float32)
    pixel = 1.0 / size
    for i in range(count):
        root = (i + rng.uniform(0.1, 0.9)) / count * 0.9 + 0.05
        height = rng.uniform(0.55, 0.98)
        lean = rng.uniform(-0.22, 0.22)
        width = rng.uniform(*widths)
        t = np.clip(y / height, 0.0, 1.0)
        center = root + lean * t * t
        half = width * (1.0 - t) ** 0.8 * (y < height)
        edge = (half - np.abs(x - center)) / pixel
        cover = np.clip(edge, 0.0, 1.0)
        shade = (
            0.80
            + 0.20 * t
            + rng.uniform(-0.05, 0.05)
            - 0.10 * (1.0 - np.clip(edge / 3.0, 0.0, 1.0))
        )
        color = (
            color * (1.0 - cover[..., None])
            + shade[..., None] * cover[..., None]
        )
        alpha = np.maximum(alpha, cover)
    # Bleeding the blade color under the transparent texels keeps dark fringes
    # out of the mips the cutout samples at a distance.
    mean = color[alpha > 0.5].mean(axis=0)
    color = np.where(alpha[..., None] > 0.02, color, mean)
    return np.concatenate([np.clip(color, 0.0, 1.0), alpha[..., None]], -1)


def flower_texture(
    rng: random.Random,
    petal: tuple[float, float, float],
    heart: tuple[float, float, float],
    size: int = 256,
) -> np.ndarray:
    """Leaves and stems under five-petaled heads, in their own sRGB colors,
    which the white-tipped vertex colors leave as painted."""
    # Leaves as light as the lawn's tips and heads wide, so a patch shows
    # its color, not its greens, from as far as it is drawn.
    leaves = blade_texture(rng, size, count=8, widths=(0.03, 0.05))
    leaf = np.array([0.62, 0.80, 0.32], np.float32)
    color = leaves[..., :3] * leaf
    alpha = leaves[..., 3].copy()
    for i in range(6):
        stem_x = (i + rng.uniform(0.2, 0.8)) / 6 * 0.84 + 0.08
        stem_top = rng.uniform(0.6, 0.84)
        ys, xs = np.mgrid[0:size, 0:size].astype(np.float32) + 0.5
        x, y = xs / size, ys / size
        stem = (np.abs(x - stem_x) < 0.008) & (y < stem_top)
        color[stem] = leaf * 0.85
        alpha[stem] = 1.0
        # Petal lobes: a radius swelling five times around the heart.
        radius = rng.uniform(0.09, 0.12)
        dx, dy = x - stem_x, y - stem_top
        r = np.hypot(dx, dy)
        theta = np.arctan2(dy, dx) + rng.uniform(0.0, math.tau)
        lobes = radius * (0.72 + 0.28 * np.cos(5.0 * theta))
        head = r < lobes
        shade = 0.88 + 0.12 * (1.0 - r / radius)
        color[head] = np.array(petal, np.float32) * shade[head, None]
        alpha[head] = 1.0
        center = r < radius * 0.3
        color[center] = heart
    mean = color[alpha > 0.5].mean(axis=0)
    color = np.where(alpha[..., None] > 0.02, color, mean)
    return np.concatenate([np.clip(color, 0.0, 1.0), alpha[..., None]], -1)


def clump(
    name: str,
    rng: random.Random,
    height: float,
    width: float,
    colors: tuple = (ROOT, TIP),
    rows: int = ROWS,
    blades: int = 16,
    blade_widths: tuple[float, float] = (0.022, 0.04),
    engine: str = "materials/ground_cover",
    texture: np.ndarray | None = None,
) -> bpy.types.Object:
    """Three cards crossing at the pivot, 60 degrees apart and turned by a
    random angle, each with both faces sharing the up-bent normals."""
    if texture is None:
        texture = blade_texture(rng, count=blades, widths=blade_widths)
    mat = kit.masked_material(
        "GrassCard",
        kit.image(f"{name}_blades", texture),
        roughness=0.85,
        engine=engine,
    )
    verts, faces, uvs, normals = [], [], [], []
    turn = rng.uniform(0.0, math.pi)
    for card in range(3):
        a = turn + card * math.pi / 3.0
        across = Vector((math.cos(a), math.sin(a), 0.0))
        facing = UP.cross(across)
        for front in (True, False):
            n = facing if front else -facing
            shading = (n * (1.0 - NORMAL_BEND) + UP * NORMAL_BEND).normalized()
            base = len(verts)
            for row in range(rows):
                v = row / (rows - 1)
                z = -SINK + v * (height + SINK)
                for u in (0.0, 1.0):
                    verts.append(across * ((u - 0.5) * width) + UP * z)
                    uvs.append((u if front else 1.0 - u, v))
                    normals.append(shading)
            for row in range(rows - 1):
                quad = (
                    base + 2 * row,
                    base + 2 * row + 1,
                    base + 2 * row + 3,
                    base + 2 * row + 2,
                )
                faces.append(quad if front else tuple(reversed(quad)))
    mesh = bpy.data.meshes.new(name)
    mesh.from_pydata([tuple(v) for v in verts], [], faces)
    mesh.update()
    layer = mesh.uv_layers.new(name="UVMap")
    for loop in mesh.loops:
        layer.data[loop.index].uv = uvs[loop.vertex_index]
    for poly in mesh.polygons:
        poly.use_smooth = True
    mesh.normals_split_custom_set_from_vertices([tuple(n) for n in normals])
    mesh.materials.append(mat)
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.scene.collection.objects.link(obj)
    kit.paint(obj, kit.vertical(*colors, 0.0, height))
    return kit.finish(name)


def grass_card_a(rng: random.Random):
    return clump("grass_card_a", rng, 0.32, 0.55), 24


def grass_card_b(rng: random.Random):
    return clump("grass_card_b", rng, 0.5, 0.65), 24


def grass_tall(rng: random.Random):
    """Encounter grass, as in the monster games: knee high, darker and
    denser than the lawn, so its patch reads from afar as where monsters
    hide. A fourth row lets its taller blades curve under the wind."""
    return (
        clump(
            "grass_tall",
            rng,
            0.85,
            0.75,
            colors=(TALL_ROOT, TALL_TIP),
            rows=4,
            blades=22,
            blade_widths=(0.03, 0.05),
            engine="materials/encounter_grass",
        ),
        36,
    )


# sRGB petal and heart colors of the flower cards.
FLOWER_COLORS = {
    "red": ((0.93, 0.27, 0.30), (1.0, 0.86, 0.35)),
    "yellow": ((1.0, 0.84, 0.25), (0.95, 0.55, 0.15)),
    "blue": ((0.45, 0.58, 0.98), (1.0, 0.95, 0.80)),
}


def _flower_card(name: str, color: str, rng: random.Random):
    """Meadow flowers for the planet's vegetation fields: a lawn clump's
    three cards painted with blooms, so a patch costs as little as grass."""
    petal, heart = FLOWER_COLORS[color]
    return (
        clump(
            name,
            rng,
            0.4,
            0.5,
            colors=(srgb(0.78, 0.82, 0.74), srgb(1.0, 1.0, 1.0)),
            engine="materials/meadow",
            texture=flower_texture(rng, petal, heart),
        ),
        24,
    )


BUILDERS = {
    "grass_card_a": grass_card_a,
    "grass_card_b": grass_card_b,
    "grass_tall": grass_tall,
    **{
        f"flower_card_{color}": (
            lambda rng, color=color: _flower_card(
                f"flower_card_{color}", color, rng
            )
        )
        for color in FLOWER_COLORS
    },
}

if __name__ == "__main__":
    kit.build(BUILDERS)
