"""Street furniture, ruins and magical props of the stylized kit (kit.py's
conventions).

  blender -b --factory-startup --python decorations.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kit  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Matrix, Vector  # noqa: E402
from nature import MOSS, STONE_DARK, STONE_LIGHT  # noqa: E402

WOOD_DARK = srgb(0.52, 0.32, 0.18)
WOOD_LIGHT = srgb(0.80, 0.56, 0.32)
PAINT_WHITE = srgb(0.96, 0.95, 0.90)
PAINT_SHADE = srgb(0.80, 0.82, 0.84)
IRON = srgb(0.17, 0.30, 0.28)
IRON_LIGHT = srgb(0.30, 0.46, 0.42)
LAMP_GLOW = srgb(1.0, 0.86, 0.55)
TWIG_DARK = srgb(0.36, 0.24, 0.14)
TWIG_LIGHT = srgb(0.68, 0.52, 0.32)
EGG = srgb(0.98, 0.94, 0.82)
CRYSTAL = srgb(0.45, 0.88, 1.0)
CRYSTAL_DEEP = srgb(0.20, 0.45, 0.95)
PORTAL = srgb(0.70, 0.45, 1.0)


def _wood(obj, z0: float = 0.0, z1: float = 1.0):
    return kit.paint(
        obj, kit.vertical(WOOD_DARK, WOOD_LIGHT, z0, z1, top_light=0.15)
    )


def bench(_rng: random.Random):
    wood = kit.material("Wood", roughness=0.75)
    iron = kit.material("Iron", roughness=0.45)
    for i in range(3):
        _wood(
            kit.box(
                f"seat{i}",
                (1.8, 0.14, 0.05),
                (0.0, -0.17 + i * 0.17, 0.46),
                wood,
            ),
            0.3,
            0.5,
        )
    for i in range(2):
        _wood(
            kit.box(
                f"back{i}",
                (1.8, 0.05, 0.13),
                (0.0, 0.29, 0.66 + i * 0.18),
                wood,
                rotation=(math.radians(-12.0), 0.0, 0.0),
            ),
            0.5,
            0.9,
        )
    for side in (-0.78, 0.78):
        frame = [
            kit.box(
                "leg_front",
                (0.06, 0.06, 0.44),
                (side, -0.22, 0.22),
                iron,
                rounding=0.015,
            ),
            kit.box(
                "leg_back",
                (0.06, 0.06, 0.9),
                (side, 0.27, 0.45),
                iron,
                rotation=(math.radians(-8.0), 0.0, 0.0),
                rounding=0.015,
            ),
            kit.box(
                "arm",
                (0.07, 0.56, 0.05),
                (side, 0.02, 0.66),
                iron,
                rounding=0.02,
            ),
            kit.box(
                "brace",
                (0.05, 0.5, 0.05),
                (side, 0.02, 0.2),
                iron,
                rounding=0.015,
            ),
        ]
        kit.paint(
            kit.join("frame", frame), kit.vertical(IRON, IRON_LIGHT, 0.0, 0.9)
        )
    return kit.finish("bench"), 1400


def lamp(_rng: random.Random):
    iron = kit.material("Iron", roughness=0.45)
    glow = kit.material(
        "LampGlow", roughness=0.3, emission=LAMP_GLOW, emission_strength=4.0
    )
    post = [
        kit.cylinder(
            "base", 0.2, 0.3, (0.0, 0.0, 0.15), iron, sides=12, top_radius=0.14
        ),
        kit.cylinder(
            "post", 0.07, 2.6, (0.0, 0.0, 1.6), iron, sides=10, top_radius=0.055
        ),
        kit.cylinder(
            "ring", 0.12, 0.08, (0.0, 0.0, 2.9), iron, sides=12, rounding=0.02
        ),
        kit.cylinder(
            "cap", 0.26, 0.16, (0.0, 0.0, 3.47), iron, sides=16, top_radius=0.08
        ),
        kit.blob(
            "finial",
            (0.0, 0.0, 3.6),
            (0.06, 0.06, 0.06),
            iron,
            seed=1,
            bumps=0.0,
            subdivisions=2,
        ),
    ]
    kit.paint(kit.join("post", post), kit.vertical(IRON, IRON_LIGHT, 0.0, 3.5))
    globe = kit.blob(
        "globe", (0.0, 0.0, 3.17), (0.24, 0.24, 0.27), glow, seed=2, bumps=0.0
    )
    kit.paint(globe, kit.flat(LAMP_GLOW))
    return kit.finish("lamp"), 1400


def _arrow(length: float, height: float) -> list[tuple[float, float]]:
    tip = height * 0.55
    return [
        (-length * 0.5, -height * 0.5),
        (length * 0.5 - tip, -height * 0.5),
        (length * 0.5, 0.0),
        (length * 0.5 - tip, height * 0.5),
        (-length * 0.5, height * 0.5),
    ]


def signpost(_rng: random.Random):
    wood = kit.material("Wood", roughness=0.75)
    paint = kit.material("Paint", roughness=0.6)
    _wood(kit.box("post", (0.12, 0.12, 1.9), (0.0, 0.0, 0.95), wood), 0.0, 1.9)
    _wood(kit.box("cap", (0.18, 0.18, 0.06), (0.0, 0.0, 1.93), wood), 1.8, 2.0)
    for i, (z, yaw, color) in enumerate(
        (
            (1.6, 0.0, srgb(0.95, 0.88, 0.70)),
            (1.28, math.radians(150.0), srgb(0.85, 0.93, 0.98)),
        )
    ):
        board = kit.prism(
            f"board{i}",
            _arrow(0.9, 0.24),
            0.05,
            paint,
            origin=(0.0, -0.09, 0.0),
        )
        board.matrix_world = (
            Matrix.Translation((0.0, 0.0, z))
            @ Matrix.Rotation(yaw, 4, "Z")
            @ Matrix.Translation((0.38, 0.0, 0.0))
            @ board.matrix_world
        )
        kit.paint(
            board,
            kit.vertical(kit.scale(color, 0.85), color, z - 0.12, z + 0.12),
        )
    return kit.finish("signpost"), 900


def fence(_rng: random.Random):
    paint = kit.material("Paint", roughness=0.6)
    parts = []
    for i in range(4):
        x = -1.45 + i * (2.9 / 3)
        parts.append(
            kit.box(
                f"post{i}",
                (0.12, 0.12, 0.85),
                (x, 0.0, 0.425),
                paint,
                rounding=0.025,
            )
        )
        parts.append(
            kit.cylinder(
                f"knob{i}",
                0.085,
                0.06,
                (x, 0.0, 0.88),
                paint,
                sides=10,
                top_radius=0.05,
                rounding=0.015,
            )
        )
    for i, z in enumerate((0.32, 0.64)):
        parts.append(
            kit.box(
                f"rail{i}",
                (3.0, 0.05, 0.11),
                (0.0, -0.075, z),
                paint,
                rounding=0.02,
            )
        )
    kit.paint(
        kit.join("fence", parts),
        kit.vertical(PAINT_SHADE, PAINT_WHITE, 0.0, 0.9),
    )
    return kit.finish("fence"), 900


def nest(rng: random.Random):
    twig = kit.material("Wood", roughness=0.85)
    shell = kit.material("Shell", roughness=0.5)
    twigs = []
    for i in range(22):
        a0 = rng.uniform(0.0, 2.0 * math.pi)
        sweep = rng.uniform(0.9, 1.6)
        r = rng.uniform(0.36, 0.46)
        z = rng.uniform(0.06, 0.24)
        points = [
            (
                r * math.cos(a0 + sweep * t),
                r * math.sin(a0 + sweep * t),
                z + 0.05 * math.sin(t * math.pi),
            )
            for t in (0.0, 0.5, 1.0)
        ]
        twigs.append(
            kit.tube(f"twig{i}", points, [0.03, 0.035, 0.02], twig, sides=5)
        )
    twigs.append(
        kit.blob(
            "bed",
            (0.0, 0.0, 0.05),
            (0.42, 0.42, 0.08),
            twig,
            seed=3,
            bumps=0.1,
            subdivisions=2,
            floor=0.0,
        )
    )
    body = kit.ground(kit.join("nest", twigs))
    kit.paint(body, kit.vertical(TWIG_DARK, TWIG_LIGHT, 0.0, 0.3))
    for i, (x, y, _a) in enumerate(kit.around(rng, 3, 0.13)):
        egg = kit.blob(
            f"egg{i}",
            (x, y, 0.2),
            (0.1, 0.1, 0.13),
            shell,
            seed=i,
            bumps=0.0,
            subdivisions=2,
        )
        kit.paint(egg, kit.vertical(kit.scale(EGG, 0.8), EGG, 0.1, 0.3))
    return kit.finish("nest"), 1800


def _stone(name: str, size, center, rotation=(0.0, 0.0, 0.0)):
    stone = kit.material("Stone", roughness=0.9)
    block = kit.box(name, size, center, stone, rotation=rotation, rounding=0.06)
    return block


def ruin_arch(rng: random.Random):
    blocks = []
    for side in (-1.25, 1.25):
        z = 0.0
        for i in range(5):
            h = rng.uniform(0.42, 0.5)
            jitter = (rng.uniform(-0.04, 0.04), rng.uniform(-0.04, 0.04))
            blocks.append(
                _stone(
                    f"pillar{side}_{i}",
                    (0.62, 0.58, h),
                    (side + jitter[0], jitter[1], z + h * 0.5),
                    (0.0, 0.0, rng.uniform(-0.06, 0.06)),
                )
            )
            z += h + 0.01
    spring = z
    # Voussoirs of a half circle; one near the crown has fallen.
    count = 9
    for i in range(count):
        if i == 6:
            continue
        a = math.pi * (i + 0.5) / count
        center = (
            1.25 * math.cos(math.pi - a),
            0.0,
            spring + 1.25 * math.sin(a),
        )
        blocks.append(
            _stone(
                f"voussoir{i}",
                (0.48, 0.56, 0.4),
                center,
                (0.0, a - math.pi * 0.5, 0.0),
            )
        )
    blocks.append(
        _stone("fallen", (0.48, 0.56, 0.4), (0.7, -0.75, 0.2), (0.3, 0.2, 0.5))
    )
    arch = kit.ground(kit.join("arch", blocks))
    lo, hi = kit.bounds(arch)
    kit.paint(arch, kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, lo.z, hi.z))
    return kit.finish("ruin_arch"), 2600


def _crystal(
    name: str,
    base: Vector,
    direction: Vector,
    length: float,
    radius: float,
    mat,
):
    d = direction.normalized()
    return kit.tube(
        name,
        [base, base + d * length * 0.75, base + d * length],
        [radius, radius * 0.95, 0.0],
        mat,
        sides=6,
    )


def crystal_cluster(rng: random.Random):
    glow = kit.material(
        "Crystal", roughness=0.15, emission=CRYSTAL, emission_strength=1.5
    )
    stone = kit.material("Stone", roughness=0.9)
    rock = kit.blob(
        "base",
        (0.0, 0.0, 0.1),
        (0.55, 0.5, 0.25),
        stone,
        seed=4,
        bumps=0.25,
        subdivisions=2,
        floor=0.0,
    )
    kit.paint(rock, kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, 0.0, 0.35, 0.5))
    shards = [
        _crystal(
            "main",
            Vector((0.0, 0.0, 0.1)),
            Vector((0.05, 0.0, 1.0)),
            1.5,
            0.16,
            glow,
        )
    ]
    for i, (x, y, a) in enumerate(kit.around(rng, 6, 0.3)):
        tilt = Vector((math.cos(a) * 0.6, math.sin(a) * 0.6, 1.0))
        shards.append(
            _crystal(
                f"shard{i}",
                Vector((x, y, 0.08)),
                tilt,
                rng.uniform(0.45, 0.95),
                rng.uniform(0.07, 0.11),
                glow,
            )
        )
    kit.paint(
        kit.join("shards", shards),
        kit.vertical(CRYSTAL_DEEP, CRYSTAL, 0.0, 1.4),
    )
    return kit.finish("crystal_cluster"), 900


def portal_stone(rng: random.Random):
    stone = kit.material("Stone", roughness=0.9)
    glow = kit.material(
        "PortalGlow", roughness=0.2, emission=PORTAL, emission_strength=2.0
    )
    base = kit.blob(
        "plinth",
        (0.0, 0.0, 0.12),
        (1.1, 0.55, 0.22),
        stone,
        seed=7,
        bumps=0.15,
        subdivisions=3,
        floor=0.0,
    )
    ring_points = [
        (1.05 * math.cos(a), 0.0, 1.35 + 1.05 * math.sin(a))
        for a in (2.0 * math.pi * k / 24 for k in range(25))
    ]
    ring = kit.tube("ring", ring_points, [0.2] * 25, stone, sides=10)
    for i, (x, z) in enumerate(((-0.95, 0.75), (0.95, 0.75))):
        kit.paint(
            kit.box(
                f"foot{i}",
                (0.42, 0.42, 0.7),
                (x * 0.8, 0.0, z * 0.5 + 0.12),
                stone,
                rounding=0.08,
            ),
            kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, 0.0, 2.6),
        )
    frame = kit.join("frame", [base, ring])
    kit.paint(frame, kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, 0.0, 2.6))
    veil = kit.cylinder(
        "veil",
        0.9,
        0.04,
        (0.0, 0.0, 1.35),
        glow,
        sides=24,
        rotation=(math.radians(90.0), 0.0, 0.0),
        rounding=0.0,
    )
    kit.paint(veil, kit.flat(PORTAL))
    return kit.finish("portal_stone"), 2000


BUILDERS: dict[str, kit.Builder] = {
    "bench": bench,
    "lamp": lamp,
    "signpost": signpost,
    "fence": fence,
    "nest": nest,
    "ruin_arch": ruin_arch,
    "crystal_cluster": crystal_cluster,
    "portal_stone": portal_stone,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
