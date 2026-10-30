"""Street furniture the themes scatter along roads and in parks, in kit.py's
conventions: the streetlamp (lamp_round_top), the park bench (wooden_bench)
and the direction signpost (wooden_direction_sign).

  blender -b --factory-startup --python street_kit.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kit  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Matrix, Vector, noise  # noqa: E402

IRON_DARK = srgb(0.12, 0.17, 0.18)
IRON_LIGHT = srgb(0.30, 0.38, 0.38)
GLOW = srgb(1.0, 0.86, 0.60)
WOOD_DARK = srgb(0.48, 0.30, 0.17)
WOOD_LIGHT = srgb(0.80, 0.56, 0.33)
BOARD_DARK = srgb(0.78, 0.70, 0.56)
BOARD_LIGHT = srgb(0.97, 0.92, 0.80)
LETTERING = srgb(0.32, 0.24, 0.18)


def _iron(obj, z1):
    return kit.paint(obj, kit.vertical(IRON_DARK, IRON_LIGHT, 0.0, z1, 0.25))


def lamp(_rng: random.Random):
    """A cast-iron streetlamp 4 m tall: a fluted plinth, a tapering pole with
    collars, and a glowing globe under a flared cap."""
    metal = kit.material("Metal", roughness=0.45)
    glow = kit.material(
        "Glow", roughness=0.3, emission=GLOW, emission_strength=2.5
    )
    parts = [
        kit.cylinder(
            "foot", 0.2, 0.08, (0.0, 0.0, 0.04), metal, sides=8, rounding=0.015
        ),
        kit.cylinder(
            "plinth",
            0.16,
            0.42,
            (0.0, 0.0, 0.29),
            metal,
            sides=8,
            top_radius=0.1,
            rounding=0.015,
        ),
        kit.cylinder(
            "plinth_cap",
            0.12,
            0.05,
            (0.0, 0.0, 0.52),
            metal,
            sides=12,
            rounding=0.01,
        ),
        kit.cylinder(
            "pole",
            0.062,
            2.86,
            (0.0, 0.0, 0.53 + 1.43),
            metal,
            sides=12,
            top_radius=0.045,
            rounding=0.0,
        ),
    ]
    for i, z in enumerate((0.85, 2.3, 3.32)):
        parts.append(
            kit.cylinder(
                f"collar{i}",
                0.08 - 0.008 * i,
                0.06,
                (0.0, 0.0, z),
                metal,
                sides=12,
                rounding=0.01,
            )
        )
    parts += [
        kit.cylinder(
            "cup",
            0.05,
            0.14,
            (0.0, 0.0, 3.46),
            metal,
            sides=16,
            top_radius=0.17,
            rounding=0.01,
        ),
        kit.cylinder(
            "brim",
            0.27,
            0.03,
            (0.0, 0.0, 3.93),
            metal,
            sides=20,
            rounding=0.008,
        ),
        kit.cylinder(
            "cap",
            0.26,
            0.16,
            (0.0, 0.0, 4.02),
            metal,
            sides=20,
            top_radius=0.035,
            rounding=0.01,
        ),
        kit.blob(
            "finial",
            (0.0, 0.0, 4.15),
            (0.05, 0.05, 0.06),
            metal,
            seed=2,
            bumps=0.0,
            subdivisions=2,
        ),
    ]
    _iron(kit.join("iron", parts), 4.1)
    globe = kit.blob(
        "globe",
        (0.0, 0.0, 3.71),
        (0.21, 0.21, 0.24),
        glow,
        seed=1,
        bumps=0.0,
        subdivisions=3,
    )
    kit.paint(globe, kit.flat(GLOW))
    return kit.finish("lamp"), 3600


def bench(_rng: random.Random):
    """A park bench 1.7 m long: wooden slats on cast-iron sides with
    scrolled arms."""
    wood = kit.material("Wood", roughness=0.7)
    metal = kit.material("Metal", roughness=0.45)
    length = 1.7
    slats = []
    for i in range(4):
        y = -0.2 + i * 0.12
        slats.append(
            kit.box(
                f"seat{i}",
                (length, 0.1, 0.04),
                (0.0, y, 0.45),
                wood,
                rounding=0.012,
            )
        )
    lean = math.radians(14.0)
    for i in range(3):
        z = 0.62 + i * 0.13
        y = 0.25 + (z - 0.5) * math.tan(lean)
        slats.append(
            kit.box(
                f"back{i}",
                (length, 0.1, 0.035),
                (0.0, y, z),
                wood,
                rotation=(math.radians(76.0), 0.0, 0.0),
                rounding=0.012,
            )
        )
    kit.paint(
        kit.join("wood", slats),
        lambda p, n: kit.mix(
            WOOD_DARK,
            WOOD_LIGHT,
            0.45
            + 0.35 * max(n.z, 0.0)
            + 0.12 * noise.noise(Vector((p.x * 2.0, p.y * 30.0, p.z * 30.0))),
        ),
    )
    frame = []
    for x in (-0.72, 0.0, 0.72):
        side = x != 0.0
        frame += [
            kit.box(
                f"rail{x}",
                (0.05, 0.5, 0.05),
                (x, 0.02, 0.405),
                metal,
                rounding=0.01,
            ),
            kit.box(
                f"back_leg{x}",
                (0.05, 0.05, 0.98),
                (x, 0.24 + 0.49 * math.tan(lean) - 0.1, 0.49),
                metal,
                rotation=(-lean, 0.0, 0.0),
                rounding=0.01,
            ),
        ]
        if not side:
            continue
        frame += [
            kit.box(
                f"front_leg{x}",
                (0.055, 0.055, 0.43),
                (x, -0.22, 0.215),
                metal,
                rounding=0.012,
            ),
            kit.box(
                f"foot_f{x}",
                (0.08, 0.12, 0.03),
                (x, -0.23, 0.015),
                metal,
                rounding=0.008,
            ),
            kit.box(
                f"foot_b{x}",
                (0.08, 0.12, 0.03),
                (x, 0.13, 0.015),
                metal,
                rounding=0.008,
            ),
            kit.box(
                f"arm{x}",
                (0.06, 0.5, 0.04),
                (x, -0.02, 0.67),
                metal,
                rounding=0.012,
            ),
            kit.box(
                f"arm_post{x}",
                (0.045, 0.045, 0.22),
                (x, -0.24, 0.56),
                metal,
                rounding=0.01,
            ),
            kit.blob(
                f"scroll{x}",
                (x, -0.27, 0.67),
                (0.04, 0.05, 0.04),
                metal,
                seed=7,
                bumps=0.0,
                subdivisions=2,
            ),
        ]
    _iron(kit.join("iron", frame), 1.0)
    return kit.finish("wooden_bench"), 3200


def signpost(_rng: random.Random):
    """A wooden post with two arrow boards pointing different ways."""
    wood = kit.material("Wood", roughness=0.8)
    board_mat = kit.material("Board", roughness=0.75)
    post = [
        kit.box(
            "post", (0.11, 0.11, 2.1), (0.0, 0.0, 1.05), wood, rounding=0.015
        ),
        kit.cylinder(
            "tip",
            0.1,
            0.12,
            (0.0, 0.0, 2.16),
            wood,
            sides=4,
            top_radius=0.0,
            rotation=(0.0, 0.0, math.radians(45.0)),
            rounding=0.0,
        ),
        kit.box("foot", (0.2, 0.2, 0.1), (0.0, 0.0, 0.05), wood, rounding=0.02),
    ]
    kit.paint(
        kit.join("post", post),
        kit.vertical(WOOD_DARK, WOOD_LIGHT, 0.0, 2.2, 0.2),
    )
    boards = []
    letters = []
    for i, (z, direction, turn) in enumerate(
        ((1.82, 1.0, 0.25), (1.5, -1.0, -0.4))
    ):
        tip, half = 0.82, 0.1
        outline = [
            (0.0, z - half),
            (tip - 0.14, z - half),
            (tip, z),
            (tip - 0.14, z + half),
            (0.0, z + half),
        ]
        if direction < 0.0:
            outline = [(-x, zz) for x, zz in reversed(outline)]
        board = kit.prism(
            f"board{i}",
            outline,
            0.035,
            board_mat,
            origin=(0.0, -0.09, 0.0),
            rounding=0.01,
        )
        board.matrix_world = Matrix.Rotation(turn, 4, "Z") @ board.matrix_world
        boards.append(board)
        for k in range(4):
            x = direction * (0.12 + 0.13 * k)
            mark = kit.box(
                f"mark{i}_{k}",
                (0.08, 0.01, 0.06),
                (x, -0.095, z),
                board_mat,
                rounding=0.0,
            )
            mark.matrix_world = (
                Matrix.Rotation(turn, 4, "Z") @ mark.matrix_world
            )
            letters.append(mark)
    kit.paint(
        kit.join("boards", boards),
        lambda p, n: kit.mix(
            BOARD_DARK, BOARD_LIGHT, 0.55 + 0.35 * max(-n.y, n.z, 0.0)
        ),
    )
    kit.paint(kit.join("letters", letters), kit.flat(LETTERING))
    return kit.finish("wooden_direction_sign"), 1600


RAILING = 2.0
RAILING_HEIGHT = 1.05
PAINT_SHADE = srgb(0.78, 0.80, 0.82)
PAINT_WHITE = srgb(0.98, 0.97, 0.94)


def bridge_railing(_rng: random.Random):
    """A white railing section RAILING long along x, which the client
    stretches along a bridge deck's edges (road_mesh.h's road_railing_label):
    capped posts at both ends, a handrail, a lower rail and balusters."""
    paint = kit.material("Paint", roughness=0.6)
    post = 0.12
    parts = []
    for i, x in enumerate((-0.5 * RAILING, 0.5 * RAILING)):
        parts += [
            kit.box(
                f"post{i}",
                (post, post, RAILING_HEIGHT),
                (x, 0.0, 0.5 * RAILING_HEIGHT),
                paint,
                rounding=0.015,
            ),
            kit.box(
                f"cap{i}",
                (post + 0.05, post + 0.05, 0.05),
                (x, 0.0, RAILING_HEIGHT + 0.025),
                paint,
                rounding=0.012,
            ),
        ]
    parts += [
        kit.box(
            "handrail",
            (RAILING, 0.1, 0.07),
            (0.0, 0.0, RAILING_HEIGHT - 0.06),
            paint,
            rounding=0.02,
        ),
        kit.box(
            "rail",
            (RAILING, 0.06, 0.05),
            (0.0, 0.0, 0.22),
            paint,
            rounding=0.012,
        ),
    ]
    count = 7
    for i in range(count):
        x = -0.5 * RAILING + (i + 1) * RAILING / (count + 1)
        parts.append(
            kit.box(
                f"baluster{i}",
                (0.045, 0.045, RAILING_HEIGHT - 0.3),
                (x, 0.0, 0.22 + 0.5 * (RAILING_HEIGHT - 0.3)),
                paint,
                rounding=0.008,
            )
        )
    kit.paint(
        kit.join("railing", parts),
        kit.vertical(PAINT_SHADE, PAINT_WHITE, 0.0, RAILING_HEIGHT, 0.2),
    )
    return kit.finish("bridge_railing"), 2400


BUILDERS: dict[str, kit.Builder] = {
    "lamp": lamp,
    "bench": bench,
    "signpost": signpost,
    "bridge_railing": bridge_railing,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
