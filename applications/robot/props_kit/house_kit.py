"""The house detail kit the facade grammar places (BuildingModule in
Vernon/pcg/mesh/building_mesh.h), in kit.py's conventions but for a wall rather
than the ground:
  - The pivot is on the wall's plane (y = 0) at the module's bottom center;
    the front, -Y, faces out of the wall, and a sliver of every module
    reaches behind the plane so it hides its back in the wall.
  - Downpipe pieces pivot on the pipe's axis instead, which the grammar
    holds 0.1 m off the wall.
  - Modules the grammar stretches along one axis (sill: X, shutter and
    pipe: Z) are 1 m along it and carry no detail that stretching would
    distort.
  - A "paint" node, near white, takes the building's scheme color (roof or
    accent) as its material's base color.

  blender -b --factory-startup --python house_kit.py -- [names] [--preview]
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

TRIM = srgb(0.95, 0.93, 0.88)
TRIM_SHADE = srgb(0.80, 0.79, 0.76)
SILL_DARK = srgb(0.74, 0.72, 0.68)
SILL_LIGHT = srgb(0.93, 0.91, 0.86)
PIPE_DARK = srgb(0.70, 0.71, 0.70)
PIPE_LIGHT = srgb(0.92, 0.92, 0.90)
PAINT_DARK = srgb(0.72, 0.72, 0.72)
PAINT_LIGHT = srgb(1.0, 1.0, 1.0)
LOUVER_GAP = srgb(0.22, 0.20, 0.18)
WOOD_DARK = srgb(0.46, 0.30, 0.18)
WOOD_LIGHT = srgb(0.70, 0.50, 0.32)
SOIL = srgb(0.30, 0.20, 0.13)
LEAF_DARK = srgb(0.20, 0.42, 0.16)
LEAF_LIGHT = srgb(0.46, 0.72, 0.28)
BLOOMS = {
    "red": (srgb(0.90, 0.20, 0.22), srgb(0.98, 0.55, 0.60)),
    "yellow": (srgb(0.98, 0.78, 0.16), srgb(1.0, 0.96, 0.84)),
    "blue": (srgb(0.48, 0.42, 0.92), srgb(0.95, 0.90, 1.0)),
}

PIPE_RADIUS = 0.045
# The gutter's outlet stands this far out from the pipe: the grammar's eave
# (0.45 m) and gutter (0.05 m) less the pipe's 0.1 m off the wall.
HEAD_REACH = 0.4
HEAD_HEIGHT = 0.36
SHOE_HEIGHT = 0.3


def _paint(obj, low, high, z0, z1, top_light=0.1):
    return kit.paint(obj, kit.vertical(low, high, z0, z1, top_light))


def sill(_rng: random.Random):
    stone = kit.material("Stone", roughness=0.85)
    slab = kit.box(
        "slab", (1.0, 0.18, 0.06), (0.0, -0.07, 0.04), stone, rounding=0.012
    )
    drip = kit.box(
        "drip", (0.96, 0.03, 0.03), (0.0, -0.145, 0.015), stone, rounding=0.008
    )
    _paint(
        kit.join("sill", [slab, drip]), SILL_DARK, SILL_LIGHT, 0.0, 0.07, 0.2
    )
    return kit.finish("house_sill"), 400


def _flower_box(colors):
    def build(rng: random.Random):
        wood = kit.material("Wood", roughness=0.75)
        leaf = kit.material("Leaf", roughness=0.8)
        bloom = kit.material("Bloom", roughness=0.6)
        planter = [
            kit.box(
                "planter",
                (0.9, 0.22, 0.17),
                (0.0, -0.1, 0.085),
                wood,
                rounding=0.015,
            ),
            kit.box(
                "lip",
                (0.94, 0.24, 0.03),
                (0.0, -0.1, 0.165),
                wood,
                rounding=0.01,
            ),
        ]
        _paint(kit.join("planter", planter), WOOD_DARK, WOOD_LIGHT, 0.0, 0.18)
        kit.paint(
            kit.box(
                "soil",
                (0.84, 0.17, 0.02),
                (0.0, -0.1, 0.18),
                wood,
                rounding=0.0,
            ),
            kit.flat(SOIL),
        )
        greens = []
        for i in range(7):
            x = -0.36 + (i * 0.12) + rng.uniform(-0.02, 0.02)
            greens.append(
                kit.blob(
                    f"green{i}",
                    (x, -0.1 + rng.uniform(-0.03, 0.03), 0.22),
                    (0.09, 0.08, 0.07),
                    leaf,
                    seed=i,
                    bumps=0.25,
                    subdivisions=2,
                )
            )
        for i in range(4):
            # Trailing leaves over the front lip.
            x = -0.33 + (i * 0.22) + rng.uniform(-0.03, 0.03)
            greens.append(
                kit.blob(
                    f"trail{i}",
                    (x, -0.21, 0.12),
                    (0.06, 0.035, 0.07),
                    leaf,
                    seed=10 + i,
                    subdivisions=2,
                )
            )
        center = Vector((0.0, -0.1, 0.18))
        kit.paint(
            kit.join("greens", greens),
            kit.foliage(LEAF_DARK, LEAF_LIGHT, center, 0.45, 0.1, 0.3),
        )
        heads = []
        for i in range(16):
            x = rng.uniform(-0.4, 0.4)
            y = rng.uniform(-0.18, -0.03)
            z = rng.uniform(0.25, 0.3)
            heads.append(
                kit.blob(
                    f"bloom{i}",
                    (x, y, z),
                    (0.035, 0.035, 0.03),
                    bloom,
                    seed=30 + i,
                    bumps=0.1,
                    subdivisions=1,
                )
            )
        base, light = colors
        kit.paint(
            kit.join("blooms", heads),
            lambda p, n: kit.mix(
                base,
                light,
                0.15 + 0.35 * max(n.z, 0.0) + 0.1 * math.sin(p.x * 40.0),
            ),
        )
        return None

    return build


def flower_box(colors_name: str):
    build = _flower_box(BLOOMS[colors_name])

    def builder(rng: random.Random):
        build(rng)
        return kit.finish(f"house_flower_box_{colors_name}"), 4000

    return builder


def shutter(_rng: random.Random):
    """A louvered shutter 0.44 m wide and 1 m tall, which the grammar
    stretches to its window's height."""
    paint = kit.material("Paint", roughness=0.7)
    # Its own material, so tinting the paint node leaves the gaps between the
    # louvers dark.
    gap = kit.material("Gap", roughness=0.9)
    backing = kit.box(
        "backing", (0.36, 0.01, 0.96), (0.0, 0.0, 0.5), gap, rounding=0.0
    )
    kit.paint(backing, kit.flat(LOUVER_GAP))
    parts = [
        kit.box(
            "stile_l",
            (0.05, 0.05, 1.0),
            (-0.195, -0.02, 0.5),
            paint,
            rounding=0.008,
        ),
        kit.box(
            "stile_r",
            (0.05, 0.05, 1.0),
            (0.195, -0.02, 0.5),
            paint,
            rounding=0.008,
        ),
        kit.box(
            "rail_b",
            (0.34, 0.045, 0.06),
            (0.0, -0.02, 0.03),
            paint,
            rounding=0.006,
        ),
        kit.box(
            "rail_m",
            (0.34, 0.045, 0.05),
            (0.0, -0.02, 0.5),
            paint,
            rounding=0.006,
        ),
        kit.box(
            "rail_t",
            (0.34, 0.045, 0.06),
            (0.0, -0.02, 0.97),
            paint,
            rounding=0.006,
        ),
    ]
    slats = 9
    for half, (z0, z1) in enumerate(((0.06, 0.475), (0.525, 0.94))):
        for i in range(slats):
            z = z0 + ((i + 0.5) * (z1 - z0) / slats)
            parts.append(
                kit.box(
                    f"louver{half}_{i}",
                    (0.34, 0.012, 0.055),
                    (0.0, -0.022, z),
                    paint,
                    rotation=(math.radians(-40.0), 0.0, 0.0),
                    rounding=0.0,
                )
            )
    # Darker toward each louver's lower edge, where the one above shades it.
    kit.paint(
        kit.join("paint", parts),
        lambda p, n: kit.mix(
            PAINT_DARK,
            PAINT_LIGHT,
            0.55 + 0.45 * max(-n.y, 0.0) + 0.25 * max(n.z, 0.0),
        ),
    )
    return kit.finish("house_shutter", separate=("paint",)), 1200


def canopy(_rng: random.Random):
    """A front-gabled hood over a door on two knee braces, 1.9 m wide and
    0.85 m deep; its roof is the "paint" node."""
    wood = kit.material("Trim", roughness=0.7)
    roofing = kit.material("Roof", roughness=0.75)
    eave = 0.5
    rise = 0.42
    half = 0.97
    depth = 0.88
    angle = math.atan2(rise, half)
    slab_length = math.hypot(half, rise) + 0.04
    slabs = []
    for side in (-1.0, 1.0):
        slabs.append(
            kit.box(
                f"slab{int(side)}",
                (slab_length, depth, 0.06),
                (
                    side * 0.5 * half,
                    -0.5 * depth + 0.01,
                    eave + 0.5 * rise + 0.03,
                ),
                roofing,
                rotation=(0.0, side * angle, 0.0),
                rounding=0.012,
            )
        )
    kit.paint(
        kit.join("paint", slabs),
        lambda p, n: kit.mix(
            PAINT_DARK, PAINT_LIGHT, 0.6 + 0.4 * max(n.z, 0.0)
        ),
    )
    trim = [
        kit.prism(
            "pediment",
            [
                (-half + 0.06, eave),
                (half - 0.06, eave),
                (0.0, eave + rise - 0.03),
            ],
            0.05,
            wood,
            origin=(0.0, -depth + 0.06, 0.0),
            rounding=0.008,
        ),
        kit.box(
            "soffit",
            (2.0 * half - 0.1, depth - 0.04, 0.03),
            (0.0, -0.5 * depth, eave + 0.015),
            wood,
            rounding=0.0,
        ),
    ]
    brace = math.atan2(0.4, 0.62)
    for x in (-0.78, 0.78):
        trim += [
            kit.box(
                f"post{x}",
                (0.07, 0.06, 0.5),
                (x, -0.02, 0.25),
                wood,
                rounding=0.01,
            ),
            kit.box(
                f"arm{x}",
                (0.07, 0.7, 0.06),
                (x, -0.36, eave - 0.03),
                wood,
                rounding=0.01,
            ),
            kit.box(
                f"brace{x}",
                (0.06, 0.74, 0.06),
                (x, -0.33, 0.27),
                wood,
                rotation=(-brace, 0.0, 0.0),
                rounding=0.01,
            ),
        ]
    _paint(kit.join("trim", trim), TRIM_SHADE, TRIM, 0.0, eave)
    return kit.finish("house_canopy", separate=("paint",)), 2500


def porch(_rng: random.Random):
    """Posts, rails and a lean-to roof over a 2.9 m by 1.7 m deck, which the
    grammar draws down to the ground; the pivot is on the deck. Its roof is
    the "paint" node."""
    wood = kit.material("Trim", roughness=0.7)
    roofing = kit.material("Roof", roughness=0.75)
    wall_z = 2.85
    front_z = 2.55
    reach = 1.72
    angle = math.atan2(wall_z - front_z, reach)
    roof = kit.box(
        "roof",
        (3.0, math.hypot(reach, wall_z - front_z) + 0.04, 0.08),
        (0.0, -0.5 * reach + 0.01, 0.5 * (wall_z + front_z) + 0.04),
        roofing,
        rotation=(angle, 0.0, 0.0),
        rounding=0.015,
    )
    kit.paint(
        roof,
        lambda p, n: kit.mix(
            PAINT_DARK, PAINT_LIGHT, 0.6 + 0.4 * max(n.z, 0.0)
        ),
    )
    roof.name = "paint"
    trim = [
        kit.box(
            "ledger",
            (2.9, 0.08, 0.16),
            (0.0, 0.0, wall_z - 0.1),
            wood,
            rounding=0.01,
        ),
        kit.box(
            "beam",
            (2.8, 0.16, 0.2),
            (0.0, -1.45, front_z - 0.12),
            wood,
            rounding=0.015,
        ),
        kit.box(
            "fascia",
            (3.0, 0.04, 0.14),
            (0.0, -reach - 0.01, front_z - 0.02),
            wood,
            rounding=0.008,
        ),
    ]
    for x in (-1.25, 1.25):
        trim += [
            kit.box(
                f"post{x}",
                (0.14, 0.14, front_z - 0.2),
                (x, -1.45, 0.5 * (front_z - 0.2)),
                wood,
                rounding=0.02,
            ),
            kit.box(
                f"base{x}",
                (0.2, 0.2, 0.12),
                (x, -1.45, 0.06),
                wood,
                rounding=0.02,
            ),
            kit.box(
                f"cap{x}",
                (0.2, 0.2, 0.08),
                (x, -1.45, front_z - 0.24),
                wood,
                rounding=0.02,
            ),
            kit.box(
                f"rail{x}",
                (0.07, 1.36, 0.07),
                (x, -0.74, 0.92),
                wood,
                rounding=0.012,
            ),
            kit.box(
                f"foot{x}",
                (0.06, 1.36, 0.05),
                (x, -0.74, 0.12),
                wood,
                rounding=0.01,
            ),
        ]
        for i in range(8):
            trim.append(
                kit.box(
                    f"baluster{x}_{i}",
                    (0.04, 0.04, 0.78),
                    (x, -0.16 - i * 0.16, 0.52),
                    wood,
                    rounding=0.0,
                )
            )
    for i in range(5):
        x = -1.2 + i * 0.6
        trim.append(
            kit.box(
                f"rafter{i}",
                (0.06, reach - 0.1, 0.1),
                (x, -0.5 * reach, 0.5 * (wall_z + front_z) - 0.06),
                wood,
                rotation=(angle, 0.0, 0.0),
                rounding=0.0,
            )
        )
    _paint(kit.join("trim", trim), TRIM_SHADE, TRIM, 0.0, 2.0)
    return kit.finish("house_porch", separate=("paint",)), 5000


def _pipe_paint(obj, z1):
    return _paint(obj, PIPE_DARK, PIPE_LIGHT, 0.0, z1, 0.15)


def downpipe(_rng: random.Random):
    pipe = kit.material("Pipe", roughness=0.4)
    _pipe_paint(
        kit.cylinder(
            "pipe",
            PIPE_RADIUS,
            1.0,
            (0.0, 0.0, 0.5),
            pipe,
            sides=10,
            rounding=0.0,
        ),
        1.0,
    )
    return kit.finish("house_downpipe"), 200


def downpipe_head(_rng: random.Random):
    """The swan neck from the gutter's outlet, `HEAD_REACH` out and
    `HEAD_HEIGHT` up, back to the pipe on the wall."""
    pipe = kit.material("Pipe", roughness=0.4)
    neck = kit.tube(
        "neck",
        [
            (0.0, 0.0, 0.0),
            (0.0, 0.0, 0.08),
            (0.0, -0.06, 0.13),
            (0.0, -HEAD_REACH + 0.06, 0.25),
            (0.0, -HEAD_REACH, 0.3),
            (0.0, -HEAD_REACH, HEAD_HEIGHT),
        ],
        [PIPE_RADIUS] * 6,
        pipe,
        sides=10,
    )
    parts = [
        neck,
        kit.cylinder(
            "collar",
            PIPE_RADIUS + 0.012,
            0.05,
            (0.0, 0.0, 0.04),
            pipe,
            sides=10,
            rounding=0.0,
        ),
        kit.box(
            "strap", (0.03, 0.1, 0.03), (0.0, 0.05, 0.04), pipe, rounding=0.0
        ),
    ]
    _pipe_paint(kit.join("head", parts), HEAD_HEIGHT)
    return kit.finish("house_downpipe_head"), 800


def downpipe_shoe(_rng: random.Random):
    """The kick-out at the pipe's foot, `SHOE_HEIGHT` tall, its mouth turned
    away from the wall."""
    pipe = kit.material("Pipe", roughness=0.4)
    shoe = kit.tube(
        "shoe",
        [
            (0.0, 0.0, SHOE_HEIGHT),
            (0.0, 0.0, 0.14),
            (0.0, -0.05, 0.07),
            (0.0, -0.17, PIPE_RADIUS),
        ],
        [PIPE_RADIUS] * 4,
        pipe,
        sides=10,
    )
    parts = [
        shoe,
        kit.cylinder(
            "collar",
            PIPE_RADIUS + 0.012,
            0.05,
            (0.0, 0.0, SHOE_HEIGHT - 0.04),
            pipe,
            sides=10,
            rounding=0.0,
        ),
        kit.box(
            "strap",
            (0.03, 0.1, 0.03),
            (0.0, 0.05, SHOE_HEIGHT - 0.04),
            pipe,
            rounding=0.0,
        ),
    ]
    _pipe_paint(kit.join("shoe", parts), SHOE_HEIGHT)
    return kit.finish("house_downpipe_shoe"), 800


BUILDERS: dict[str, kit.Builder] = {
    "house_sill": sill,
    "house_flower_box_red": flower_box("red"),
    "house_flower_box_yellow": flower_box("yellow"),
    "house_flower_box_blue": flower_box("blue"),
    "house_shutter": shutter,
    "house_canopy": canopy,
    "house_porch": porch,
    "house_downpipe": downpipe,
    "house_downpipe_head": downpipe_head,
    "house_downpipe_shoe": downpipe_shoe,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
