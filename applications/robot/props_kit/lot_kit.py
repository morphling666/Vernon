"""The lot kit the building grammar dresses a house's lot with (the lot
modules of BuildingModule in Vernon/pcg/mesh/building_mesh.h), in kit.py's
conventions, and the fence and hedge sites the themes scatter:
  - Runs (fence, hedge, flower beds) are 2 m long along X, centered on the
    pivot, and carry no detail that the grammar's stretch to a run's length
    (0.75 to 1.35 times) would distort. A fence section has no posts; the
    grammar stands lot_fence_post at both ends of every section.
  - A "paint" node, near white, takes the building's accent as its
    material's base color: the pickets, a gate's leaf, a mailbox.
  - Every module stands on the ground at its pivot; the grammar sets each on
    the ground the client samples there.

  blender -b --factory-startup --python lot_kit.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kit  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Vector, noise  # noqa: E402

TRIM = srgb(0.96, 0.94, 0.89)
TRIM_SHADE = srgb(0.78, 0.77, 0.74)
PAINT_DARK = srgb(0.74, 0.74, 0.74)
PAINT_LIGHT = srgb(1.0, 1.0, 1.0)
LEAF_DEEP = srgb(0.13, 0.30, 0.12)
LEAF_DARK = srgb(0.22, 0.45, 0.17)
LEAF_LIGHT = srgb(0.52, 0.76, 0.30)
SOIL = srgb(0.32, 0.22, 0.15)
WOOD_DARK = srgb(0.42, 0.28, 0.17)
WOOD_LIGHT = srgb(0.68, 0.49, 0.31)
STONE_DARK = srgb(0.56, 0.55, 0.52)
STONE_LIGHT = srgb(0.84, 0.82, 0.77)
MOSS = srgb(0.42, 0.56, 0.28)
IRON = srgb(0.20, 0.21, 0.22)

# The fence's proportions, which the grammar's gate gap and post spacing
# assume: posts 0.1 m square and 1.02 m tall, pickets up to 0.9 m.
SECTION = 2.0
POST = 0.1
PICKET_HEIGHT = 0.9
# Between the posts either side of a gate, centre to centre (the grammar's
# lot_gate_gap); the leaf leaves a hand's gap at the hinge and the latch.
GATE_GAP = 1.12
GATE_LEAF = GATE_GAP - POST - 0.05


def _graded(low, high, z0, z1, top_light=0.12, ground_shade=0.0):
    """kit.vertical, darker still in the grass at the foot."""
    base = kit.vertical(low, high, z0, z1, top_light)

    def painter(p, n):
        c = base(p, n)
        return kit.scale(
            c, 1.0 - ground_shade * (1.0 - kit.smoothstep(0.0, 0.25, p.z))
        )

    return painter


def _picket(name, x, height, mat, width=0.085, depth=0.024):
    point = 0.07
    outline = [
        (x - 0.5 * width, 0.0),
        (x + 0.5 * width, 0.0),
        (x + 0.5 * width, height - point),
        (x, height),
        (x - 0.5 * width, height - point),
    ]
    return kit.prism(
        name,
        outline,
        depth,
        mat,
        origin=(0.0, -0.5 * depth - 0.02, 0.0),
        rounding=0.006,
    )


def _rails(length, mat, zs=(0.24, 0.66)):
    return [
        kit.box(
            f"rail{i}",
            (length, 0.035, 0.075),
            (0.0, 0.012, z),
            mat,
            rounding=0.01,
        )
        for i, z in enumerate(zs)
    ]


def _paint_pickets(obj, height):
    return kit.paint(
        obj, _graded(PAINT_DARK, PAINT_LIGHT, 0.0, height, 0.15, 0.25)
    )


def _paint_trim(obj, height):
    return kit.paint(obj, _graded(TRIM_SHADE, TRIM, 0.0, height, 0.15, 0.2))


def _section(rng: random.Random, posts: bool):
    trim = kit.material("Trim", roughness=0.7)
    paint = kit.material("Paint", roughness=0.65)
    pickets = []
    count = 9
    pitch = SECTION / count
    for i in range(count):
        x = -0.5 * SECTION + (i + 0.5) * pitch
        height = PICKET_HEIGHT - 0.04 + rng.uniform(-0.008, 0.008)
        pickets.append(_picket(f"picket{i}", x, height, paint))
    _paint_pickets(kit.join("paint", pickets), PICKET_HEIGHT)
    rails = _rails(SECTION, trim)
    if posts:
        for side in (-1.0, 1.0):
            rails += _post_parts(f"p{int(side)}", side * 0.5 * SECTION, trim)
    _paint_trim(kit.join("rails", rails), 1.0)


def _post_parts(prefix, x, mat):
    top = 1.0
    return [
        kit.box(
            f"{prefix}post",
            (POST, POST, top),
            (x, 0.0, 0.5 * top),
            mat,
            rounding=0.012,
        ),
        kit.box(
            f"{prefix}cap",
            (POST + 0.04, POST + 0.04, 0.035),
            (x, 0.0, top + 0.0175),
            mat,
            rounding=0.008,
        ),
        kit.cylinder(
            f"{prefix}tip",
            0.5 * (POST + 0.01) * math.sqrt(2.0),
            0.06,
            (x, 0.0, top + 0.065),
            mat,
            sides=4,
            top_radius=0.0,
            rotation=(0.0, 0.0, math.radians(45.0)),
            rounding=0.0,
        ),
    ]


def fence_section(rng: random.Random):
    """Nine pickets on two rails, its pickets the paint node."""
    _section(rng, posts=False)
    return kit.finish("lot_fence", separate=("paint",)), 1800


def fence_post(_rng: random.Random):
    """A square post with a capped pyramid top; the post is the paint node."""
    trim = kit.material("Trim", roughness=0.7)
    paint = kit.material("Paint", roughness=0.65)
    parts = _post_parts("", 0.0, trim)
    post, rest = parts[0], parts[1:]
    post.data.materials[0] = paint
    post.name = "paint"
    _paint_pickets(post, 1.0)
    _paint_trim(kit.join("cap", rest), 1.1)
    return kit.finish("lot_fence_post", separate=("paint",)), 400


def fence_site(rng: random.Random):
    """The fence the themes scatter: a section between two posts."""
    _section(rng, posts=True)
    return kit.finish("fence", separate=("paint",)), 2400


def gate(_rng: random.Random):
    """A picket leaf, arched over its middle, on a Z brace, closed between
    the posts of a gap GATE_GAP wide."""
    trim = kit.material("Trim", roughness=0.7)
    paint = kit.material("Paint", roughness=0.65)
    iron = kit.material("Iron", roughness=0.5)
    count = 6
    pitch = GATE_LEAF / count
    pickets = []
    for i in range(count):
        x = -0.5 * GATE_LEAF + (i + 0.5) * pitch
        arch = math.cos(math.pi * x / GATE_LEAF)
        pickets.append(
            _picket(f"picket{i}", x, 0.8 + 0.12 * arch, paint, width=0.08)
        )
    _paint_pickets(kit.join("paint", pickets), PICKET_HEIGHT)
    frame = _rails(GATE_LEAF - 0.02, trim, zs=(0.2, 0.62))
    rise = 0.62 - 0.2
    run = GATE_LEAF - 0.14
    frame.append(
        kit.box(
            "brace",
            (math.hypot(run, rise), 0.03, 0.065),
            (0.0, 0.012, 0.41),
            trim,
            rotation=(0.0, -math.atan2(rise, run), 0.0),
            rounding=0.008,
        )
    )
    _paint_trim(kit.join("frame", frame), 0.9)
    hardware = []
    for z in (0.2, 0.62):
        hardware.append(
            kit.box(
                f"hinge{z}",
                (0.16, 0.012, 0.03),
                (-0.5 * GATE_LEAF + 0.08, -0.04, z),
                iron,
                rounding=0.0,
            )
        )
    hardware.append(
        kit.box(
            "latch",
            (0.05, 0.03, 0.08),
            (0.5 * GATE_LEAF - 0.04, -0.045, 0.6),
            iron,
            rounding=0.004,
        )
    )
    kit.paint(kit.join("hardware", hardware), kit.flat(IRON))
    return kit.finish("lot_gate", separate=("paint",)), 1800


def _leafy(name, core, lumps, rng, voxel, target_tris, seed, smooth=2):
    """`core` and leafy lumps scattered over its surface, fused into one
    canopy: a clipped hedge or topiary reads as lumps of foliage, not a
    rounded box."""
    leaf = core.data.materials[0]
    parts = [core]
    for i, (center, radius) in enumerate(lumps):
        parts.append(
            kit.blob(
                f"{name}{i}",
                center,
                (radius, radius, radius * 0.85),
                leaf,
                seed=seed + i,
                bumps=0.35,
                frequency=2.0,
                subdivisions=2,
            )
        )
    obj = kit.fuse(name, parts, voxel, smooth=smooth, target_tris=target_tris)
    kit.ground(obj)
    return obj


def _foliage_painter(z1):
    """Lighter toward the clipped top, deep in the creases between lumps
    (where the coarse noise dips), dappled like leaves by the fine noise."""

    def painter(p, n):
        crease = noise.noise(p * 5.0)
        dapple = noise.noise(p * 16.0)
        return kit.mix(
            kit.mix(LEAF_DEEP, LEAF_DARK, kit.smoothstep(0.0, 0.35, p.z)),
            LEAF_LIGHT,
            0.1
            + 0.38 * kit.smoothstep(0.1, z1, p.z)
            + 0.26 * max(n.z, 0.0)
            + 0.16 * crease
            + 0.16 * dapple,
        )

    return painter


def _hedge(rng: random.Random, name: str):
    leaf = kit.material("Leaf", roughness=0.85)
    length, depth, height = SECTION, 0.66, 0.95
    core = kit.box(
        "core",
        (length - 0.06, depth - 0.12, height - 0.08),
        (0.0, 0.0, 0.5 * (height - 0.08)),
        leaf,
        rounding=0.12,
    )
    lumps = []
    for _ in range(80):
        face = rng.random()
        x = rng.uniform(-0.5 * length + 0.1, 0.5 * length - 0.1)
        if face < 0.36:
            lumps.append(
                (
                    (x, rng.uniform(-0.22, 0.22), height - 0.13),
                    rng.uniform(0.1, 0.15),
                )
            )
        else:
            side = -1.0 if face < 0.68 else 1.0
            lumps.append(
                (
                    (
                        x,
                        side * (0.5 * depth - 0.09),
                        rng.uniform(0.15, height - 0.17),
                    ),
                    rng.uniform(0.09, 0.14),
                )
            )
    obj = _leafy("hedge_body", core, lumps, rng, 0.035, 3200, seed=3)
    kit.paint(obj, _foliage_painter(height))
    return kit.finish(name), 3400


def hedge_section(rng: random.Random):
    """A clipped hedge 0.95 m tall and 0.66 m deep."""
    return _hedge(rng, "lot_hedge")


def hedge_site(rng: random.Random):
    return _hedge(rng, "hedge")


def shrub(rng: random.Random):
    """A clipped ball of box on a short trunk, for a front yard's corners."""
    leaf = kit.material("Leaf", roughness=0.85)
    wood = kit.material("Wood", roughness=0.8)
    core = kit.blob(
        "core",
        (0.0, 0.0, 0.56),
        (0.4, 0.4, 0.38),
        leaf,
        seed=1,
        bumps=0.05,
        subdivisions=3,
    )
    lumps = []
    for i in range(22):
        a = 2.0 * math.pi * i / 22 + rng.uniform(-0.2, 0.2)
        up = rng.uniform(-0.6, 0.95)
        r = math.sqrt(max(1.0 - up * up, 0.0))
        lumps.append(
            (
                (
                    0.36 * r * math.cos(a),
                    0.36 * r * math.sin(a),
                    0.56 + 0.34 * up,
                ),
                rng.uniform(0.1, 0.14),
            )
        )
    ball = _leafy("ball", core, lumps, rng, 0.03, 2000, seed=11)
    kit.paint(ball, _foliage_painter(0.95))
    trunk = kit.cylinder(
        "trunk",
        0.05,
        0.3,
        (0.0, 0.0, 0.15),
        wood,
        sides=8,
        top_radius=0.04,
        rounding=0.0,
    )
    kit.paint(trunk, kit.vertical(WOOD_DARK, WOOD_LIGHT, 0.0, 0.3))
    mulch = kit.blob(
        "mulch",
        (0.0, 0.0, 0.0),
        (0.26, 0.26, 0.04),
        wood,
        seed=4,
        bumps=0.15,
        subdivisions=2,
        floor=0.0,
    )
    kit.paint(
        mulch,
        lambda p, n: kit.mix(SOIL, WOOD_DARK, 0.3 + 0.3 * noise.noise(p * 9.0)),
    )
    return kit.finish("lot_shrub"), 2600


def stone(_rng: random.Random):
    """A flat stepping stone 0.5 m across, the garden path's unit."""
    rock = kit.material("Stone", roughness=0.9)
    slab = kit.blob(
        "slab",
        (0.0, 0.0, 0.0),
        (0.27, 0.21, 0.05),
        rock,
        seed=5,
        bumps=0.16,
        frequency=1.6,
        subdivisions=3,
        floor=0.0,
    )
    kit.paint(slab, kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, 0.0, 0.05, 0.15))
    return kit.finish("lot_stone"), 1400


BED_COLORS = {
    "warm": (
        srgb(0.92, 0.24, 0.28),
        srgb(0.99, 0.60, 0.70),
        srgb(0.99, 0.82, 0.24),
        srgb(1.0, 0.97, 0.90),
    ),
    "cool": (
        srgb(0.50, 0.44, 0.92),
        srgb(0.72, 0.56, 0.95),
        srgb(0.98, 0.97, 0.94),
        srgb(0.98, 0.80, 0.30),
    ),
}


def _flower_bed(colors_name: str):
    palette = BED_COLORS[colors_name]

    def builder(rng: random.Random):
        """A 2 m by 0.6 m bed edged in stone: soil, leafy mounds and blooms."""
        rock = kit.material("Stone", roughness=0.9)
        leaf = kit.material("Leaf", roughness=0.8)
        bloom = kit.material("Bloom", roughness=0.6)
        length, depth = SECTION, 0.6
        edge = []
        stones = 13
        for i in range(stones):
            x = -0.5 * length + (i + 0.5) * length / stones
            for side in (-1.0, 1.0):
                edge.append(
                    kit.box(
                        f"edge{i}_{int(side)}",
                        (
                            length / stones - 0.015,
                            0.09,
                            0.1 + rng.uniform(-0.01, 0.01),
                        ),
                        (x, side * (0.5 * depth - 0.045), 0.05),
                        rock,
                        rotation=(0.0, 0.0, rng.uniform(-0.05, 0.05)),
                        rounding=0.02,
                    )
                )
        for side in (-1.0, 1.0):
            edge.append(
                kit.box(
                    f"end{int(side)}",
                    (0.09, depth - 0.18, 0.1),
                    (side * (0.5 * length - 0.045), 0.0, 0.05),
                    rock,
                    rounding=0.02,
                )
            )
        kit.paint(
            kit.join("edge", edge),
            kit.mossy(STONE_DARK, STONE_LIGHT, MOSS, 0.0, 0.1, 0.25),
        )
        soil = kit.box(
            "soil",
            (length - 0.16, depth - 0.16, 0.08),
            (0.0, 0.0, 0.04),
            rock,
            rounding=0.0,
        )
        kit.paint(soil, kit.flat(SOIL))
        greens = []
        for i in range(9):
            x = -0.8 + i * 0.2 + rng.uniform(-0.04, 0.04)
            greens.append(
                kit.blob(
                    f"green{i}",
                    (x, rng.uniform(-0.05, 0.05), 0.14),
                    (0.15, 0.16, 0.17),
                    leaf,
                    seed=20 + i,
                    bumps=0.3,
                    subdivisions=2,
                    floor=0.07,
                )
            )
        kit.paint(
            kit.join("greens", greens),
            lambda p, n: kit.mix(
                LEAF_DARK,
                LEAF_LIGHT,
                0.15
                + 0.6 * kit.smoothstep(0.05, 0.3, p.z)
                + 0.15 * noise.noise(p * 7.0),
            ),
        )
        heads = []
        tones = []
        for i in range(40):
            x = rng.uniform(-0.86, 0.86)
            y = rng.uniform(-0.17, 0.17)
            z = rng.uniform(0.26, 0.34)
            tone = rng.choices(range(4), weights=(4, 3, 2, 1))[0]
            heads.append(
                kit.blob(
                    f"bloom{i}",
                    (x, y, z),
                    (0.06, 0.06, 0.045),
                    bloom,
                    seed=60 + i,
                    bumps=0.15,
                    subdivisions=1,
                )
            )
            tones.append((Vector((x, y, z)), palette[tone]))

        def bloom_color(p, n):
            near = min(tones, key=lambda t: (t[0] - p).length_squared)[1]
            return kit.scale(near, 0.85 + 0.25 * max(n.z, 0.0))

        kit.paint(kit.join("blooms", heads), bloom_color)
        return kit.finish(f"lot_flower_bed_{colors_name}"), 7000

    return builder


def mailbox(_rng: random.Random):
    """A rounded mailbox on a wooden post by the gate; its box is the paint
    node, its flag red."""
    wood = kit.material("Wood", roughness=0.8)
    paint = kit.material("Paint", roughness=0.5)
    flag_mat = kit.material("Flag", roughness=0.6)
    post = kit.box(
        "post", (0.09, 0.09, 1.02), (0.0, 0.0, 0.51), wood, rounding=0.012
    )
    arm = kit.box(
        "arm", (0.14, 0.34, 0.05), (0.0, -0.08, 1.0), wood, rounding=0.01
    )
    kit.paint(
        kit.join("wood", [post, arm]),
        kit.vertical(WOOD_DARK, WOOD_LIGHT, 0.0, 1.0, 0.15),
    )
    body = kit.box(
        "body", (0.22, 0.46, 0.16), (0.0, -0.1, 1.1), paint, rounding=0.02
    )
    roof = kit.cylinder(
        "roof",
        0.11,
        0.46,
        (0.0, -0.1, 1.18),
        paint,
        sides=16,
        rotation=(math.radians(90.0), 0.0, 0.0),
        rounding=0.01,
    )
    door = kit.box(
        "door", (0.2, 0.02, 0.2), (0.0, -0.335, 1.13), paint, rounding=0.01
    )
    kit.paint(
        kit.join("paint", [body, roof, door]),
        _graded(PAINT_DARK, PAINT_LIGHT, 1.02, 1.3, 0.2),
    )
    flag = [
        kit.box(
            "staff",
            (0.015, 0.02, 0.2),
            (0.12, -0.02, 1.18),
            flag_mat,
            rounding=0.0,
        ),
        kit.box(
            "flag",
            (0.015, 0.1, 0.07),
            (0.12, -0.06, 1.25),
            flag_mat,
            rounding=0.0,
        ),
    ]
    kit.paint(kit.join("flag", flag), kit.flat(srgb(0.86, 0.18, 0.16)))
    return kit.finish("lot_mailbox", separate=("paint",)), 1600


def bins(_rng: random.Random):
    """Two wheelie bins side by side, green and blue, lids shut, wheels
    toward the wall (+Y)."""
    plastic = kit.material("Plastic", roughness=0.55)
    rubber = kit.material("Rubber", roughness=0.9)
    colors = (
        (srgb(0.20, 0.42, 0.24), srgb(0.36, 0.62, 0.38)),
        (srgb(0.22, 0.34, 0.56), srgb(0.40, 0.55, 0.78)),
    )
    for x, (dark, light) in zip((-0.33, 0.33), colors, strict=True):
        body = kit.cylinder(
            f"body{x}",
            0.37,
            0.92,
            (x, 0.0, 0.5),
            plastic,
            sides=4,
            top_radius=0.41,
            rotation=(0.0, 0.0, math.radians(45.0)),
            rounding=0.03,
        )
        lid = kit.box(
            f"lid{x}",
            (0.6, 0.66, 0.05),
            (x, -0.01, 0.985),
            plastic,
            rounding=0.02,
        )
        handle = kit.cylinder(
            f"handle{x}",
            0.02,
            0.44,
            (x, 0.32, 0.93),
            plastic,
            sides=8,
            rotation=(0.0, math.radians(90.0), 0.0),
            rounding=0.0,
        )
        kit.paint(
            kit.join(f"bin{x}", [body, lid, handle]),
            _graded(dark, light, 0.0, 1.0, 0.15, 0.2),
        )
        wheels = [
            kit.cylinder(
                f"wheel{x}{s}",
                0.09,
                0.05,
                (x + s * 0.24, 0.25, 0.09),
                rubber,
                sides=12,
                rotation=(0.0, math.radians(90.0), 0.0),
                rounding=0.01,
            )
            for s in (-1.0, 1.0)
        ]
        kit.paint(kit.join(f"wheels{x}", wheels), kit.flat(IRON))
    return kit.finish("lot_bins"), 2400


BUILDERS: dict[str, kit.Builder] = {
    "lot_fence": fence_section,
    "lot_fence_post": fence_post,
    "lot_gate": gate,
    "lot_hedge": hedge_section,
    "lot_shrub": shrub,
    "lot_stone": stone,
    "lot_flower_bed_warm": _flower_bed("warm"),
    "lot_flower_bed_cool": _flower_bed("cool"),
    "lot_mailbox": mailbox,
    "lot_bins": bins,
    "fence": fence_site,
    "hedge": hedge_site,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
