"""SpeedTree-like trees of the stylized kit (kit.py's conventions): a grown
branch skeleton carrying hundreds of two-sided, alpha-cut leaf cluster cards.

The skeleton follows Weber & Penn, "Creation and Rendering of Realistic
Trees" (SIGGRAPH 1995): each level's children sit along their parent in
phyllotaxis (or whorls), at a down angle from it, their length set by the
crown's shape envelope; segments bend randomly and toward the light (or
droop). Card normals are bent toward the crown's ellipsoid, so the canopy
shades as one soft volume while its silhouette stays leafy.

  blender -b --factory-startup --python trees.py -- [names] [--preview]
"""

from __future__ import annotations

import math
import random
import sys
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import bpy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import kit  # noqa: E402
from kit import srgb  # noqa: E402
from mathutils import Quaternion, Vector  # noqa: E402
from nature import BARK_DARK, BARK_LIGHT  # noqa: E402

UP = Vector((0.0, 0.0, 1.0))
GOLDEN_ANGLE = math.radians(137.5)

# Leaf cards keep their hue in their material's base color, which the engine
# overrides per site (planet_actor.cpp's leaf tints, whose first entry these
# match), and only shading in their vertex colors: a cool dark inside the
# crown to a warm white on its sunlit outside, so any tint keeps the shift.
LEAF_TINT = srgb(0.70, 0.92, 0.38)
NEEDLE_TINT = srgb(0.42, 0.74, 0.50)
SHADE_DEEP = (0.10, 0.115, 0.13)
SHADE_SUN = (1.0, 1.0, 0.86)


def _bark():
    # Bark and leaves share their wind's main bend, so crowns sway with
    # their trunks.
    return kit.material("Bark", 0.9, engine="materials/foliage_bark")


# --- skeleton --------------------------------------------------------------


@dataclass(frozen=True)
class Level:
    """How one level's branches grow out of their parents."""

    children: int
    # Where the first child sits along the parent, as a fraction of its length.
    start: float
    # Degrees between a child and its parent at the attachment.
    down_angle: tuple[float, float]
    # Length relative to the parent's, before the shape envelope.
    length: float
    # Base radius relative to the parent's radius at the attachment.
    radius: float
    segments: int
    # Random bend per segment, in radians.
    curve: float
    # Pull toward +Z per segment; negative droops.
    tropism: float
    # Groups the children into this many rings, as a conifer's whorls; 0
    # spreads them in phyllotaxis.
    whorls: int = 0
    tip_radius: float = 0.1


@dataclass
class Branch:
    points: list[Vector]
    radii: list[float]
    depth: int
    length: float

    def at(self, t: float) -> tuple[Vector, Vector, float]:
        """The point, direction and radius at a fraction t of the length."""
        f = min(max(t, 0.0), 1.0) * (len(self.points) - 1)
        i = min(int(f), len(self.points) - 2)
        s = f - i
        a, b = self.points[i], self.points[i + 1]
        return (
            a.lerp(b, s),
            (b - a).normalized(),
            self.radii[i] + (self.radii[i + 1] - self.radii[i]) * s,
        )


def _perpendicular(d: Vector) -> Vector:
    helper = (
        Vector((1.0, 0.0, 0.0)) if abs(d.x) < 0.9 else Vector((0.0, 1.0, 0.0))
    )
    return d.cross(helper).normalized()


def _random_unit(rng: random.Random) -> Vector:
    return Vector(
        (rng.gauss(0, 1), rng.gauss(0, 1), rng.gauss(0, 1))
    ).normalized()


@dataclass(frozen=True)
class Skeleton:
    trunk_length: float
    trunk_radius: float
    trunk: Level
    levels: tuple[Level, ...]
    # The length factor of a trunk child at fraction r in [0, 1] of the
    # crown's span: the crown's silhouette.
    shape: Callable[[float], float]
    flare: float = 0.6

    def grow(self, rng: random.Random) -> list[Branch]:
        branches: list[Branch] = []
        self._grow(
            rng,
            Vector((0.0, 0.0, 0.0)),
            UP,
            self.trunk_length,
            self.trunk_radius,
            0,
            branches,
        )
        return branches

    def _level(self, depth: int) -> Level:
        return self.trunk if depth == 0 else self.levels[depth - 1]

    def _grow(
        self,
        rng: random.Random,
        start: Vector,
        direction: Vector,
        length: float,
        radius: float,
        depth: int,
        out: list[Branch],
    ) -> None:
        level = self._level(depth)
        points, radii = [start], []
        d = direction
        step = length / level.segments
        for i in range(level.segments):
            if i > 0:
                d = (
                    d + _random_unit(rng) * level.curve + UP * level.tropism
                ).normalized()
            points.append(points[-1] + d * step)
        for i in range(level.segments + 1):
            t = i / level.segments
            r = radius * (1.0 + (level.tip_radius - 1.0) * t)
            if depth == 0:
                r *= 1.0 + self.flare * (1.0 - kit.smoothstep(0.0, 0.12, t))
            radii.append(r)
        branch = Branch(points, radii, depth, length)
        out.append(branch)
        if depth >= len(self.levels):
            return
        child = self.levels[depth]
        for t, phi in self._attachments(rng, child):
            p, dp, rp = branch.at(t)
            side = _perpendicular(dp)
            side = (
                side * math.cos(phi) + dp.cross(side) * math.sin(phi)
            ).normalized()
            down = math.radians(rng.uniform(*child.down_angle))
            dc = (dp * math.cos(down) + side * math.sin(down)).normalized()
            if depth == 0:
                scale = self.shape((t - child.start) / (1.0 - child.start))
            else:
                scale = 1.0 - 0.6 * t
            self._grow(
                rng,
                p,
                dc,
                length * child.length * scale * rng.uniform(0.85, 1.15),
                rp * child.radius,
                depth + 1,
                out,
            )

    @staticmethod
    def _attachments(
        rng: random.Random, level: Level
    ) -> list[tuple[float, float]]:
        span = 1.0 - level.start
        if level.whorls:
            per = level.children // level.whorls
            offset = rng.uniform(0.0, 2.0 * math.pi)
            return [
                (
                    level.start
                    + span * (w + rng.uniform(0.3, 0.7)) / level.whorls,
                    offset
                    + w * 0.9
                    + 2.0 * math.pi * (k + rng.uniform(-0.15, 0.15)) / per,
                )
                for w in range(level.whorls)
                for k in range(per)
            ]
        phi = rng.uniform(0.0, 2.0 * math.pi)
        out = []
        for k in range(level.children):
            out.append(
                (
                    level.start
                    + span * (k + rng.uniform(0.2, 0.8)) / level.children,
                    phi + k * GOLDEN_ANGLE + rng.uniform(-0.3, 0.3),
                )
            )
        return out


def wood(name: str, branches: list[Branch], mat, min_radius: float = 0.012):
    """The branches as tubes, those thinner than min_radius dropped, since the
    leaf cards hide them."""
    sides = {0: 10, 1: 6}
    tubes = [
        kit.tube(
            f"{name}{i}", b.points, b.radii, mat, sides=sides.get(b.depth, 4)
        )
        for i, b in enumerate(branches)
        if b.radii[0] >= min_radius
    ]
    obj = kit.ground(kit.join(name, tubes))
    lo, hi = kit.bounds(obj)
    return kit.paint(
        obj, kit.vertical(BARK_DARK, BARK_LIGHT, 0.0, (hi.z - lo.z) * 0.5)
    )


# --- leaf textures ---------------------------------------------------------


def _grid(width: int, height: int) -> tuple[np.ndarray, np.ndarray]:
    """Card coordinates of the pixel centers: x across in [-w/h/2, w/h/2],
    y along in [0, 1] from the bottom row, the attachment."""
    ys, xs = np.mgrid[0:height, 0:width].astype(np.float32) + 0.5
    return (xs - width * 0.5) / height, ys / height


def _finish_texture(color: np.ndarray, alpha: np.ndarray) -> np.ndarray:
    # Bleeding the mean leaf color under the transparent texels keeps dark
    # fringes out of the mips the cutout samples at a distance.
    covered = alpha > 0.5
    mean = (
        color[covered].mean(axis=0) if covered.any() else np.ones(3, np.float32)
    )
    color = np.where(alpha[..., None] > 0.02, color, mean)
    return np.concatenate([np.clip(color, 0.0, 1.0), alpha[..., None]], axis=-1)


def broadleaf_texture(
    rng: random.Random, size: int = 512, count: int = 30
) -> np.ndarray:
    """A fan of rounded, pointed leaves growing from the card's bottom center:
    near-white sRGB values for the vertex colors to tint, lighter toward the
    tips, with a midrib, darker rims, and shadows cast onto the leaves below."""
    x, y = _grid(size, size)
    color = np.zeros((size, size, 3), np.float32)
    alpha = np.zeros((size, size), np.float32)
    pixel = 1.0 / size
    leaves = []
    for _ in range(count):
        reach = rng.uniform(0.05, 0.62)
        spread = rng.uniform(-1.0, 1.0) * (0.5 + 1.1 * reach)
        base = np.array(
            [
                math.sin(spread) * reach * 0.62,
                0.03 + math.cos(spread) * reach * 0.85,
            ]
        )
        angle = spread * 1.15 + rng.uniform(-0.3, 0.3)
        length = rng.uniform(0.27, 0.37) * (1.0 - 0.2 * reach)
        leaves.append(
            (
                reach,
                base,
                angle,
                length,
                rng.uniform(-0.06, 0.06),
                rng.random() < 0.25,
            )
        )
    # Inner leaves first, so the outer ones overlap and shade them.
    for _reach, base, angle, length, tone, yellow in sorted(
        leaves, key=lambda leaf: leaf[0]
    ):
        along_dir = np.array([math.sin(angle), math.cos(angle)])
        dx, dy = x - base[0], y - base[1]
        along = dx * along_dir[0] + dy * along_dir[1]
        across = dx * along_dir[1] - dy * along_dir[0]
        t = along / length
        inside = (t > 0.0) & (t < 1.0)
        half = (
            0.23
            * length
            * np.where(
                inside, np.sin(np.pi * np.clip(t, 0.0, 1.0) ** 0.75), 0.0
            )
        )
        edge = (half - np.abs(across)) / pixel
        cover = np.clip(edge, 0.0, 1.0) * inside
        # The shadow: the same leaf, grown and shifted down the card.
        shadow = np.clip(
            (half * 1.25 - np.abs(across + 0.012)) / (6.0 * pixel), 0.0, 1.0
        )
        shadow *= ((along + 0.02) / length > 0.0) & (
            (along + 0.02) / length < 1.05
        )
        color *= (1.0 - 0.35 * shadow * alpha)[..., None]
        shade = (
            0.84
            + 0.16 * np.clip(t, 0.0, 1.0)
            + tone
            - 0.10 * np.exp(-((across / (0.05 * length)) ** 2)) * (t < 0.92)
            - 0.12 * (1.0 - np.clip(edge / 4.0, 0.0, 1.0))
        )
        tint = np.array(
            [1.04, 1.02, 0.86] if yellow else [1.0, 1.0, 1.0], np.float32
        )
        leaf = shade[..., None] * tint
        color = color * (1.0 - cover[..., None]) + leaf * cover[..., None]
        alpha = np.maximum(alpha, cover)
    return _finish_texture(color, alpha)


def frond_texture(
    rng: random.Random, width: int = 256, height: int = 512
) -> np.ndarray:
    """A conifer spray along the card's center: a stem from the bottom with
    paired needles slanting toward the tip, shorter toward it."""
    x, y = _grid(width, height)
    color = np.zeros((height, width, 3), np.float32)
    alpha = np.zeros((height, width), np.float32)
    pixel = 1.0 / height
    half_width = width / height * 0.5

    def stroke(
        a: np.ndarray, b: np.ndarray, radius: float, shade: float
    ) -> None:
        nonlocal color, alpha
        ab = b - a
        t = np.clip(
            ((x - a[0]) * ab[0] + (y - a[1]) * ab[1]) / ab.dot(ab), 0.0, 1.0
        )
        d = np.hypot(x - a[0] - t * ab[0], y - a[1] - t * ab[1])
        r = radius * (1.0 - 0.6 * t)
        cover = np.clip((r - d) / pixel + 0.5, 0.0, 1.0)
        value = (shade + 0.18 * t)[..., None]
        color = color * (1.0 - cover[..., None]) + value * cover[..., None]
        alpha = np.maximum(alpha, cover)

    for s in np.linspace(0.03, 0.93, 46):
        reach = half_width * 0.92 * (1.0 - s) ** 0.45
        for side in (-1.0, 1.0):
            slant = math.radians(rng.uniform(48.0, 62.0))
            length = reach / math.sin(slant) * rng.uniform(0.85, 1.0)
            a = np.array([0.0, s])
            b = a + length * np.array([side * math.sin(slant), math.cos(slant)])
            stroke(a, b, 0.0075, rng.uniform(0.78, 0.86))
    stroke(np.array([0.0, 0.0]), np.array([0.0, 0.97]), 0.009, 0.6)
    return _finish_texture(color, alpha)


# --- leaf cards ------------------------------------------------------------


@dataclass(frozen=True)
class Foliage:
    """Where a tree's leaf cards go, how they face, and how they shade."""

    # Branches of this depth and deeper carry cards.
    depth: int
    # Cards per meter of carrying branch, and at least one at every tip.
    density: float
    # Card height in meters; the width follows the texture's aspect.
    size: tuple[float, float]
    # How far a card leans off its branch at random, and toward +Z.
    spread: float
    lift: float
    # How horizontal the cards lie: 0 random, 1 facing up.
    flat: float
    # Cards alternate this many degrees to either side of their branch, as a
    # conifer's sprays.
    fan: float = 0.0
    # How far the shading normals bend from the card's toward the crown's.
    normal_bend: float = 0.75
    # Where along a branch cards start.
    start: float = 0.25
    # How far down its card a card's attachment sits.
    attach_depth: float = 0.15
    # How much smaller cards get toward a branch's tip.
    taper: float = 0.0


@dataclass
class Card:
    corners: list[Vector]  # bottom left, bottom right, top right, top left
    normal: Vector


def _cards(
    rng: random.Random, branches: list[Branch], foliage: Foliage, aspect: float
) -> list[Card]:
    cards = []
    for branch in branches:
        if branch.depth < foliage.depth:
            continue
        count = max(
            1, round(branch.length * (1.0 - foliage.start) * foliage.density)
        )
        spots = sorted(
            rng.uniform(foliage.start, 1.0) for _ in range(count - 1)
        ) + [1.0]
        for t in spots:
            p, d, _r = branch.at(t)
            # A conifer's sprays pair up to either side of their branch.
            yaws = (
                (-foliage.fan, foliage.fan)
                if foliage.fan and t < 1.0
                else (0.0,)
            )
            for yaw in yaws:
                u = (
                    d + _random_unit(rng) * foliage.spread + UP * foliage.lift
                ).normalized()
                u.rotate(Quaternion(UP, math.radians(yaw)))
                hint = (
                    _random_unit(rng) * (1.0 - foliage.flat) + UP * foliage.flat
                ).normalized()
                side = u.cross(hint)
                if side.length < 1e-3:
                    side = _perpendicular(u)
                side.normalize()
                n = side.cross(u)
                h = rng.uniform(*foliage.size) * (1.0 - foliage.taper * t)
                w = h * aspect
                foot = p - u * h * foliage.attach_depth
                cards.append(
                    Card(
                        [
                            foot - side * w * 0.5,
                            foot + side * w * 0.5,
                            foot + side * w * 0.5 + u * h,
                            foot - side * w * 0.5 + u * h,
                        ],
                        n,
                    )
                )
    return cards


def _crown(cards: list[Card]) -> tuple[Vector, Vector]:
    """The center and semi-axes of the cards' bounding ellipsoid."""
    pts = [c for card in cards for c in card.corners]
    lo = Vector(
        (min(p.x for p in pts), min(p.y for p in pts), min(p.z for p in pts))
    )
    hi = Vector(
        (max(p.x for p in pts), max(p.y for p in pts), max(p.z for p in pts))
    )
    return (lo + hi) * 0.5, (hi - lo) * 0.5


def card_mesh(name: str, cards: list[Card], mat, bend: float):
    """Both faces of every card, sharing shading normals bent toward the
    crown's ellipsoid normal, so either face lights as the canopy's surface.
    Two faces rather than a double-sided material, since the engine culls
    back faces in every pass but the shadows'."""
    center, axes = _crown(cards)
    verts, faces, uvs, normals = [], [], [], []
    corner_uv = [(0.0, 0.0), (1.0, 0.0), (1.0, 1.0), (0.0, 1.0)]
    for card in cards:
        shading = []
        for c in card.corners:
            g = Vector(
                (
                    (c.x - center.x) / axes.x**2,
                    (c.y - center.y) / axes.y**2,
                    (c.z - center.z) / axes.z**2,
                )
            ).normalized()
            n = card.normal if card.normal.dot(g) >= 0.0 else -card.normal
            shading.append((n * (1.0 - bend) + g * bend).normalized())
        # The faces sit a few millimeters apart: coincident, a ray tracer
        # (the preview) may hit the far one and shade it from behind.
        for front in (True, False):
            base = len(verts)
            offset = card.normal * (0.0015 if front else -0.0015)
            verts.extend(c + offset for c in card.corners)
            normals.extend(shading)
            uvs.extend(corner_uv)
            quad = (base, base + 1, base + 2, base + 3)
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
    return obj, center, axes


def canopy_painter(center: Vector, axes: Vector) -> kit.Painter:
    """Deep inside and under the crown, sunlit on its top and outside, with
    patches of brightness so cards do not repeat."""

    def painter(p: Vector, n: Vector) -> kit.Rgb:
        q = Vector(
            (
                (p.x - center.x) / axes.x,
                (p.y - center.y) / axes.y,
                (p.z - center.z) / axes.z,
            )
        )
        outside = kit.smoothstep(0.35, 1.0, q.length)
        height = kit.smoothstep(-1.0, 1.0, q.z)
        sky = max(n.z, 0.0)
        patch = 0.12 * kit.noise.noise(p * 0.6)
        return kit.mix(
            SHADE_DEEP,
            SHADE_SUN,
            0.2 + 0.35 * height + 0.3 * outside + 0.2 * sky + patch,
        )

    return painter


def leaves(
    name: str,
    rng: random.Random,
    branches: list[Branch],
    foliage: Foliage,
    texture: np.ndarray,
    tint: kit.Rgb,
):
    """The "leaves" node: every card on branches, which finish keeps a node
    of its own, so the engine finds it by name to tint it."""
    height, width, _ = texture.shape
    mat = kit.masked_material(
        "Leaves",
        kit.image(f"{name}_leaves", texture),
        roughness=0.7,
        tint=tint,
        engine="materials/foliage_leaves",
    )
    cards = _cards(rng, branches, foliage, width / height)
    obj, center, axes = card_mesh("leaves", cards, mat, foliage.normal_bend)
    kit.paint(obj, canopy_painter(center, axes))
    return obj, center, axes


# --- trees -----------------------------------------------------------------


def _spherical(r: float) -> float:
    return 0.35 + 0.65 * math.sin(math.pi * (0.2 + 0.8 * r))


def _conical(r: float) -> float:
    return 0.12 + 0.88 * (1.0 - r) ** 0.9


ROUND = Skeleton(
    trunk_length=6.4,
    trunk_radius=0.30,
    trunk=Level(
        0,
        0.0,
        (0.0, 0.0),
        1.0,
        1.0,
        segments=8,
        curve=0.06,
        tropism=0.02,
        tip_radius=0.3,
    ),
    levels=(
        Level(
            9,
            0.38,
            (42.0, 62.0),
            0.55,
            0.5,
            segments=5,
            curve=0.14,
            tropism=0.07,
        ),
        Level(
            8, 0.2, (35.0, 55.0), 0.45, 0.5, segments=3, curve=0.2, tropism=0.05
        ),
    ),
    shape=_spherical,
)

SAPLING = Skeleton(
    trunk_length=3.2,
    trunk_radius=0.10,
    trunk=Level(
        0,
        0.0,
        (0.0, 0.0),
        1.0,
        1.0,
        segments=6,
        curve=0.1,
        tropism=0.02,
        tip_radius=0.3,
    ),
    levels=(
        Level(
            7,
            0.42,
            (40.0, 60.0),
            0.5,
            0.55,
            segments=4,
            curve=0.16,
            tropism=0.07,
        ),
        Level(
            6, 0.2, (35.0, 55.0), 0.45, 0.5, segments=3, curve=0.2, tropism=0.05
        ),
    ),
    shape=_spherical,
    flare=0.4,
)

PINE = Skeleton(
    trunk_length=8.8,
    trunk_radius=0.24,
    trunk=Level(
        0,
        0.0,
        (0.0, 0.0),
        1.0,
        1.0,
        segments=10,
        curve=0.02,
        tropism=0.0,
        tip_radius=0.05,
    ),
    levels=(
        Level(
            65,
            0.14,
            (72.0, 92.0),
            0.34,
            0.32,
            segments=4,
            curve=0.08,
            tropism=-0.04,
            whorls=13,
        ),
    ),
    shape=_conical,
)


def tree_round(rng: random.Random):
    branches = ROUND.grow(rng)
    wood("wood", branches, _bark())
    # The main branches' outer halves carry cards too, filling the crown's
    # core between the twigs' clusters.
    foliage = Foliage(
        depth=1,
        density=5.0,
        size=(1.5, 2.0),
        spread=0.7,
        lift=0.35,
        flat=0.3,
        start=0.4,
    )
    leaves(
        "tree_round", rng, branches, foliage, broadleaf_texture(rng), LEAF_TINT
    )
    return kit.finish("tree_round", separate=("leaves",)), 6000


def tree_sapling(rng: random.Random):
    branches = SAPLING.grow(rng)
    wood("wood", branches, _bark(), min_radius=0.006)
    foliage = Foliage(
        depth=1,
        density=7.0,
        size=(0.8, 1.05),
        spread=0.7,
        lift=0.35,
        flat=0.3,
        start=0.35,
    )
    leaves(
        "tree_sapling",
        rng,
        branches,
        foliage,
        broadleaf_texture(rng),
        LEAF_TINT,
    )
    return kit.finish("tree_sapling", separate=("leaves",)), 3000


def tree_pine(rng: random.Random):
    branches = PINE.grow(rng)
    wood("wood", branches, _bark())
    # The whorls' branches carry paired sprays from their base to their tip,
    # which hides them; the trunk's tip carries the leader's upright ones.
    foliage = Foliage(
        depth=1,
        density=4.0,
        size=(1.4, 1.8),
        spread=0.35,
        lift=0.1,
        flat=0.4,
        fan=38.0,
        normal_bend=0.7,
        start=0.0,
        attach_depth=0.1,
        taper=0.35,
    )
    obj, center, axes = leaves(
        "tree_pine",
        rng,
        branches,
        foliage,
        frond_texture(rng),
        NEEDLE_TINT,
    )
    top, _d, _r = branches[0].at(1.0)
    leader = Foliage(
        depth=0,
        density=0.0,
        size=(1.1, 1.4),
        spread=0.5,
        lift=1.5,
        flat=0.0,
        start=1.0,
        attach_depth=0.6,
    )
    tip = [Branch([top - UP * 0.4, top], [0.02, 0.0], 0, 0.4) for _ in range(6)]
    tip_obj, _c, _a = card_mesh(
        "leader", _cards(rng, tip, leader, 0.5), obj.data.materials[0], 0.6
    )
    kit.paint(tip_obj, canopy_painter(center, axes))
    kit.join("leaves", [obj, tip_obj])
    return kit.finish("tree_pine", separate=("leaves",)), 9000


BUILDERS: dict[str, kit.Builder] = {
    "tree_round": tree_round,
    "tree_pine": tree_pine,
    "tree_sapling": tree_sapling,
}

if __name__ == "__main__":
    kit.build(BUILDERS)
