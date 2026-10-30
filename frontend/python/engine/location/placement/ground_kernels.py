"""A leaf's ground, cell by cell, as VernonDSL CPU kernels over many leaves at
once:

- `relief_heights`: rolling hills and swells, flattened toward water and
  roads;
- `vegetated`: clearings and lush pockets in the grass weight;
- `painted`: sandy banks, water, earth trails and paved roads over the
  weights.

The noise is keyed to the cube face (`noise.face_meters`), so leaves and bakes
meet seamlessly. The kernels have no 64-bit integers, so the noise lattice is
hashed on the host (`noise.lattice_values`) and read from tables.

Each step rounds as the numpy it replaced did, float32 where the weights were
float32, so bakes keep their tiles bit for bit.
"""

from __future__ import annotations

from collections.abc import Sequence
from typing import Annotated

import numpy as np
import vernon_dsl as vd

from engine.location.placement.field_kernels import WORKGROUP, groups, session
from engine.location.placement.noise import lattice_values, mix64

# Relief: rolling hills (320 m lattice, 12 m from crest to hollow, grades of
# a few percent) and swells (60 m, 2 m), around the level water lies at, 0.
# Each noise is a coarse octave and a fine one breaking its outlines.
_HILL_COARSE_M = 320.0
_HILL_FINE_M = 110.0
_HILL_HEIGHT_M = 12.0
_SWELL_COARSE_M = 60.0
_SWELL_FINE_M = 21.0
_SWELL_HEIGHT_M = 2.0
# The relief fades to the water's level toward a shore over this span, so
# water lies level in its valley.
SHORE_FLAT_NEAR_M = 2.0
SHORE_FLAT_FAR_M = 40.0
# Swells flatten toward roads, which keep the hills' long grades.
ROAD_FLAT_NEAR_M = 0.5
ROAD_FLAT_FAR_M = 6.0
# Land stands at least this far above the water's surface, off its shores.
_PLAIN_M = 0.3
_PLAIN_SOFT_M = 1.0

# Meters between the lattice points of the grass weight's octaves: clearings
# where the lawn thins to bare ground, and lush pockets where the grass weight
# is full and wildflowers grow (PlanetActor reads both from the weight).
_CLEARING_COARSE_M = 18.0
_CLEARING_FINE_M = 6.0
_LUSH_COARSE_M = 22.0
_LUSH_FINE_M = 7.0
# Noise values over which clearings open and pockets turn lush; about a tenth
# of green ground each.
_CLEARING_FROM = 0.34
_CLEARING_TO = 0.24
_LUSH_FROM = 0.66
_LUSH_TO = 0.76
# The share of a clearing's grass weight that turns to dirt at its heart.
_CLEARING_DEPTH = 0.4
# Grass weights over which the noise takes hold, so it shapes green ground
# and leaves paved, sandy and wet cells alone.
_GREEN_FROM = 128.0
_GREEN_TO = 180.0

# Meters over which a road or shore edge turns from one layer to the other,
# about one cell, so edges are smooth without blurring.
EDGE_SOFTNESS_M = 0.7
# Sand on the banks of water, from the shore to this far, at this share.
_SHORE_SAND_M = 1.8
_SHORE_SAND_SHARE = 0.65

# Value noises per query, each reading the lattice table of its row: the
# coarse and fine octave of two noises.
_NOISES = 4
_RELIEF_SCALES_M = (
    _HILL_COARSE_M,
    _HILL_FINE_M,
    _SWELL_COARSE_M,
    _SWELL_FINE_M,
)
_GRASS_SCALES_M = (
    _CLEARING_COARSE_M,
    _CLEARING_FINE_M,
    _LUSH_COARSE_M,
    _LUSH_FINE_M,
)
_RELIEF_SALT = 0x68696C6C
_GRASS_SALT = 0x6C61776E


@vd.func
def _ease(t: vd.f64) -> vd.f64:
    return t * t * (3.0 - 2.0 * t)


@vd.func
def _step(edge0: vd.f64, edge1: vd.f64, x: vd.f64) -> vd.f64:
    return _ease(vd.clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0))


@vd.func
def _step32(edge0: vd.f32, edge1: vd.f32, x: vd.f32) -> vd.f32:
    t = vd.clamp((x - edge0) / (edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


@vd.func
def _value(
    table: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    lattice: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    row: vd.i32,
    x: vd.f64,
    y: vd.f64,
) -> vd.f64:
    """Value noise in [0, 1] with lattice points one unit apart."""
    fx = vd.floor(x)
    fy = vd.floor(y)
    sx = _ease(x - fx)
    sy = _ease(y - fy)
    span_y = lattice[row, 3]
    at = (
        lattice[row, 0]
        + (vd.i32(fx) - lattice[row, 1]) * span_y
        + (vd.i32(fy) - lattice[row, 2])
    )
    a = table[at]
    b = table[at + span_y]
    c = table[at + 1]
    d = table[at + span_y + 1]
    bottom = a + sx * (b - a)
    top = c + sx * (d - c)
    return bottom + sy * (top - bottom)


@vd.func
def _octaves(
    table: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    lattice: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    row: vd.i32,
    x: vd.f64,
    y: vd.f64,
    coarse: vd.f64,
    fine: vd.f64,
) -> vd.f64:
    """A coarse octave and a fine one breaking its outlines, in [0, 1]."""
    return 0.7 * _value(table, lattice, row, x / coarse, y / coarse) + (
        0.3 * _value(table, lattice, row + 1, x / fine, y / fine)
    )


@vd.func
def _rint(v: vd.f32) -> vd.i32:
    """`v` rounded half to even, as numpy's rint."""
    f = vd.floor(v)
    d = v - f
    r = f
    if d > 0.5:
        r = f + 1.0
    elif d == 0.5:
        if f - 2.0 * vd.floor(0.5 * f) == 1.0:
            r = f + 1.0
    return vd.i32(r)


@vd.func
def _layer(
    weights: vd.TensorView[vd.u32, (vd.dyn, 2), vd.read],
    i: vd.u32,
    layer: vd.u32,
) -> vd.f32:
    """Cell `i`'s weight of `layer`, from its bytes packed as `_packed`
    lays them."""
    word = weights[i, layer // 4]
    place = layer % 4
    scale = vd.u32(1)
    if place == 1:
        scale = vd.u32(256)
    elif place == 2:
        scale = vd.u32(65536)
    elif place == 3:
        scale = vd.u32(16777216)
    return vd.f32((word // scale) % 256)


@vd.func
def _byte(r: vd.i32) -> vd.u32:
    out = r
    if r < 0:
        out = 0
    elif r > 255:
        out = 255
    return vd.u32(out)


@vd.func
def _scaled(w: vd.f32, scale: vd.f32) -> vd.i32:
    return _rint(vd.max(w, 0.0) * scale)


@vd.func
def _store(
    out: vd.TensorView[vd.u32, (vd.dyn, 2), vd.write],
    i: vd.u32,
    w0: vd.f32,
    w1: vd.f32,
    w2: vd.f32,
    w3: vd.f32,
    w4: vd.f32,
) -> None:
    """Cell `i`'s weights scaled to sum to 255, rounded, the rounding's
    remainder on the largest."""
    total = (
        vd.max(w0, 0.0)
        + vd.max(w1, 0.0)
        + vd.max(w2, 0.0)
        + vd.max(w3, 0.0)
        + vd.max(w4, 0.0)
    )
    if total <= 1.0e-6:
        total = 1.0
    scale = 255.0 / total
    r0 = _scaled(w0, scale)
    r1 = _scaled(w1, scale)
    r2 = _scaled(w2, scale)
    r3 = _scaled(w3, scale)
    r4 = _scaled(w4, scale)
    delta = 255 - (r0 + r1 + r2 + r3 + r4)
    top = 0
    best = r0
    if r1 > best:
        top = 1
        best = r1
    if r2 > best:
        top = 2
        best = r2
    if r3 > best:
        top = 3
        best = r3
    if r4 > best:
        top = 4
    if top == 0:
        r0 = r0 + delta
    elif top == 1:
        r1 = r1 + delta
    elif top == 2:
        r2 = r2 + delta
    elif top == 3:
        r3 = r3 + delta
    else:
        r4 = r4 + delta
    out[i, 0] = _byte(r0) + 256 * (
        _byte(r1) + 256 * (_byte(r2) + 256 * _byte(r3))
    )
    out[i, 1] = _byte(r4)


@vd.func
def _coverage(signed: vd.f64) -> vd.f32:
    """The share of a cell a signed distance field's inside covers."""
    return vd.f32(1.0 - _step(-EDGE_SOFTNESS_M, EDGE_SOFTNESS_M, signed))


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _relief(
    xs: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    ys: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    water: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    road: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    query: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    table: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    lattice: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    out: vd.TensorView[vd.f32, (vd.dyn,), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        x = xs[i]
        y = ys[i]
        w = water[i]
        row = query[i] * _NOISES
        hill = _octaves(table, lattice, row, x, y, _HILL_COARSE_M, _HILL_FINE_M)
        swell = _octaves(
            table, lattice, row + 2, x, y, _SWELL_COARSE_M, _SWELL_FINE_M
        )
        shore = _step(SHORE_FLAT_NEAR_M, SHORE_FLAT_FAR_M, w)
        swells = (_SWELL_HEIGHT_M * (swell - 0.5)) * _step(
            ROAD_FLAT_NEAR_M, ROAD_FLAT_FAR_M, road[i]
        )
        height = (_HILL_HEIGHT_M * (hill - 0.5) + swells) * shore
        # No land lies below the water's surface: the hills' hollows are
        # plains just above it. In a hollow below a river 40 m off, bridge
        # ramps ran on 100 m down into it, lifting the junctions they reached
        # onto banks. The floor is the same everywhere off the shore, so it
        # does not depend on the water distance, which reads infinite past
        # the field's reach. The max is softened over a meter, the softening
        # fading at the shore, which stays level with the water.
        plain = _PLAIN_M * _step(0.0, SHORE_FLAT_NEAR_M, w)
        soft = _PLAIN_SOFT_M * shore
        gap = height - plain
        out[i] = vd.f32(
            0.5 * (height + plain + vd.sqrt(gap * gap + soft * soft))
        )


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _vegetation(
    weights: vd.TensorView[vd.u32, (vd.dyn, 2), vd.read],
    xs: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    ys: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    query: vd.TensorView[vd.i32, (vd.dyn,), vd.read],
    table: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    lattice: vd.TensorView[vd.i32, (vd.dyn, 4), vd.read],
    out: vd.TensorView[vd.u32, (vd.dyn, 2), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        x = xs[i]
        y = ys[i]
        row = query[i] * _NOISES
        grass = _layer(weights, i, 2)
        green = vd.f64(_step32(_GREEN_FROM, _GREEN_TO, grass))
        clearing = green * _step(
            _CLEARING_FROM,
            _CLEARING_TO,
            _octaves(
                table, lattice, row, x, y, _CLEARING_COARSE_M, _CLEARING_FINE_M
            ),
        )
        lush = green * _step(
            _LUSH_FROM,
            _LUSH_TO,
            _octaves(
                table, lattice, row + 2, x, y, _LUSH_COARSE_M, _LUSH_FINE_M
            ),
        )
        # Grass gives a share of its weight to dirt in clearings, the other
        # layers give way to grass in lush pockets. Each step rounds to f32.
        moved = vd.f64(grass * vd.f32(_CLEARING_DEPTH)) * clearing
        keep = 1.0 - lush
        dirt = vd.f32(
            vd.f64(vd.f32(vd.f64(_layer(weights, i, 0)) + moved)) * keep
        )
        pavement = vd.f32(vd.f64(_layer(weights, i, 1)) * keep)
        sand = vd.f32(vd.f64(_layer(weights, i, 3)) * keep)
        wet = vd.f32(vd.f64(_layer(weights, i, 4)) * keep)
        rest = 255.0 - (((dirt + pavement) + sand) + wet)
        _store(out, i, dirt, pavement, vd.f32(rest), sand, wet)


@vd.kernel(workgroup_size=(WORKGROUP, 1, 1))
def _paint(
    weights: vd.TensorView[vd.u32, (vd.dyn, 2), vd.read],
    water: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    road: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    trail: vd.TensorView[vd.f64, (vd.dyn,), vd.read],
    out: vd.TensorView[vd.u32, (vd.dyn, 2), vd.write],
    count: vd.u32,
    gid: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("global_invocation_id")],
) -> None:
    i = gid[0]
    if i < count:
        dirt = _layer(weights, i, 0)
        pavement = _layer(weights, i, 1)
        grass = _layer(weights, i, 2)
        sand = _layer(weights, i, 3)
        wet = _layer(weights, i, 4)
        w = water[i]
        bank = vd.f64(0.0)
        # Infinite water distances read past the field's reach paint no bank.
        if w - w == 0.0 and w > -EDGE_SOFTNESS_M:
            bank = _SHORE_SAND_SHARE * (1.0 - _step(0.0, _SHORE_SAND_M, w))
        # Sand, water, trails then roads, each blended over all layers.
        share = vd.f32(bank)
        keep = 1.0 - share
        dirt = dirt * keep
        pavement = pavement * keep
        grass = grass * keep
        sand = sand * keep + 255.0 * share
        wet = wet * keep
        share = _coverage(w)
        keep = 1.0 - share
        dirt = dirt * keep
        pavement = pavement * keep
        grass = grass * keep
        sand = sand * keep
        wet = wet * keep + 255.0 * share
        share = _coverage(trail[i])
        keep = 1.0 - share
        dirt = dirt * keep + 255.0 * share
        pavement = pavement * keep
        grass = grass * keep
        sand = sand * keep
        wet = wet * keep
        share = _coverage(road[i])
        keep = 1.0 - share
        dirt = dirt * keep
        pavement = pavement * keep + 255.0 * share
        grass = grass * keep
        sand = sand * keep
        wet = wet * keep
        _store(out, i, dirt, pavement, grass, sand, wet)


def relief_heights(
    queries: Sequence[
        tuple[np.ndarray, np.ndarray, int, np.ndarray, np.ndarray]
    ],
) -> list[np.ndarray]:
    """Heights in meters (float32) at each query's points (`x`, `y`) in
    meters on cube face `fid`, from the water's and the roads' distances
    there: `(x, y, fid, water, road)`."""
    counts = [q[0].shape[0] for q in queries]
    n = sum(counts)
    if n == 0:
        return [np.zeros(0, np.float32) for _ in queries]
    xs, ys, query, table, lattice = _noise_inputs(
        [(x, y, fid) for x, y, fid, _, _ in queries],
        _RELIEF_SALT,
        _RELIEF_SCALES_M,
    )
    with session():
        put = vd.storage.from_numpy
        out = vd.storage.zeros(dtype=vd.f32, shape=(n,))
        _relief(
            put(xs),
            put(ys),
            put(_joined([q[3] for q in queries])),
            put(_joined([q[4] for q in queries])),
            put(query),
            put(table),
            put(lattice),
            out,
            np.uint32(n),
            grid=groups(n),
        )
        heights = out.to_numpy()
    return _split(heights, counts)


def vegetated(
    queries: Sequence[tuple[np.ndarray, np.ndarray, np.ndarray, int]],
) -> list[np.ndarray]:
    """Each query's layer weights (uint8, layers x cells) with clearings and
    lush pockets in their grass at points (`x`, `y`) in meters on cube face
    `fid`: `(weights, x, y, fid)`."""
    counts = [q[0].shape[1] for q in queries]
    n = sum(counts)
    if n == 0:
        return [np.zeros((5, 0), np.uint8) for _ in queries]
    xs, ys, query, table, lattice = _noise_inputs(
        [(x, y, fid) for _, x, y, fid in queries],
        _GRASS_SALT,
        _GRASS_SCALES_M,
    )
    weights = _packed([q[0] for q in queries])
    with session():
        put = vd.storage.from_numpy
        out = vd.storage.zeros(dtype=vd.u32, shape=weights.shape)
        _vegetation(
            put(weights),
            put(xs),
            put(ys),
            put(query),
            put(table),
            put(lattice),
            out,
            np.uint32(n),
            grid=groups(n),
        )
        found = out.to_numpy()
    return _unpacked(found, counts)


def painted(
    queries: Sequence[
        tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray | None]
    ],
) -> list[np.ndarray]:
    """Each query's layer weights (uint8, layers x cells) with sandy banks,
    water, earth trails and paved roads painted over them from their signed
    distances, roads last so a bridge shows as road and a trail meeting a
    road stops at it: `(weights, water, road, trail or None)`."""
    counts = [q[0].shape[1] for q in queries]
    n = sum(counts)
    if n == 0:
        return [np.zeros((5, 0), np.uint8) for _ in queries]
    weights = _packed([q[0] for q in queries])
    trails = [
        np.full(count, np.inf) if q[3] is None else q[3]
        for q, count in zip(queries, counts, strict=True)
    ]
    with session():
        put = vd.storage.from_numpy
        out = vd.storage.zeros(dtype=vd.u32, shape=weights.shape)
        _paint(
            put(weights),
            put(_joined([q[1] for q in queries])),
            put(_joined([q[2] for q in queries])),
            put(_joined(trails)),
            out,
            np.uint32(n),
            grid=groups(n),
        )
        found = out.to_numpy()
    return _unpacked(found, counts)


def warm() -> None:
    """Compiles the kernels now rather than at their first use."""
    one = np.zeros(1)
    weights = np.zeros((5, 1), np.uint8)
    relief_heights([(one, one, 0, one, one)])
    painted([(vegetated([(weights, one, one, 0)])[0], one, one, None)])


def _noise_inputs(
    points: list[tuple[np.ndarray, np.ndarray, int]],
    salt: int,
    scales: tuple[float, ...],
) -> tuple[np.ndarray, ...]:
    """The queries' points laid end to end, each point's query, and the
    lattice tables of the queries' noises: noise k of query q reads the
    table of row `q * _NOISES + k`, (base, x0, y0, span_y), hashed with
    the face's seed plus k at `scales[k]` meters."""
    tables, rows, base = [], [], 0
    for x, y, fid in points:
        with np.errstate(over="ignore"):
            seed = int(mix64(np.array([fid + salt], dtype=np.uint64))[0])
        for k, scale in enumerate(scales):
            if x.shape[0] == 0:
                rows.append((0, 0, 0, 1))
                continue
            # Division and floor are monotonic, so the bounds of the scaled
            # points' lattice cells are those of the bounds.
            x0, x1 = (int(np.floor(v / scale)) for v in (x.min(), x.max()))
            y0, y1 = (int(np.floor(v / scale)) for v in (y.min(), y.max()))
            span_x, span_y = x1 - x0 + 2, y1 - y0 + 2
            gx, gy = np.meshgrid(
                np.arange(x0, x0 + span_x),
                np.arange(y0, y0 + span_y),
                indexing="ij",
            )
            tables.append(lattice_values(seed + k, gx.ravel(), gy.ravel()))
            rows.append((base, x0, y0, span_y))
            base += span_x * span_y
    counts = [x.shape[0] for x, _, _ in points]
    return (
        _joined([x for x, _, _ in points]),
        _joined([y for _, y, _ in points]),
        np.repeat(np.arange(len(points), dtype=np.int32), counts),
        np.concatenate(tables),
        np.asarray(rows, np.int32),
    )


def _joined(values: list[np.ndarray]) -> np.ndarray:
    return np.concatenate(values).astype(np.float64, copy=False)


def _packed(weights: list[np.ndarray]) -> np.ndarray:
    """Layer weights (uint8, layers x cells each) laid end to end, a cell's
    bytes little-endian in two words: layers 0-3, then layer 4. A kernel
    pays for each element it writes, so cells travel packed."""
    cells = np.zeros((sum(w.shape[1] for w in weights), 8), np.uint8)
    cells[:, :5] = np.concatenate([w.T for w in weights])
    return cells.view(np.uint32)


def _unpacked(cells: np.ndarray, counts: list[int]) -> list[np.ndarray]:
    """`_packed`'s inverse."""
    layers = np.ascontiguousarray(cells.view(np.uint8)[:, :5])
    return [part.T for part in _split(layers, counts)]


def _split(values: np.ndarray, counts: list[int]) -> list[np.ndarray]:
    return np.split(values, np.cumsum(counts)[:-1])
