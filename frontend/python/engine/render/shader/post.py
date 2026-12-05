"""Post-processing: temporal antialiasing, bloom, exposure and the display
transform.

After translucency, temporal antialiasing resolves the jittered HDR scene
against its history. Fragment passes build the bloom chain from the result
and the exposure Module adapts the exposure to a luminance histogram of the
chain's first level. The display resolve then composites bloom, applies the
exposure and AgX, and dithers to 8 bits. design.md, "Post-processing",
records the algorithms and their parameters.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .screen import frame_texel, fullscreen_vertex

BLOOM_LEVELS = 6
TILE = 16
HISTOGRAM_BINS = 128
HISTOGRAM_MIN_LOG2 = -16.0
HISTOGRAM_MAX_LOG2 = 16.0
LN2 = 0.6931471805599453
# log2(100 / 12.5): EV100 of a luminance for ISO 100 and the reflected-light
# meter constant K = 12.5.
EV100_OFFSET = 3.0

# Temporal antialiasing: this frame's share of the resolved color where the
# history is valid, and how many standard deviations of the neighborhood the
# history may stray from its mean.
TEMPORAL_CURRENT_WEIGHT = 0.1
TEMPORAL_VARIANCE_GAMMA = 1.0

# Whether a downsample reads the HDR scene, which only the first level does.
KARIS = vd.specialization("karis", vd.bool)


@vd.struct
class PostConstants:
    bloom_intensity: vd.f32
    contrast: vd.f32
    saturation: vd.f32
    auto_exposure: vd.u32
    exposure_compensation: vd.f32
    fixed_ev100: vd.f32
    min_ev100: vd.f32
    max_ev100: vd.f32
    low_fraction: vd.f32
    high_fraction: vd.f32
    speed_up: vd.f32
    speed_down: vd.f32
    delta_seconds: vd.f32
    # In [0, 1]; 0 leaves the scene color unsharpened.
    sharpness: vd.f32


@vd.func
def tile_texel(
    extent: vd.Vector[vd.u32, 2], group: vd.u32, lane_x: vd.u32, lane_y: vd.u32
) -> vd.Vector[vd.u32, 2]:
    # A one-dimensional grid of TILE x TILE tiles, so the host passes one
    # group count per level.
    tiles = (extent[0] + vd.u32(TILE - 1)) // vd.u32(TILE)
    return vd.Vector(
        [
            (group % tiles) * vd.u32(TILE) + lane_x,
            (group // tiles) * vd.u32(TILE) + lane_y,
        ]
    )


@vd.func
def texel_center(
    texel: vd.Vector[vd.u32, 2], extent: vd.Vector[vd.u32, 2]
) -> vd.Vector[vd.f32, 2]:
    return (vd.Vector([vd.f32(texel[0]), vd.f32(texel[1])]) + 0.5) / vd.Vector(
        [vd.f32(extent[0]), vd.f32(extent[1])]
    )


@vd.func
def luminance(color: vd.Vector[vd.f32, 3]) -> vd.f32:
    return vd.dot(color, vd.Vector([0.2126, 0.7152, 0.0722]))


@vd.func
def tap(
    source: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    center: vd.Vector[vd.f32, 2],
    step: vd.Vector[vd.f32, 2],
    x: vd.f32,
    y: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    return xyz(
        vd.texture_sample(
            source, linear, center + step * vd.Vector([x, y]), 0.0
        )
    )


@vd.func
def karis_weight(box: vd.Vector[vd.f32, 3], weight: vd.f32) -> vd.f32:
    # Karis 2013: weighting by 1 / (1 + luma) keeps a single bright texel
    # from flickering through every level.
    return weight / (1.0 + luminance(box))


@vd.fragment
def bloom_downsample_fragment(
    source: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    # Each bloom pass draws its whole level, so the fragment's coordinate
    # over the level's extent is its texel's center.
    center = vd.fragment_coord().xy / vd.resolution()
    source_size = vd.texture_size(source)
    step = 1.0 / vd.Vector([vd.f32(source_size[0]), vd.f32(source_size[1])])
    # Jimenez 2014: 13 bilinear taps, two source texels apart, forming five
    # overlapping 2x2-texel boxes.
    a = tap(source, linear, center, step, -2.0, -2.0)
    b = tap(source, linear, center, step, 0.0, -2.0)
    c = tap(source, linear, center, step, 2.0, -2.0)
    d = tap(source, linear, center, step, -1.0, -1.0)
    e = tap(source, linear, center, step, 1.0, -1.0)
    f = tap(source, linear, center, step, -2.0, 0.0)
    g = tap(source, linear, center, step, 0.0, 0.0)
    h = tap(source, linear, center, step, 2.0, 0.0)
    i = tap(source, linear, center, step, -1.0, 1.0)
    j = tap(source, linear, center, step, 1.0, 1.0)
    k = tap(source, linear, center, step, -2.0, 2.0)
    m = tap(source, linear, center, step, 0.0, 2.0)
    n = tap(source, linear, center, step, 2.0, 2.0)
    inner = (d + e + i + j) * 0.25
    upper_left = (a + b + f + g) * 0.25
    upper_right = (b + c + g + h) * 0.25
    lower_left = (f + g + k + m) * 0.25
    lower_right = (g + h + m + n) * 0.25
    if KARIS:
        w_inner = karis_weight(inner, 0.5)
        w_upper_left = karis_weight(upper_left, 0.125)
        w_upper_right = karis_weight(upper_right, 0.125)
        w_lower_left = karis_weight(lower_left, 0.125)
        w_lower_right = karis_weight(lower_right, 0.125)
        color = (
            inner * w_inner
            + upper_left * w_upper_left
            + upper_right * w_upper_right
            + lower_left * w_lower_left
            + lower_right * w_lower_right
        ) / (
            w_inner
            + w_upper_left
            + w_upper_right
            + w_lower_left
            + w_lower_right
        )
    else:
        color = (
            inner * 0.5
            + (upper_left + upper_right + lower_left + lower_right) * 0.125
        )
    return vd.Vector([color, 1.0])


@vd.fragment
def bloom_upsample_fragment(
    coarser: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
) -> vd.Vector[vd.f32, 4]:
    center = vd.fragment_coord().xy / vd.resolution()
    step = 1.0 / vd.resolution()
    # A 3x3 tent of the coarser level one target texel wide; blending it onto
    # this level's downsample accumulates every coarser level.
    blurred = (
        (
            tap(coarser, linear, center, step, -1.0, -1.0)
            + tap(coarser, linear, center, step, 1.0, -1.0)
            + tap(coarser, linear, center, step, -1.0, 1.0)
            + tap(coarser, linear, center, step, 1.0, 1.0)
        )
        + (
            tap(coarser, linear, center, step, 0.0, -1.0)
            + tap(coarser, linear, center, step, -1.0, 0.0)
            + tap(coarser, linear, center, step, 1.0, 0.0)
            + tap(coarser, linear, center, step, 0.0, 1.0)
        )
        * 2.0
        + tap(coarser, linear, center, step, 0.0, 0.0) * 4.0
    ) * (1.0 / 16.0)
    return vd.Vector([blurred, 1.0])


@vd.func
def histogram_bin(value: vd.f32) -> vd.u32:
    log2_luminance = vd.log(vd.max(value, 1.0e-30)) / LN2
    position = (log2_luminance - HISTOGRAM_MIN_LOG2) / (
        HISTOGRAM_MAX_LOG2 - HISTOGRAM_MIN_LOG2
    )
    return vd.u32(
        vd.clamp(
            position * vd.f32(HISTOGRAM_BINS), 0.0, vd.f32(HISTOGRAM_BINS - 1)
        )
    )


@vd.func
def bin_center_log2(index: vd.u32) -> vd.f32:
    width = (HISTOGRAM_MAX_LOG2 - HISTOGRAM_MIN_LOG2) / vd.f32(HISTOGRAM_BINS)
    return HISTOGRAM_MIN_LOG2 + (vd.f32(index) + 0.5) * width


@vd.kernel(workgroup_size=(TILE, TILE, 1))
def exposure_histogram_kernel(
    post: PostConstants,
    level: vd.Texture["2d", vd.f32],  # noqa: F722
    size: vd.Vector[vd.u32, 2],
    linear: vd.Sampler,
    histogram: vd.TensorView[vd.u32, (HISTOGRAM_BINS,), vd.read_write],
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    lane: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
) -> None:
    # Each workgroup counts its tile in shared memory, then merges, so the
    # device atomics are one per bin and workgroup.
    bins = vd.workgroup_storage(vd.u32, shape=(HISTOGRAM_BINS,))
    flat = lane[1] * vd.u32(TILE) + lane[0]
    if flat < vd.u32(HISTOGRAM_BINS):
        bins[flat] = vd.u32(0)
    vd.workgroup_barrier()
    texel = tile_texel(size, group[0], lane[0], lane[1])
    if texel[0] < size[0] and texel[1] < size[1]:
        color = xyz(
            vd.texture_sample(level, linear, texel_center(texel, size), 0.0)
        )
        vd.atomic_add(bins, histogram_bin(luminance(color)), vd.u32(1))
    vd.workgroup_barrier()
    if flat < vd.u32(HISTOGRAM_BINS):
        count = bins[flat]
        if count > vd.u32(0):
            vd.atomic_add(histogram, flat, count)


@vd.func
def exposure_state(post: PostConstants, ev100: vd.f32) -> vd.Vector[vd.f32, 4]:
    # The exposure texel for an adapted `ev100`. Lagarde and de Rousiers
    # 2014: the luminance that saturates the sensor is 1.2 * 2^EV100;
    # compensation brightens by whole stops.
    scale = vd.exp((post.exposure_compensation - ev100) * LN2) / 1.2
    return vd.Vector([ev100, scale, 1.0, 0.0])


@vd.kernel(workgroup_size=(1, 1, 1))
def exposure_kernel(
    post: PostConstants,
    histogram: vd.TensorView[vd.u32, (HISTOGRAM_BINS,), vd.read],
    exposure: vd.Texture["2d", vd.rgba32_float, vd.read_write],  # noqa: F722
) -> None:
    # The one texel holds the adapted EV100, the exposure scale it gives, and
    # whether it has been adapted yet. An image rather than a tensor, because
    # the display binds it as well and only images may be shared that way.
    origin = vd.Vector([vd.i32(0), vd.i32(0)])
    state = vd.texture_load(exposure, origin)
    target = post.fixed_ev100
    if post.auto_exposure != vd.u32(0):
        total = 0.0
        for index in range(HISTOGRAM_BINS):
            total = total + vd.f32(histogram[index])
        low = total * post.low_fraction
        high = total * post.high_fraction
        below = 0.0
        kept_total = 0.0
        log2_sum = 0.0
        # The mean log2 luminance of the texels ranked between the low and
        # high fractions, so dark corners and highlights do not drive it.
        for index in range(HISTOGRAM_BINS):
            count = vd.f32(histogram[index])
            kept = vd.max(vd.min(below + count, high) - vd.max(below, low), 0.0)
            log2_sum = log2_sum + kept * bin_center_log2(vd.u32(index))
            kept_total = kept_total + kept
            below = below + count
        if kept_total > 0.0:
            target = vd.clamp(
                log2_sum / kept_total + EV100_OFFSET,
                post.min_ev100,
                post.max_ev100,
            )
        else:
            target = state[0]
    adapted = target
    if state[2] > 0.0 and post.auto_exposure != vd.u32(0):
        speed = post.speed_down
        if target > state[0]:
            speed = post.speed_up
        adapted = state[0] + (target - state[0]) * (
            1.0 - vd.exp(post.delta_seconds * speed * -1.0)
        )
    vd.texture_store(exposure, origin, exposure_state(post, adapted))


class Exposure(vd.Module):
    def forward(
        self,
        post: PostConstants,
        level: vd.Texture["2d", vd.f32],  # noqa: F722
        level_size: vd.Vector[vd.u32, 2],
        linear: vd.Sampler,
        exposure: vd.Texture["2d", vd.rgba32_float, vd.read_write],  # noqa: F722
        groups: vd.u32,
    ) -> None:
        # `level` is the bloom chain's first level before the upsamples add
        # the coarser levels into it; `groups` counts its tiles.
        histogram = vd.storage.zeros(dtype=vd.u32, shape=(HISTOGRAM_BINS,))
        exposure_histogram_kernel(
            post, level, level_size, linear, histogram, grid=(groups, 1, 1)
        )
        exposure_kernel(post, histogram, exposure, grid=(1, 1, 1))


@vd.fragment
def fixed_exposure_fragment(
    post: Annotated[PostConstants, vd.uniform()],
) -> vd.Vector[vd.f32, 4]:
    # The compatibility tier has no histogram, so its exposure is always the
    # fixed EV100 whatever `auto_exposure` asks.
    return exposure_state(post, post.fixed_ev100)


@vd.struct
class TemporalConstants:
    # Map from (NDC x, NDC y, stored depth, 1) of this frame's jittered
    # passes to camera-relative world space in meters.
    screen_to_world: vd.Matrix[vd.f32, 4, 4]
    # This frame's and the previous frame's unjittered view-projections, of
    # positions relative to their cameras.
    view_projection: vd.Matrix[vd.f32, 4, 4]
    previous_view_projection: vd.Matrix[vd.f32, 4, 4]
    # This frame's camera position less the previous frame's, in meters.
    camera_motion: vd.Vector[vd.f32, 4]


@vd.func
def ycocg(color: vd.Vector[vd.f32, 3]) -> vd.Vector[vd.f32, 3]:
    return vd.Vector(
        [
            vd.dot(color, vd.Vector([0.25, 0.5, 0.25])),
            vd.dot(color, vd.Vector([0.5, 0.0, -0.5])),
            vd.dot(color, vd.Vector([-0.25, 0.5, -0.25])),
        ]
    )


@vd.func
def rgb_from_ycocg(color: vd.Vector[vd.f32, 3]) -> vd.Vector[vd.f32, 3]:
    return vd.Vector(
        [
            color[0] + color[1] - color[2],
            color[0] + color[2],
            color[0] - color[1] - color[2],
        ]
    )


@vd.func
def neighbor_texel(
    texel: vd.Vector[vd.i32, 2],
    column: vd.i32,
    row: vd.i32,
    size: vd.Vector[vd.u32, 2],
) -> vd.Vector[vd.i32, 2]:
    # Texel (column, row) of the 3x3 neighborhood whose center is (1, 1)
    # at `texel`, clamped to the image.
    last = vd.Vector([vd.i32(size[0]), vd.i32(size[1])]) - 1
    return vd.clamp(texel + vd.Vector([column, row]) - 1, 0, last)


@vd.func
def texel_coordinate(
    texel: vd.Vector[vd.i32, 2], extent: vd.Vector[vd.f32, 2]
) -> vd.Vector[vd.f32, 2]:
    return (vd.Vector([vd.f32(texel[0]), vd.f32(texel[1])]) + 0.5) / extent


@vd.func
def screen_coordinate(clip: vd.Vector[vd.f32, 4]) -> vd.Vector[vd.f32, 2]:
    # Normalized device y = +1 is row 0 on every backend.
    return vd.Vector(
        [clip[0] / clip[3] * 0.5 + 0.5, 0.5 - clip[1] / clip[3] * 0.5]
    )


@vd.func
def reprojection(
    temporal: TemporalConstants,
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    object_motion: vd.Texture["2d", vd.f32],  # noqa: F722
    texel: vd.Vector[vd.i32, 2],
    size: vd.Vector[vd.u32, 2],
    extent: vd.Vector[vd.f32, 2],
) -> vd.Vector[vd.f32, 3]:
    # The motion of the texel's history in texture coordinates, and 1 where
    # the surface was in front of the previous camera, else 0. Karis 2014:
    # the nearest surface of the 3x3 neighborhood moves the texel, so an edge
    # follows the object in front of it.
    nearest = texel
    nearest_depth = vd.texture_load(scene_depth, texel)[0]
    for index in range(9):
        neighbor = neighbor_texel(texel, index % 3, index // 3, size)
        depth = vd.texture_load(scene_depth, neighbor)[0]
        if depth < nearest_depth:
            nearest_depth = depth
            nearest = neighbor
    coordinate = texel_coordinate(nearest, extent)
    # Normalized device y = +1 is row 0 on every backend.
    ndc = vd.Vector([coordinate[0] * 2.0 - 1.0, 1.0 - coordinate[1] * 2.0])
    point = vd.matmul(
        temporal.screen_to_world, vd.Vector([ndc, nearest_depth, 1.0])
    )
    position = xyz(point) / point[3]
    # The texel's sample lies a jitter away from its center, so the motion is
    # between the surface's unjittered positions; from the texel's center it
    # would move the history by this frame's jitter.
    current = vd.matmul(temporal.view_projection, vd.Vector([position, 1.0]))
    clip = vd.matmul(
        temporal.previous_view_projection,
        vd.Vector([position + xyz(temporal.camera_motion), 1.0]),
    )
    in_front = 1.0 if clip[3] > 0.0 else 0.0
    # The forward pass writes what moved surfaces add to the camera's motion
    # (contexts.py's SurfaceTargets.object_motion).
    moved = vd.texture_load(object_motion, nearest)
    camera = screen_coordinate(clip) - screen_coordinate(current)
    return vd.Vector([camera + vd.Vector([moved[0], moved[1]]), in_front])


@vd.func
def catmull_rom(
    history: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    coordinate: vd.Vector[vd.f32, 2],
    extent: vd.Vector[vd.f32, 2],
) -> vd.Vector[vd.f32, 4]:
    # Jimenez 2016 (Filmic SMAA): the Catmull-Rom filter in five bilinear
    # taps, dropping its four corners. Bilinear history would blur a little
    # more every frame.
    position = coordinate * extent
    center = vd.floor(position - 0.5) + 0.5
    f = position - center
    w0 = f * (f * (f * -0.5 + 1.0) - 0.5)
    w1 = f * f * (f * 1.5 - 2.5) + 1.0
    w2 = f * (f * (f * -1.5 + 2.0) + 0.5)
    w3 = f * f * (f * 0.5 - 0.5)
    w12 = w1 + w2
    middle = (center + w2 / w12) / extent
    before = (center - 1.0) / extent
    after = (center + 2.0) / extent
    top = w12[0] * w0[1]
    left = w0[0] * w12[1]
    inner = w12[0] * w12[1]
    right = w3[0] * w12[1]
    bottom = w12[0] * w3[1]
    total = (
        vd.texture_sample(
            history, linear, vd.Vector([middle[0], before[1]]), 0.0
        )
        * top
        + vd.texture_sample(
            history, linear, vd.Vector([before[0], middle[1]]), 0.0
        )
        * left
        + vd.texture_sample(history, linear, middle, 0.0) * inner
        + vd.texture_sample(
            history, linear, vd.Vector([after[0], middle[1]]), 0.0
        )
        * right
        + vd.texture_sample(
            history, linear, vd.Vector([middle[0], after[1]]), 0.0
        )
        * bottom
    )
    return total / (top + left + inner + right + bottom)


@vd.func
def clip_to_neighborhood(
    history: vd.Vector[vd.f32, 3],
    mean: vd.Vector[vd.f32, 3],
    deviation: vd.Vector[vd.f32, 3],
) -> vd.Vector[vd.f32, 3]:
    # Pedersen 2016 (INSIDE): clipping toward the box's center, rather than
    # clamping each axis, keeps the history's hue.
    offset = history - mean
    units = vd.abs(offset) / (deviation + 1.0e-5)
    largest = vd.max(units[0], vd.max(units[1], units[2]))
    clipped = history
    if largest > 1.0:
        clipped = mean + offset / largest
    return clipped


@vd.fragment
def temporal_fragment(
    temporal: Annotated[TemporalConstants, vd.uniform()],
    scene_color: vd.Texture["2d", vd.f32],  # noqa: F722
    scene_depth: vd.Texture["2d", vd.f32],  # noqa: F722
    object_motion: vd.Texture["2d", vd.f32],  # noqa: F722
    history: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    exposure: vd.Texture["2d", vd.f32],  # noqa: F722
) -> vd.Vector[vd.f32, 4]:
    pixel = vd.fragment_coord().xy
    texel = vd.Vector([vd.i32(pixel[0]), vd.i32(pixel[1])])
    size = vd.texture_size(scene_color)
    extent = vd.Vector([vd.f32(size[0]), vd.f32(size[1])])
    current = ycocg(xyz(vd.texture_load(scene_color, texel)))
    # Salvi 2016: the history may stray from the mean of the neighborhood by
    # its standard deviation per axis, a tighter box than its extremes.
    first = vd.Vector([0.0, 0.0, 0.0])
    second = vd.Vector([0.0, 0.0, 0.0])
    for index in range(9):
        neighbor = neighbor_texel(texel, index % 3, index // 3, size)
        sample = ycocg(xyz(vd.texture_load(scene_color, neighbor)))
        first = first + sample
        second = second + sample * sample
    mean = first / 9.0
    deviation = (
        vd.sqrt(vd.max(second / 9.0 - mean * mean, 0.0))
        * TEMPORAL_VARIANCE_GAMMA
    )
    motion = reprojection(
        temporal, scene_depth, object_motion, texel, size, extent
    )
    previous = texel_coordinate(texel, extent) + motion.xy
    sampled = catmull_rom(history, linear, previous, extent)
    # The history is zero, which no resolve writes, until the first resolve
    # after it is created or resized.
    inside = (
        previous[0] >= 0.0
        and previous[0] <= 1.0
        and previous[1] >= 0.0
        and previous[1] <= 1.0
    )
    history_weight = 0.0
    if inside and motion[2] > 0.0 and sampled[3] > 0.5:
        history_weight = 1.0 - TEMPORAL_CURRENT_WEIGHT
    clipped = clip_to_neighborhood(
        ycocg(vd.max(xyz(sampled), 0.0)), mean, deviation
    )
    # Karis 2014: weighting each by the inverse of its exposed luminance
    # blends as if tone mapped, so a bright sample does not flicker through.
    scale = vd.texture_load(exposure, vd.Vector([vd.i32(0), vd.i32(0)]))[1]
    current_weight = (1.0 - history_weight) / (1.0 + current[0] * scale)
    history_weight = history_weight / (1.0 + clipped[0] * scale)
    resolved = (current * current_weight + clipped * history_weight) / (
        current_weight + history_weight
    )
    return vd.Vector([rgb_from_ycocg(resolved), 1.0])


@vd.fragment
def copy_fragment(
    source: vd.Texture["2d", vd.f32],  # noqa: F722
) -> vd.Vector[vd.f32, 4]:
    pixel = vd.fragment_coord().xy
    return vd.texture_load(
        source, vd.Vector([vd.i32(pixel[0]), vd.i32(pixel[1])])
    )


@vd.func
def agx(
    color: vd.Vector[vd.f32, 3], contrast: vd.f32, saturation: vd.f32
) -> vd.Vector[vd.f32, 3]:
    # Sobotka's AgX base with Wrensch's 2023 fit of its contrast curve: the
    # inset matrix, a log2 encoding over [-12.47, 4.03] EV around middle grey,
    # the sigmoid, the look, then the outset matrix. The result is already
    # encoded for an sRGB display.
    inset = vd.Vector(
        [
            vd.dot(
                color,
                vd.Vector(
                    [0.842479062253094, 0.0784335999999992, 0.0792237451477643]
                ),
            ),
            vd.dot(
                color,
                vd.Vector(
                    [0.0423282422610123, 0.878468636469772, 0.0791661274605434]
                ),
            ),
            vd.dot(
                color,
                vd.Vector([0.0423756549057051, 0.0784336, 0.879142973793104]),
            ),
        ]
    )
    min_ev = -12.47393
    max_ev = 4.026069
    x = vd.Vector(
        [
            vd.clamp(vd.log(vd.max(inset[0], 1.0e-10)) / LN2, min_ev, max_ev),
            vd.clamp(vd.log(vd.max(inset[1], 1.0e-10)) / LN2, min_ev, max_ev),
            vd.clamp(vd.log(vd.max(inset[2], 1.0e-10)) / LN2, min_ev, max_ev),
        ]
    )
    x = (x - min_ev) / (max_ev - min_ev)
    x2 = x * x
    x4 = x2 * x2
    curve = (
        x4 * x2 * 15.5
        - x4 * x * 40.14
        + x4 * 31.96
        - x2 * x * 6.868
        + x2 * 0.4298
        + x * 0.1191
        - 0.00232
    )
    # Wrensch's ASC CDL look with unit slope and no offset; the fit dips
    # below 0 at its toe, where the power is undefined.
    graded = vd.Vector(
        [
            vd.pow(vd.max(curve[0], 0.0), contrast),
            vd.pow(vd.max(curve[1], 0.0), contrast),
            vd.pow(vd.max(curve[2], 0.0), contrast),
        ]
    )
    luma = vd.dot(graded, vd.Vector([0.2126, 0.7152, 0.0722]))
    curve = luma + (graded - luma) * saturation
    return vd.Vector(
        [
            vd.dot(
                curve,
                vd.Vector(
                    [1.19687900512017, -0.0980208811401368, -0.0990297440797205]
                ),
            ),
            vd.dot(
                curve,
                vd.Vector(
                    [-0.0528968517574562, 1.15190312990417, -0.0989611768448433]
                ),
            ),
            vd.dot(
                curve,
                vd.Vector(
                    [-0.0529716355144438, -0.0980434501171241, 1.15107367264116]
                ),
            ),
        ]
    )


@vd.func
def interleaved_gradient_noise(pixel: vd.Vector[vd.f32, 2]) -> vd.f32:
    # Jimenez 2014: uniform in [0, 1) and decorrelated between neighbors.
    inner = 0.06711056 * pixel[0] + 0.00583715 * pixel[1]
    outer = 52.9829189 * (inner - vd.floor(inner))
    return outer - vd.floor(outer)


@vd.func
def compressed_luminance(color: vd.Vector[vd.f32, 3], scale: vd.f32) -> vd.f32:
    exposed = luminance(color) * scale
    return exposed / (1.0 + exposed)


@vd.func
def sharpening(
    scene_color: vd.Texture["2d", vd.f32],  # noqa: F722
    texel: vd.Vector[vd.i32, 2],
    size: vd.Vector[vd.u32, 2],
    scale: vd.f32,
    sharpness: vd.f32,
) -> vd.Vector[vd.f32, 3]:
    # AMD FidelityFX CAS (Lottes 2019) on the cross around the texel: the
    # negative lobe shrinks where the cross's luminance nears 0 or 1, so
    # edges that are already contrasted do not ring. It reads the luminance
    # exposed and compressed into [0, 1), as CAS expects, and sharpens the
    # linear HDR color by the same weights, so the hue stays.
    zero = vd.i32(0)
    one = vd.i32(1)
    two = vd.i32(2)
    center = xyz(vd.texture_load(scene_color, texel))
    up = xyz(
        vd.texture_load(scene_color, neighbor_texel(texel, one, zero, size))
    )
    left = xyz(
        vd.texture_load(scene_color, neighbor_texel(texel, zero, one, size))
    )
    right = xyz(
        vd.texture_load(scene_color, neighbor_texel(texel, two, one, size))
    )
    down = xyz(
        vd.texture_load(scene_color, neighbor_texel(texel, one, two, size))
    )
    lc = compressed_luminance(center, scale)
    lu = compressed_luminance(up, scale)
    ll = compressed_luminance(left, scale)
    lr = compressed_luminance(right, scale)
    ld = compressed_luminance(down, scale)
    low = vd.min(lc, vd.min(vd.min(lu, ll), vd.min(lr, ld)))
    high = vd.max(lc, vd.max(vd.max(lu, ll), vd.max(lr, ld)))
    amplitude = vd.sqrt(
        vd.clamp(vd.min(low, 1.0 - high) / vd.max(high, 1.0e-6), 0.0, 1.0)
    )
    # Sharpness 1 is CAS's strongest lobe, -1/5; its weakest, -1/8, is 0.625.
    weight = amplitude * sharpness * -0.2
    sharpened = (center + (up + left + right + down) * weight) / (
        1.0 + 4.0 * weight
    )
    return vd.max(sharpened, 0.0) - center


@vd.fragment
def display_fragment(
    post: Annotated[PostConstants, vd.uniform()],
    scene_color: vd.Texture["2d", vd.f32],  # noqa: F722
    bloom: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    exposure: vd.Texture["2d", vd.f32],  # noqa: F722
) -> vd.Vector[vd.f32, 4]:
    pixel = vd.fragment_coord().xy
    coordinate = pixel / vd.resolution()
    hdr = xyz(vd.texture_sample(scene_color, linear, coordinate, 0.0))
    scale = vd.texture_load(exposure, vd.Vector([vd.i32(0), vd.i32(0)]))[1]
    if post.sharpness > 0.0:
        size = vd.texture_size(scene_color)
        texel = frame_texel(vd.fragment_coord(), vd.resolution(), size)
        # What sharpening adds at the texel, so a display of another extent
        # than the frame keeps its filtered sample.
        hdr = hdr + sharpening(scene_color, texel, size, scale, post.sharpness)
    # The first level holds the sum of all levels, so their mean keeps a
    # uniform image unchanged.
    blurred = xyz(vd.texture_sample(bloom, linear, coordinate, 0.0)) * (
        1.0 / vd.f32(BLOOM_LEVELS)
    )
    exposed = (hdr + (blurred - hdr) * post.bloom_intensity) * scale
    # Half an 8-bit step of noise breaks the bands quantization would draw in
    # smooth gradients such as the sky.
    dither = (interleaved_gradient_noise(pixel) - 0.5) / 255.0
    return vd.Vector(
        [agx(exposed, post.contrast, post.saturation) + dither, 1.0]
    )


display_asset = vd.program_asset(
    id="pipelines/post/display",
    program=vd.pipeline(
        fullscreen_vertex,
        display_fragment,
        targets=vd.target_formats(colors={0: vd.rgba8_unorm}),
    ),
    variants=({},),
)
BLOOM_TARGETS = vd.target_formats(colors={0: vd.rgba16_float})
temporal_asset = vd.program_asset(
    id="pipelines/post/temporal",
    program=vd.pipeline(
        fullscreen_vertex, temporal_fragment, targets=BLOOM_TARGETS
    ),
    variants=({},),
)
copy_asset = vd.program_asset(
    id="pipelines/post/copy",
    program=vd.pipeline(
        fullscreen_vertex, copy_fragment, targets=BLOOM_TARGETS
    ),
    variants=({},),
)
# Adds the upsampled coarser levels onto a level's own downsample.
BLOOM_ADD = vd.graphics_state(
    color_blends={
        0: vd.ColorBlendState(
            enabled=True,
            source_color=vd.BlendFactor.ONE,
            destination_color=vd.BlendFactor.ONE,
            source_alpha=vd.BlendFactor.ZERO,
            destination_alpha=vd.BlendFactor.ONE,
        ),
    },
)

bloom_downsample_asset = vd.program_asset(
    id="pipelines/post/bloom_downsample",
    program=vd.pipeline(
        fullscreen_vertex, bloom_downsample_fragment, targets=BLOOM_TARGETS
    ),
    variants=({KARIS: True}, {KARIS: False}),
)
bloom_upsample_asset = vd.program_asset(
    id="pipelines/post/bloom_upsample",
    program=vd.pipeline(
        fullscreen_vertex,
        bloom_upsample_fragment,
        state=BLOOM_ADD,
        targets=BLOOM_TARGETS,
    ),
    variants=({},),
)
exposure_asset = vd.program_asset(
    id="pipelines/high/post/exposure", program=Exposure()
)
fixed_exposure_asset = vd.program_asset(
    id="pipelines/compatibility/post/exposure",
    program=vd.pipeline(
        fullscreen_vertex,
        fixed_exposure_fragment,
        targets=vd.target_formats(colors={0: vd.rgba32_float}),
    ),
    variants=({},),
)
