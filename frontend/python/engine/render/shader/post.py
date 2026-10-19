"""Post-processing: bloom, exposure and the display transform.

The post Module runs after translucency. It builds the bloom chain from the
HDR scene and adapts the exposure to a luminance histogram of the chain's
first level. The display resolve then composites bloom, applies the exposure
and AgX, and dithers to 8 bits. design.md, "Post-processing", records the
algorithms and their parameters.
"""

from __future__ import annotations

from typing import Annotated

import vernon_dsl as vd

from .common import xyz
from .screen import fullscreen_vertex

BLOOM_LEVELS = 6
TILE = 16
HISTOGRAM_BINS = 128
HISTOGRAM_MIN_LOG2 = -16.0
HISTOGRAM_MAX_LOG2 = 16.0
LN2 = 0.6931471805599453
# log2(100 / 12.5): EV100 of a luminance for ISO 100 and the reflected-light
# meter constant K = 12.5.
EV100_OFFSET = 3.0

# The extent divisor 2^(level + 1) of the bloom level a kernel writes.
SCALE = vd.specialization("scale", vd.u32)
BLOOM_VARIANTS = tuple(
    {SCALE: 2 ** (level + 1)} for level in range(BLOOM_LEVELS)
)


@vd.struct
class PostConstants:
    extent: vd.Vector[vd.u32, 2]
    bloom_intensity: vd.f32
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


@vd.func
def level_extent(post: PostConstants, scale: vd.u32) -> vd.Vector[vd.u32, 2]:
    # The host sizes the bloom images by the same rule. Rounding up equals
    # halving level by level and never reaches zero.
    bias = scale - vd.u32(1)
    return vd.Vector(
        [(post.extent[0] + bias) // scale, (post.extent[1] + bias) // scale]
    )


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
def store_texel(
    target: vd.Texture["2d", vd.rgba16_float, vd.write],  # noqa: F722
    texel: vd.Vector[vd.u32, 2],
    color: vd.Vector[vd.f32, 3],
) -> None:
    vd.texture_store(
        target,
        vd.Vector([vd.i32(texel[0]), vd.i32(texel[1])]),
        vd.Vector([color, 1.0]),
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


@vd.kernel(workgroup_size=(TILE, TILE, 1))
def bloom_downsample_kernel(
    post: PostConstants,
    source: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    target: vd.Texture["2d", vd.rgba16_float, vd.write],  # noqa: F722
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    lane: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
) -> None:
    size = level_extent(post, SCALE)
    texel = tile_texel(size, group[0], lane[0], lane[1])
    if texel[0] < size[0] and texel[1] < size[1]:
        if SCALE == 2:
            source_size = post.extent
        else:
            source_size = level_extent(post, SCALE // 2)
        center = texel_center(texel, size)
        step = 1.0 / vd.Vector([vd.f32(source_size[0]), vd.f32(source_size[1])])
        # Jimenez 2014: 13 bilinear taps, two source texels apart, forming
        # five overlapping 2x2-texel boxes.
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
        if SCALE == 2:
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
        store_texel(target, texel, color)


@vd.kernel(workgroup_size=(TILE, TILE, 1))
def bloom_upsample_kernel(
    post: PostConstants,
    coarser: vd.Texture["2d", vd.f32],  # noqa: F722
    linear: vd.Sampler,
    target: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
    group: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("workgroup_id")],
    lane: Annotated[vd.Tensor[vd.u32, (3,)], vd.builtin("local_invocation_id")],
) -> None:
    size = level_extent(post, SCALE)
    texel = tile_texel(size, group[0], lane[0], lane[1])
    if texel[0] < size[0] and texel[1] < size[1]:
        center = texel_center(texel, size)
        step = 1.0 / vd.Vector([vd.f32(size[0]), vd.f32(size[1])])
        # A 3x3 tent of the coarser level one target texel wide; adding it
        # to this level's downsample accumulates every coarser level.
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
        coordinate = vd.Vector([vd.i32(texel[0]), vd.i32(texel[1])])
        current = vd.texture_load(target, coordinate)
        vd.texture_store(
            target,
            coordinate,
            vd.Vector(
                [
                    current[0] + blurred[0],
                    current[1] + blurred[1],
                    current[2] + blurred[2],
                    1.0,
                ]
            ),
        )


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
    size = level_extent(post, vd.u32(2))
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
    # Lagarde and de Rousiers 2014: the luminance that saturates the sensor
    # is 1.2 * 2^EV100; compensation brightens by whole stops.
    scale = vd.exp((post.exposure_compensation - adapted) * LN2) / 1.2
    vd.texture_store(exposure, origin, vd.Vector([adapted, scale, 1.0, 0.0]))


class PostProcess(vd.Module):
    def forward(
        self,
        post: PostConstants,
        scene_color: vd.Texture["2d", vd.f32],  # noqa: F722
        linear: vd.Sampler,
        bloom0: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        bloom1: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        bloom2: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        bloom3: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        bloom4: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        bloom5: vd.Texture["2d", vd.rgba16_float, vd.read_write],  # noqa: F722
        exposure: vd.Texture["2d", vd.rgba32_float, vd.read_write],  # noqa: F722
        groups0: vd.u32,
        groups1: vd.u32,
        groups2: vd.u32,
        groups3: vd.u32,
        groups4: vd.u32,
        groups5: vd.u32,
    ) -> None:
        levels = [bloom0, bloom1, bloom2, bloom3, bloom4, bloom5]
        groups = [groups0, groups1, groups2, groups3, groups4, groups5]
        source = scene_color
        for level in range(BLOOM_LEVELS):
            bloom_downsample_kernel(
                post,
                source,
                linear,
                levels[level],
                grid=(groups[level], 1, 1),
                specializations=BLOOM_VARIANTS[level],
            )
            source = levels[level]
        # The histogram reads the first level before the upsample adds the
        # coarser levels into it.
        histogram = vd.zeros(dtype=vd.u32, shape=(HISTOGRAM_BINS,))
        exposure_histogram_kernel(
            post, bloom0, linear, histogram, grid=(groups0, 1, 1)
        )
        exposure_kernel(post, histogram, exposure, grid=(1, 1, 1))
        for level in range(BLOOM_LEVELS - 2, -1, -1):
            bloom_upsample_kernel(
                post,
                levels[level + 1],
                linear,
                levels[level],
                grid=(groups[level], 1, 1),
                specializations=BLOOM_VARIANTS[level],
            )


@vd.func
def agx(color: vd.Vector[vd.f32, 3]) -> vd.Vector[vd.f32, 3]:
    # Sobotka's AgX base with Wrensch's 2023 fit of its contrast curve: the
    # inset matrix, a log2 encoding over [-12.47, 4.03] EV around middle grey,
    # the sigmoid, then the outset matrix. The result is already encoded for
    # an sRGB display.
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
    # The first level holds the sum of all levels, so their mean keeps a
    # uniform image unchanged.
    blurred = xyz(vd.texture_sample(bloom, linear, coordinate, 0.0)) * (
        1.0 / vd.f32(BLOOM_LEVELS)
    )
    exposed = (hdr + (blurred - hdr) * post.bloom_intensity) * scale
    # Half an 8-bit step of noise breaks the bands quantization would draw in
    # smooth gradients such as the sky.
    dither = (interleaved_gradient_noise(pixel) - 0.5) / 255.0
    return vd.Vector([agx(exposed) + dither, 1.0])


display_asset = vd.program_asset(
    id="pipelines/post/display",
    program=vd.pipeline(
        fullscreen_vertex,
        display_fragment,
        targets=vd.target_formats(colors={0: vd.rgba8_unorm}),
    ),
    variants=({},),
)
post_process_asset = vd.program_asset(
    id="pipelines/post/process", program=PostProcess()
)
