#include "render/frame/post_passes.h"

#include "render/frame/frame_values.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace vernon::render {
namespace {

// post.py's TILE.
constexpr u32 post_tile = 16;
constexpr std::array<const char *, PostPasses::bloom_levels> bloom_parameters{"bloom0", "bloom1", "bloom2",
                                                                              "bloom3", "bloom4", "bloom5"};
constexpr std::array<const char *, PostPasses::bloom_levels> group_parameters{"groups0", "groups1", "groups2",
                                                                              "groups3", "groups4", "groups5"};

/// Bloom level `level` is the extent halved level + 1 times, rounding up, as post.py's level_extent computes it.
constexpr u32 bloomDivisor(usize level) { return 2U << level; }

/// The post kernels dispatch one workgroup per tile of a level, in a one-dimensional grid.
u32 tileGroups(const std::array<u32, 2> &level_extent) {
    return ((level_extent[0] + post_tile - 1) / post_tile) * ((level_extent[1] + post_tile - 1) / post_tile);
}

Result<Unit, std::string> validatePost(const FramePost &post) {
    const FrameExposure &exposure = post.exposure;
    const auto finite = [](std::initializer_list<f32> values) {
        return std::all_of(values.begin(), values.end(), [](f32 value) { return std::isfinite(value); });
    };
    if (!finite({exposure.compensation, exposure.fixed_ev100, exposure.min_ev100, exposure.max_ev100,
                 post.delta_seconds})) {
        return Err("exposure values and the frame's delta seconds must be finite");
    }
    if (!(exposure.min_ev100 <= exposure.max_ev100)) {
        return Err("exposure min_ev100 must not exceed max_ev100");
    }
    if (!(exposure.low_fraction >= 0.0F && exposure.low_fraction < exposure.high_fraction &&
          exposure.high_fraction <= 1.0F)) {
        return Err("exposure fractions must satisfy 0 <= low_fraction < high_fraction <= 1");
    }
    if (!(exposure.speed_up > 0.0F && exposure.speed_down > 0.0F && finite({exposure.speed_up, exposure.speed_down}))) {
        return Err("exposure adaptation speeds must be positive and finite");
    }
    if (!(post.delta_seconds >= 0.0F)) {
        return Err("the frame's delta seconds must not be negative");
    }
    if (!inUnitRange(post.bloom_intensity)) {
        return Err("bloom intensity must lie in [0, 1]");
    }
    return Ok(unit);
}

} // namespace

Result<Unit, std::string> PostPasses::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    // The post pass downsamples into the levels, then adds each coarser level into the next finer one in place, so
    // level 0 ends holding the sum of all levels.
    for (usize level = 0; level < bloom_levels; ++level) {
        bloom_[level] = builder.createTexture({bloom_parameters[level], TextureDimension::Texture2D,
                                               TextureFormat::RGBA16Float, FrameRelative{bloomDivisor(level)}});
    }
    // post.py's exposure state: the adapted EV100, the exposure scale it gives, and whether it was adapted yet. It
    // carries the adaptation from frame to frame.
    const GraphTexture exposure =
        builder.createTexture({"exposure", TextureDimension::Texture2D, TextureFormat::RGBA32Float,
                               std::array<u32, 3>{1, 1, 1}, TextureLifetime::Persistent});
    const SamplerDescriptor3D linear = clampedLinearSampler();
    PassBuilder post = builder.addPass({"post", FrameStage::PostProcess, "pipelines/post/process"});
    post.value("post")
        .texture("scene_color", targets.hdr_color)
        .sampler("linear", linear)
        .texture("exposure", exposure);
    for (usize level = 0; level < bloom_levels; ++level) {
        post.texture(bloom_parameters[level], bloom_[level]).value(group_parameters[level]);
    }
    post_ = post.pass();
    display_ = builder.addPass(fullscreenPass("display", FrameStage::Display, "pipelines/post/display"))
                   .value("post")
                   .texture("scene_color", targets.hdr_color)
                   .texture("bloom", bloom_.front())
                   .sampler("linear", linear)
                   .texture("exposure", exposure)
                   .color({0, targets.display, program::ProgramAttachmentLoadOperation::Discard})
                   .pass();
    return Ok(unit);
}

Result<Unit, std::string> PostPasses::prepare(RenderGraph &graph, const FrameInputs &inputs) {
    const FramePost &post = inputs.post;
    auto valid = validatePost(post);
    if (!valid) {
        return valid;
    }
    const FrameExposure &exposure = post.exposure;
    const std::array<u32, 2> extent = graph.extent();
    auto values = setStruct(graph, {post_, display_}, "post",
                            {{"extent", {static_cast<f64>(extent[0]), static_cast<f64>(extent[1])}},
                             {"bloom_intensity", {post.bloom_intensity}},
                             {"auto_exposure", {exposure.mode == ExposureMode::Auto ? 1.0 : 0.0}},
                             {"exposure_compensation", {exposure.compensation}},
                             {"fixed_ev100", {exposure.fixed_ev100}},
                             {"min_ev100", {exposure.min_ev100}},
                             {"max_ev100", {exposure.max_ev100}},
                             {"low_fraction", {exposure.low_fraction}},
                             {"high_fraction", {exposure.high_fraction}},
                             {"speed_up", {exposure.speed_up}},
                             {"speed_down", {exposure.speed_down}},
                             {"delta_seconds", {post.delta_seconds}}});
    if (!values) {
        return values;
    }
    for (usize level = 0; level < bloom_levels; ++level) {
        const u32 groups = tileGroups(graph.texture2D(bloom_[level]).descriptor().size);
        auto updated = graph.setValue(post_, group_parameters[level], &groups, sizeof(groups));
        if (!updated) {
            return updated;
        }
    }
    return Ok(unit);
}

} // namespace vernon::render
