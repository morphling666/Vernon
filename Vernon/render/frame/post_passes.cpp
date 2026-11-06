#include "render/frame/post_passes.h"

#include "render/frame/frame_values.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>

namespace vernon::render {
namespace {

// post.py's TILE.
constexpr u32 post_tile = 16;

/// Bloom level `level` is the extent halved level + 1 times, rounding up, which equals halving level by level.
constexpr u32 bloomDivisor(usize level) { return 2U << level; }

/// The exposure histogram dispatches one workgroup per tile of the first level, in a one-dimensional grid.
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
    if (!inUnitRange(post.sharpness)) {
        return Err("sharpness must lie in [0, 1]");
    }
    if (!(post.contrast > 0.0F && post.saturation >= 0.0F && finite({post.contrast, post.saturation}))) {
        return Err("the look's contrast must be positive and its saturation non-negative, both finite");
    }
    return Ok(unit);
}

/// Element `index` of the van der Corput sequence in `base`, in [0, 1).
f32 radicalInverse(u64 index, u64 base) {
    f64 value = 0.0;
    f64 digit = 1.0 / static_cast<f64>(base);
    for (; index > 0; index /= base, digit /= static_cast<f64>(base)) {
        value += static_cast<f64>(index % base) * digit;
    }
    return static_cast<f32>(value);
}

} // namespace

Eigen::Vector2f PostPasses::jitter(u64 frame, std::array<u32, 2> extent) {
    // Index 0 is the pixel's corner in both bases, so the sequence starts at 1.
    const u64 index = frame % jitter_period + 1;
    return {(2.0F * radicalInverse(index, 2) - 1.0F) / static_cast<f32>(extent[0]),
            (2.0F * radicalInverse(index, 3) - 1.0F) / static_cast<f32>(extent[1])};
}

FrameCapabilities PostPasses::requirements() const {
    // The high tier's histogram accumulates in a storage buffer from a compute pass.
    return tier_ == FrameTier::High ? FrameCapabilities{true, true} : FrameCapabilities{};
}

Result<Unit, std::string> PostPasses::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    // The downsamples fill the levels, then each upsample adds the next coarser level onto a level, so level 0 ends
    // holding the sum of all levels.
    for (usize level = 0; level < bloom_levels; ++level) {
        bloom_[level] = builder.createTexture({"bloom" + std::to_string(level), TextureDimension::Texture2D,
                                               TextureFormat::RGBA16Float, FrameRelative{bloomDivisor(level)}});
    }
    // post.py's exposure state: the adapted EV100, the exposure scale it gives, and whether it was adapted yet. It
    // carries the adaptation from frame to frame.
    const GraphTexture exposure =
        builder.createTexture({"exposure", TextureDimension::Texture2D, TextureFormat::RGBA32Float,
                               std::array<u32, 3>{1, 1, 1}, TextureLifetime::Persistent});
    const SamplerDescriptor3D linear = clampedLinearSampler();
    GraphTexture scene_color = targets.hdr_color;
    if (antialiasing_ == Antialiasing::Temporal) {
        // The resolve cannot write the history it reads, so a copy carries each resolved frame into it.
        const GraphTexture history =
            builder.createTexture({"temporal_history", TextureDimension::Texture2D, TextureFormat::RGBA16Float,
                                   FrameRelative{}, TextureLifetime::Persistent});
        const GraphTexture resolved = builder.createTexture(
            {"temporal_resolved", TextureDimension::Texture2D, TextureFormat::RGBA16Float, FrameRelative{}});
        // It weights by the exposure the previous frame adapted: this frame's is metered from the resolved color.
        temporal_ = builder.addPass(fullscreenPass("temporal", FrameStage::PostProcess, "pipelines/post/temporal"))
                        .value("temporal")
                        .texture("scene_color", targets.hdr_color)
                        .texture("scene_depth", targets.scene_depth)
                        .texture("history", history)
                        .sampler("linear", linear)
                        .texture("exposure", exposure)
                        .color({0, resolved, program::ProgramAttachmentLoadOperation::Discard})
                        .pass();
        builder.addPass(fullscreenPass("temporal_store", FrameStage::PostProcess, "pipelines/post/copy"))
            .texture("source", resolved)
            .color({0, history, program::ProgramAttachmentLoadOperation::Discard});
        scene_color = resolved;
    }
    for (usize level = 0; level < bloom_levels; ++level) {
        program::ProgramVariant variant;
        auto karis = variant.set("karis", level == 0);
        if (!karis) {
            return karis;
        }
        builder
            .addPass(fullscreenPass("bloom_down" + std::to_string(level), FrameStage::PostProcess,
                                    "pipelines/post/bloom_downsample", std::move(variant)))
            .texture("source", level == 0 ? scene_color : bloom_[level - 1])
            .sampler("linear", linear)
            .color({0, bloom_[level], program::ProgramAttachmentLoadOperation::Discard});
    }
    if (tier_ == FrameTier::High) {
        // Before the upsamples, which add the coarser levels into the level it reads.
        exposure_ = builder.addPass({"exposure", FrameStage::PostProcess, "pipelines/high/post/exposure"})
                        .value("post")
                        .texture("level", bloom_.front())
                        .value("level_size")
                        .sampler("linear", linear)
                        .texture("exposure", exposure)
                        .value("groups")
                        .pass();
    } else {
        exposure_ =
            builder
                .addPass(fullscreenPass("exposure", FrameStage::PostProcess, "pipelines/compatibility/post/exposure"))
                .value("post")
                .color({0, exposure, program::ProgramAttachmentLoadOperation::Discard})
                .pass();
    }
    for (usize level = bloom_levels - 1; level-- > 0;) {
        builder
            .addPass(fullscreenPass("bloom_up" + std::to_string(level), FrameStage::PostProcess,
                                    "pipelines/post/bloom_upsample"))
            .texture("coarser", bloom_[level + 1])
            .sampler("linear", linear)
            .color({0, bloom_[level], program::ProgramAttachmentLoadOperation::Preserve});
    }
    display_ = builder.addPass(fullscreenPass("display", FrameStage::Display, "pipelines/post/display"))
                   .value("post")
                   .texture("scene_color", scene_color)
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
    if (antialiasing_ == Antialiasing::Temporal) {
        const FrameView &view = inputs.view;
        const PreviousView current{view.viewProjection(), view.position};
        const PreviousView &previous = previous_ ? *previous_ : current;
        // In f64 before rounding, since planet-scale positions differ by meters.
        const Eigen::Vector3f motion = (view.position - previous.position).cast<f32>();
        auto temporal = setStruct(graph, {temporal_}, "temporal",
                                  {{"screen_to_world", rowMajor(view.screenToWorld())},
                                   {"view_projection", rowMajor(current.view_projection)},
                                   {"previous_view_projection", rowMajor(previous.view_projection)},
                                   {"camera_motion", xyz0(motion)}});
        if (!temporal) {
            return temporal;
        }
        previous_ = current;
    }
    const FrameExposure &exposure = post.exposure;
    auto values = setStruct(graph, {exposure_, display_}, "post",
                            {{"bloom_intensity", {post.bloom_intensity}},
                             {"contrast", {post.contrast}},
                             {"saturation", {post.saturation}},
                             {"auto_exposure", {exposure.mode == ExposureMode::Auto ? 1.0 : 0.0}},
                             {"exposure_compensation", {exposure.compensation}},
                             {"fixed_ev100", {exposure.fixed_ev100}},
                             {"min_ev100", {exposure.min_ev100}},
                             {"max_ev100", {exposure.max_ev100}},
                             {"low_fraction", {exposure.low_fraction}},
                             {"high_fraction", {exposure.high_fraction}},
                             {"speed_up", {exposure.speed_up}},
                             {"speed_down", {exposure.speed_down}},
                             {"delta_seconds", {post.delta_seconds}},
                             {"sharpness", {antialiasing_ == Antialiasing::Temporal ? post.sharpness : 0.0F}}});
    if (!values || tier_ != FrameTier::High) {
        return values;
    }
    const std::array<u32, 2> level_size = graph.texture2D(bloom_.front()).descriptor().size;
    auto sized = graph.setValue(exposure_, "level_size", level_size.data(), sizeof(level_size));
    if (!sized) {
        return sized;
    }
    const u32 groups = tileGroups(level_size);
    return graph.setValue(exposure_, "groups", &groups, sizeof(groups));
}

} // namespace vernon::render
