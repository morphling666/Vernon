#ifndef VERNON_RENDER_FRAME_POST_PASSES_H
#define VERNON_RENDER_FRAME_POST_PASSES_H

#include "render/frame/frame_feature.h"
#include "utils/option.hpp"

#include <Eigen/Core>

#include <array>

namespace vernon::render {

enum class Antialiasing : u8 {
    None,
    /// Jitters the camera's passes and resolves each frame against the history (design.md, "Temporal antialiasing").
    Temporal,
};

/// Temporal antialiasing, the bloom chain's fragment passes, exposure, and the display transform into the display
/// target (design.md, "Post-processing").
class PostPasses final : public FrameFeature {
public:
    /// post.py's BLOOM_LEVELS.
    static constexpr usize bloom_levels = 6;
    /// The jitter repeats every this many frames.
    static constexpr u64 jitter_period = 8;
    /// The texture bias of the frames it jitters.
    static constexpr f32 texture_bias = -0.5F;

    /// The high tier adapts the exposure to a compute histogram; the compatibility tier has none, so its exposure is
    /// always the fixed EV100.
    PostPasses(FrameTier tier, Antialiasing antialiasing) : tier_(tier), antialiasing_(antialiasing) {}

    /// The normalized device jitter of frame `frame` at `extent`: a point of the Halton (2, 3) sequence within the
    /// pixel around its center.
    static Eigen::Vector2f jitter(u64 frame, std::array<u32, 2> extent);

    FrameCapabilities requirements() const override;
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    struct PreviousView {
        Eigen::Matrix4f view_projection;
        Eigen::Vector3d position;
    };

    FrameTier tier_;
    Antialiasing antialiasing_;
    std::array<GraphTexture, bloom_levels> bloom_;
    GraphPass temporal_;
    GraphPass exposure_;
    GraphPass display_;
    /// The unjittered camera of the frame last prepared, which the temporal resolve reprojects into.
    Option<PreviousView> previous_;
};

} // namespace vernon::render

#endif
