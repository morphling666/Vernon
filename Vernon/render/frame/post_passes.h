#ifndef VERNON_RENDER_FRAME_POST_PASSES_H
#define VERNON_RENDER_FRAME_POST_PASSES_H

#include "render/frame/frame_feature.h"

#include <array>

namespace vernon::render {

/// The bloom chain's fragment passes, exposure, and the display transform into the display target (design.md,
/// "Post-processing").
class PostPasses final : public FrameFeature {
public:
    /// post.py's BLOOM_LEVELS.
    static constexpr usize bloom_levels = 6;

    /// The high tier adapts the exposure to a compute histogram; the compatibility tier has none, so its exposure is
    /// always the fixed EV100.
    explicit PostPasses(FrameTier tier) : tier_(tier) {}

    FrameCapabilities requirements() const override;
    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    FrameTier tier_;
    std::array<GraphTexture, bloom_levels> bloom_;
    GraphPass exposure_;
    GraphPass display_;
};

} // namespace vernon::render

#endif
