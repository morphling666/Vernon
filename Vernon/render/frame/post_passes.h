#ifndef VERNON_RENDER_FRAME_POST_PASSES_H
#define VERNON_RENDER_FRAME_POST_PASSES_H

#include "render/frame/frame_feature.h"

#include <array>

namespace vernon::render {

/// Bloom and exposure (one compute pass) and the display transform into the display target (design.md,
/// "Post-processing").
class PostPasses final : public FrameFeature {
public:
    /// post.py's BLOOM_LEVELS.
    static constexpr usize bloom_levels = 6;

    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    std::array<GraphTexture, bloom_levels> bloom_;
    GraphPass post_;
    GraphPass display_;
};

} // namespace vernon::render

#endif
