#ifndef VERNON_RENDER_FRAME_SELECTION_OUTLINE_H
#define VERNON_RENDER_FRAME_SELECTION_OUTLINE_H

#include "render/frame/frame_feature.h"

#include <array>

namespace vernon::render {

struct OutlineStyle {
    static constexpr u32 max_width = 8;

    /// Display-encoded RGBA; alpha composites the outline over the display image.
    std::array<f32, 4> color{1.0F, 0.6F, 0.1F, 1.0F};
    /// In texels of the ID target, from 1 to `max_width`.
    u32 width{2};
};

/// Outlines the visible part of every Selected proxy over the display image, in the Overlay stage (frame_graph.md
/// section 15). Not built in: applications add it through `FrameSettings::extensions`.
class SelectionOutline final : public FrameFeature {
public:
    explicit SelectionOutline(OutlineStyle style = {}) : style_(style) {}

    const OutlineStyle &style() const { return style_; }
    /// Takes effect from the next frame.
    void setStyle(const OutlineStyle &style) { style_ = style; }

    Result<Unit, std::string> setup(RenderGraphBuilder &builder, const FrameTargets &targets) override;
    Result<Unit, std::string> prepare(RenderGraph &graph, const FrameInputs &inputs) override;

private:
    OutlineStyle style_;
    GraphPass outline_;
};

} // namespace vernon::render

#endif
