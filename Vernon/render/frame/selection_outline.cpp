#include "render/frame/selection_outline.h"

#include "render/frame/frame_values.h"

#include <algorithm>
#include <string>
#include <vector>

namespace vernon::render {

Result<Unit, std::string> SelectionOutline::setup(RenderGraphBuilder &builder, const FrameTargets &targets) {
    outline_ = builder.addPass(fullscreenPass("outline", FrameStage::Overlay, "pipelines/editor/outline"))
                   .value("outline")
                   .texture("object_ids", targets.object_ids)
                   .color({0, targets.display, program::ProgramAttachmentLoadOperation::Preserve})
                   .pass();
    return Ok(unit);
}

Result<Unit, std::string> SelectionOutline::prepare(RenderGraph &graph, const FrameInputs & /*inputs*/) {
    if (!std::all_of(style_.color.begin(), style_.color.end(), inUnitRange)) {
        return Err("outline color channels must lie in [0, 1]");
    }
    if (style_.width < 1 || style_.width > OutlineStyle::max_width) {
        return Err("outline width must be 1 to " + std::to_string(OutlineStyle::max_width) + " texels");
    }
    return setStruct(graph, {outline_}, "outline",
                     {{"color", std::vector<f64>(style_.color.begin(), style_.color.end())},
                      {"width", {static_cast<f64>(style_.width)}}});
}

} // namespace vernon::render
