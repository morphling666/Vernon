#include "render_pass.h"

namespace vernon::render {

void RenderPass::render() {}

void CustomedRenderPass::render() { render_func(); }

} // namespace vernon::render
