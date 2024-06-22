#include "forward_shading.h"

namespace Vernon {
namespace Render {

ForwardShading::ForwardShading(RenderContext *ctx) : RenderPass("Forward Shading"), shading_pass(ctx), context(ctx) {}

void ForwardShading::update() { shading_pass.update(); }

void ForwardShading::render(Scene *scene) {
    // shadow_pass.render(scene);
    shading_pass.render(scene);
}

} // namespace Render
} // namespace Vernon