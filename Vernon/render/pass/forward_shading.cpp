#include "forward_shading.h"
#include "env.h"
#include "mesh_render.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

ForwardShading::ForwardShading(RenderContext *ctx, const std::shared_ptr<SurfaceMeshPass> &mesh_pass)
    : RenderPass("Forward Shading"), _mesh_pass(mesh_pass), context(ctx) {}

void ForwardShading::render(Scene *scene) { _mesh_pass->render(scene); }

} // namespace Render
} // namespace Vernon