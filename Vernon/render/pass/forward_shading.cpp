#include "forward_shading.h"
#include "env.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

ForwardShading::ForwardShading(RenderContext *ctx, const std::shared_ptr<DirectionalLight> &light)
    : RenderPass("Forward Shading"), context(ctx) {
    mesh_pass = std::make_shared<SurfaceMeshPass>(context);
    shadow_pass = std::make_shared<CascadedShadowMapPass>(context, mesh_pass, light, 2048, 2048);
    mesh_pass->prolog = [this]() {
        // after shadow pass, bind default framebuffer for cubemap pass and shading pass
        Scene *scene = context->getResource<Scene *>("Scene");
        const Render::FrameBuffer &framebuffer = scene->framebuffer();
        VernonOpenGLBackend.glViewport(0, 0, framebuffer.width(), framebuffer.height());
        framebuffer.bind();
        VernonOpenGLBackend.glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    };
}

void ForwardShading::update() {
    mesh_pass->update();
    shadow_pass->update();
}

void ForwardShading::render(Scene *scene) {
    shadow_pass->render(scene);
    mesh_pass->prolog();
    mesh_pass->render(scene);
}

} // namespace Render
} // namespace Vernon