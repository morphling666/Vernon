#include "render_system.h"
#include "backends/OpenGL/opengl_impl.h"
#include "backends/runtime.h"
#include "logger/logger.h"
#include "prt.h"
#include "render/render_target_scope.h"

namespace vernon::render {

class AmbientPrtPass : public render::RenderPass {
public:
    AmbientPrtPass() : render::RenderPass("PRT Pass") {}
    std::unordered_map<int, std::vector<float>> &getLightTransportCoeff(Object *obj) {
        return light_transport_coeff_[obj];
    }
    std::vector<float> &getLightCoeff() { return light_coeff_; }

private:
    PrecomputedRadianceTransfer prt_;
    std::vector<float> light_coeff_;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff_;
};

RenderSystem::RenderSystem(Scene *scene) : scene_(scene), renderer_(scene->getMeshRenderer()) {
    preprocessor_.collectFromRenderer(renderer_);
}

void RenderSystem::registerRenderer(Renderer *renderer) {
    renderers_.push_back(renderer);
    preprocessor_.collectFromRenderer(renderer);
}

void RenderSystem::prolog() {
    const auto &visible_chunks = scene_->getVisibleChunks();
    if (visible_chunks.version != last_visible_version_) {
        last_visible_version_ = visible_chunks.version;

        // Collect visible components from chunks
        std::vector<const Primitive3f *> visible;
        for (const auto &chunk : visible_chunks.chunks_) {
            for (auto *comp : chunk.components_) {
                visible.push_back(comp);
            }
        }
        preprocessor_.setVisibleComponents(visible);
        preprocessor_.buildInstanceBuffers();
        preprocessor_.sortTransparent(scene_->getActiveCamera().get());
    }

    // Drain all coalesced events: BVH refit (Scene), instance buffers
    // (preprocessor), bone buffers (renderer).
    scene_->flushAll();
    preprocessor_.flushAll();
    renderer_->flushAll();
}

void RenderSystem::update() {
    prolog();
    auto scope = RenderTargetScope::begin(
        backend::Runtime::immediate(), renderScopeDescriptor(scene_->renderTarget(), AttachmentLoadOperation::Clear));
    if (!scope) {
        VERNON_PANIC("Failed to begin Scene render target: {}", scope.unwrap_err());
    }
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    render_graph_.render();

    // Scene color is shown via ImGui AddImage, which multiplies by texel alpha.
    // Program draws (e.g. CubeMap) disable blending and can leave a=0 across the
    // HDR target; force opaque alpha for display. RGB is already resolved.
    glDisable(GL_SCISSOR_TEST);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_TRUE);
    const float opaque_alpha[4] = {0.0f, 0.0f, 0.0f, 1.0f};
    glClearBufferfv(GL_COLOR, 0, opaque_alpha);
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);

    auto finished = scope.unwrap().finish();
    if (!finished) {
        VERNON_PANIC("Failed to finish Scene render target: {}", finished.unwrap_err());
    }
}

} // namespace vernon::render
