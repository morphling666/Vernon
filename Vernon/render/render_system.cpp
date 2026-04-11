#include "render_system.h"
#include "prt.h"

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
    glViewport(0, 0, scene_->width(), scene_->height());
    scene_->framebuffer().bind();
    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.f, 0.f, 0.f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    render_graph_.render();

    scene_->framebuffer().unbind();
}

} // namespace vernon::render
