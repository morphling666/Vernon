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
    // precompue val
    std::vector<float> light_coeff_;
    std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff_;
};

RenderSystem::RenderSystem(Scene *scene) : scene_(scene), mesh_pass_(scene->getMeshPass()) {}

void RenderSystem::prolog() {
    const auto &visible_chunks = scene_->getVisibleChunks();
    if (visible_chunks.version != last_visible_version_) {
        // visible changed, update data
        last_visible_version_ = visible_chunks.version;
        for (const auto &chunk : visible_chunks.chunks_) {
            for (const auto &comp : chunk.components_) {
                mesh_pass_->addVisibleComponent(comp);
                std::cout << "visible comp=" << comp->name() << std::endl;
            }
        }
        std::cout << "build data" << std::endl;
        mesh_pass_->buildVisibleData();
        std::cout << "build data end" << std::endl;
    }
}

void RenderSystem::update() {
    // prepare instance data
    prolog();
    // render
    glViewport(0, 0, scene_->width(), scene_->height());
    scene_->framebuffer().bind();
    glEnable(GL_DEPTH_TEST);
    // glEnable(GL_CULL_FACE);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glClearColor(0.f, 0.f, 0.f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    // render pass start
    render_graph_.render();

    scene_->framebuffer().unbind();
}

} // namespace vernon::render