#include "render_system.h"
#include "prt.h"
#include "scene/scene.h"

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

void RenderSystem::broadCulling(const geometry::Frustum3f &region) {
    geometry::ShapeRelationResult relations;
    scene_->bvh().regionSelect(region, relations, [](geometry::ShapeRelation relation) { return true; });
    // setup visible_comps_
}

void RenderSystem::update() {
    // culling mesh components
    // broadCulling(region);
    render_graph_.render();
}

} // namespace vernon::render