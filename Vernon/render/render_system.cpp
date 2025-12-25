#include "render_system.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "prt.h"
#include "render/material/material.h"
#include "scene/component/mesh_component.h"
#include "scene/component/primitive.h"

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

void RenderSystem::collectInstanceData(const Primitive3f *comp) {
    const SurfaceMesh *mesh = nullptr;
    if (const auto *mesh_comp = dynamic_cast<const NonDeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            const auto &mat_group = mesh_pass_->opaqueGroups().at(id);
            const auto &instance = mat_group.getInstanceMap(mesh);
            if (instance.count(comp)) {
                // push transform data
                instance_data_.instance[id].emplace_back(comp);
                instance_data_.transform[id].emplace_back(comp->model());
            }
        }
    } else if (const auto *mesh_comp = dynamic_cast<const DeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            const auto &mat_group = mesh_pass_->opaqueGroups().at(id);
            const auto &instance = mat_group.getInstanceMap(mesh);
            if (instance.count(comp)) {
                // push transform data
                instance_data_.instance[id].emplace_back(comp);
                instance_data_.transform[id].emplace_back(comp->model());
            }
        }
    } else if (const auto *mesh_comp = dynamic_cast<const EditableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            const auto &mat_group = mesh_pass_->opaqueGroups().at(id);
            const auto &instance = mat_group.getInstanceMap(mesh);
            if (instance.count(comp)) {
                // push transform data
                instance_data_.instance[id].emplace_back(comp);
                instance_data_.transform[id].emplace_back(comp->model());
            }
        }
    }
}

void RenderSystem::prolog() {
    const auto &visible_chunks = scene_->getVisibleChunks();
    if (visible_chunks.version != instance_data_.version) {
        // visible changed, update data
        instance_data_.version = visible_chunks.version;
        instance_data_.instance.clear();
        instance_data_.transform.clear();
        for (const auto &chunk : visible_chunks.chunks_) {
            for (const auto &comp : chunk.components_) {
                collectInstanceData(comp);
            }
        }
    }
}

void RenderSystem::update() {
    // culling mesh components
    // broadCulling(region);
    render_graph_.render();
}

} // namespace vernon::render