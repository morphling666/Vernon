#include "mesh_pass.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

void SurfaceMeshPass::render(Scene *scene) {
    bool enableGlobalIllumination = false;
    Camera *camera = scene->getCamera();
    auto &objects = scene->getObjects();
    std::map<float, int> sorted_objects;
    for (auto &obj : scene->getObjects()) {
        if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(obj.second->shape())) {
            if (mesh->isTransparent()) {
                // make depthest transparetn object sort in the front
                Eigen::Vector3f ndc_pos = camera->worldSpaceToNDCSpace(mesh->centroid());
                sorted_objects.insert({1.0 - ndc_pos.z(), obj.first});
            } else {
                // make opaque object sort in the front, index promise to less than -1
                sorted_objects.insert({-(obj.first + 2), obj.first});
            }
        }
    }
    for (auto it = sorted_objects.begin(); it != sorted_objects.end(); ++it) {
        if (auto mesh = std::dynamic_pointer_cast<Geometry::PolygonMesh>(objects[it->second]->shape())) {
            mesh->render(scene);
        }
    }
}

} // namespace Render
} // namespace Vernon