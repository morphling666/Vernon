#include "collider_renderer.h"
#include "scene/object.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

ColliderRenderPass::ColliderRenderPass(Scene *scene) : RenderPass("Collider Pass") {
    if (scene) {
        utils::EventBundle::connect<Scene::AddObject>(scene, this,
                                                      [this](const Scene::AddObject &event) { addObject(event.obj); });
        utils::EventBundle::connect<Scene::RemoveObject>(
            scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    }
}

void ColliderRenderPass::addObject(Object *obj) {
    // obj->colliders().visit([this](auto &&cld) {
    //     utils::CopyOnWrite<ColorMaterial> base_material = utils::makeCopyOnWrite<ColorMaterial>();
    //     addCollider(cld, base_material);
    // });
}

void ColliderRenderPass::removeObject(Object *obj) {
    // obj->colliders().visit([this](auto &&cld) { removeCollider(cld); });
}

// void ColliderRenderPass::addCollider(geometry::BoxCollider3f *box, const MaterialCOW &material) {
//     proxy_mesh[box] = std::make_unique<geometry::BoxMesh>(box->size(), box->center(), box->orient());
//     proxy_mesh[box]->applyMaterial(material);
//     manager.addSurfaceMesh(proxy_mesh[box].get());
// }

// void ColliderRenderPass::addCollider(geometry::SphereCollider3f *sphere, const MaterialCOW &material) {
//     proxy_mesh[sphere] = std::make_unique<geometry::SphereMesh>(sphere->radius(), sphere->center());
//     proxy_mesh[sphere]->applyMaterial(material);
//     manager.addSurfaceMesh(proxy_mesh[sphere].get());
// }

// void ColliderRenderPass::addCollider(geometry::CapsuleCollider3f *capsule, const MaterialCOW &material) {
//     /// FIXME: support any capsule config, current use default config
//     auto line = capsule->middleLine();
//     proxy_mesh[capsule] = std::make_unique<geometry::CapsuleMesh>(line.length(), capsule->radius());
//     proxy_mesh[capsule]->applyMaterial(material);
//     manager.addSurfaceMesh(proxy_mesh[capsule].get());
// }

// void ColliderRenderPass::removeCollider(geometry::BoxCollider3f *box) {
//     if (proxy_mesh.count(box)) {
//         manager.removeSurfaceMesh(proxy_mesh[box].get());
//         proxy_mesh.erase(box);
//     }
// }

// void ColliderRenderPass::removeCollider(geometry::SphereCollider3f *sphere) {
//     if (proxy_mesh.count(sphere)) {
//         manager.removeSurfaceMesh(proxy_mesh[sphere].get());
//         proxy_mesh.erase(sphere);
//     }
// }

// void ColliderRenderPass::removeCollider(geometry::CapsuleCollider3f *capsule) {
//     if (proxy_mesh.count(capsule)) {
//         manager.removeSurfaceMesh(proxy_mesh[capsule].get());
//         proxy_mesh.erase(capsule);
//     }
// }

void ColliderRenderPass::render() {
    // for (auto &group : manager.opaqueGroups()) {
    //     renderEdge(group.second);
    // }
}

void ColliderRenderPass::renderEdge(MaterialRenderGroup &group) {
    Scene *scene = context->scene;
    auto &camera = scene->getActiveCamera();

    Material *material = group.material;
    Shader &shader = group.material->shader;
    shader.shaderBind();
    material->loadUniformData();
    /// TODO: add render edge code
    shader.shaderRelease();
}

} // namespace render
} // namespace vernon