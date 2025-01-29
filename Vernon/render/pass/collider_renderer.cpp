#include "collider_renderer.h"
#include "scene/object.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

ColliderRenderPass::ColliderRenderPass(Scene *scene) : RenderPass("Collider Pass") {
    if (scene) {
        Utils::EventBundle::connect<Scene::AddObject>(scene, this,
                                                      [this](const Scene::AddObject &event) { addObject(event.obj); });
        Utils::EventBundle::connect<Scene::RemoveObject>(
            scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    }
}

void ColliderRenderPass::addObject(Object *obj) {
    obj->colliders().visit([this](auto &&cld) {
        Utils::CopyOnWrite<ColorMaterial> base_material = Utils::makeCopyOnWrite<ColorMaterial>();
        addCollider(cld, base_material);
    });
}

void ColliderRenderPass::removeObject(Object *obj) {
    obj->colliders().visit([this](auto &&cld) { removeCollider(cld); });
}

void ColliderRenderPass::addCollider(Geometry::BoxCollider3f *box, const MaterialCOW &material) {
    proxy_mesh[box] = std::make_unique<Geometry::BoxMesh>(box->size(), box->center(), box->orient());
    proxy_mesh[box]->applyMaterial(material);
    manager.addSurfaceMesh(proxy_mesh[box].get());
}

void ColliderRenderPass::addCollider(Geometry::SphereCollider3f *sphere, const MaterialCOW &material) {
    proxy_mesh[sphere] = std::make_unique<Geometry::SphereMesh>(sphere->radius(), sphere->center());
    proxy_mesh[sphere]->applyMaterial(material);
    manager.addSurfaceMesh(proxy_mesh[sphere].get());
}

void ColliderRenderPass::addCollider(Geometry::CapsuleCollider3f *capsule, const MaterialCOW &material) {
    /// FIXME: support any capsule config, current use default config
    auto line = capsule->middleLine();
    proxy_mesh[capsule] = std::make_unique<Geometry::CapsuleMesh>(line.length(), capsule->radius());
    proxy_mesh[capsule]->applyMaterial(material);
    manager.addSurfaceMesh(proxy_mesh[capsule].get());
}

void ColliderRenderPass::removeCollider(Geometry::BoxCollider3f *box) {
    if (proxy_mesh.count(box)) {
        manager.removeSurfaceMesh(proxy_mesh[box].get());
        proxy_mesh.erase(box);
    }
}

void ColliderRenderPass::removeCollider(Geometry::SphereCollider3f *sphere) {
    if (proxy_mesh.count(sphere)) {
        manager.removeSurfaceMesh(proxy_mesh[sphere].get());
        proxy_mesh.erase(sphere);
    }
}

void ColliderRenderPass::removeCollider(Geometry::CapsuleCollider3f *capsule) {
    if (proxy_mesh.count(capsule)) {
        manager.removeSurfaceMesh(proxy_mesh[capsule].get());
        proxy_mesh.erase(capsule);
    }
}

void ColliderRenderPass::render() {
    for (auto &group : manager.opaqueGroups()) {
        renderEdge(group.second);
    }
}

void ColliderRenderPass::renderEdge(MaterialRenderGroup &group) {
    Scene *scene = context->scene;
    auto &camera = scene->getActiveCamera();

    Material *material = group.material;
    Shader &shader = group.material->shader;
    shader.shaderBind();
    material->loadUniformData();
    // render static group
    for (auto &dyn_group : group.dynamic_group) {
    }
    shader.shaderRelease();
}

} // namespace Render
} // namespace Vernon