#include "collider_renderer.h"
#include "scene/object.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

// --- ColliderRenderer (Layer-1) ---

ColliderRenderer::ColliderRenderer(Scene *scene) {
    if (scene) {
        utils::EventBundle::connect<Scene::AddObject>(scene, this,
                                                      [this](const Scene::AddObject &event) { addObject(event.obj); });
        utils::EventBundle::connect<Scene::RemoveObject>(
            scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    }
}

void ColliderRenderer::addObject(Object * /*obj*/) {
    // TODO: iterate obj->colliders(), create proxy mesh + material per collider,
    // upload buffers via PrimitiveDrawBuffer, publish BatchAdded
}

void ColliderRenderer::removeObject(Object * /*obj*/) {
    // TODO: remove proxy data, publish BatchRemoved
}

BatchView ColliderRenderer::collect() {
    batch_data_.clear();
    // TODO: build MeshRenderBatch entries from proxy_meshes_ and proxy_materials_
    return {batch_data_.data(), batch_data_.size()};
}

// --- ColliderRenderPass (Legacy) ---

ColliderRenderPass::ColliderRenderPass(Scene *scene) : RenderPass("Collider Pass") {
    if (scene) {
        utils::EventBundle::connect<Scene::AddObject>(scene, this,
                                                      [this](const Scene::AddObject &event) { addObject(event.obj); });
        utils::EventBundle::connect<Scene::RemoveObject>(
            scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    }
}

void ColliderRenderPass::addObject(Object * /*obj*/) {}

void ColliderRenderPass::removeObject(Object * /*obj*/) {}

void ColliderRenderPass::render() {}

} // namespace render
} // namespace vernon
