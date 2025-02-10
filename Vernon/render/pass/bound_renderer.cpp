#include "bound_renderer.h"
#include "scene/scene.h"

namespace Vernon {
namespace Render {

BoundRenderPass::BoundRenderPass(Scene *scene) : RenderPass("Bound Pass") {
    if (scene) {
        Utils::EventBundle::connect<Scene::AddObject>(scene, this,
                                                      [this](const Scene::AddObject &event) { addObject(event.obj); });
        Utils::EventBundle::connect<Scene::RemoveObject>(
            scene, this, [this](const Scene::RemoveObject &event) { removeObject(event.obj); });
    }
}

void BoundRenderPass::addObject(Object *obj) {}

void BoundRenderPass::removeObject(Object *obj) {}

void BoundRenderPass::addBound(Geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material) {}

void BoundRenderPass::addBound(Geometry::SphereBound3f *sphere, const MaterialCOW &material) {}

void BoundRenderPass::removeBound(Geometry::AxisAlignedBound3f *aabb) {}

void BoundRenderPass::removeBound(Geometry::SphereBound3f *sphere) {}

} // namespace Render
} // namespace Vernon