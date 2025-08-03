#include "bound_renderer.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

BoundRenderPass::BoundRenderPass(Scene *scene) : RenderPass("Bound Pass") {}

void BoundRenderPass::addObject(Object *obj) {}

void BoundRenderPass::removeObject(Object *obj) {}

void BoundRenderPass::addBound(geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material) {}

void BoundRenderPass::addBound(geometry::SphereBound3f *sphere, const MaterialCOW &material) {}

void BoundRenderPass::removeBound(geometry::AxisAlignedBound3f *aabb) {}

void BoundRenderPass::removeBound(geometry::SphereBound3f *sphere) {}

} // namespace render
} // namespace vernon