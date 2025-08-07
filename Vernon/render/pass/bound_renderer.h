#ifndef BOUND_RENDERER_H
#define BOUND_RENDERER_H

#include "geometry/geometry.hpp"
#include "render_group.h"

namespace vernon {
class Object;
namespace render {

class BoundRenderPass : public RenderPass {
public:
    // connect scene event
    BoundRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addBound(geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material);
    void addBound(geometry::SphereBound3f *sphere, const MaterialCOW &material);
    void removeBound(geometry::AxisAlignedBound3f *aabb);
    void removeBound(geometry::SphereBound3f *sphere);

protected:
    std::unordered_map<void *, std::unique_ptr<geometry::SurfaceMesh>> proxy_mesh;
    // MeshManager manager;
};

} // namespace render
} // namespace vernon

#endif