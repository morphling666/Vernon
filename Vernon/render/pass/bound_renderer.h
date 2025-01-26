#ifndef BOUND_RENDERER_H
#define BOUND_RENDERER_H

#include "geometry/geometry.hpp"
#include "render_group.h"

namespace Vernon {
class Object;
namespace Render {

class BoundRenderPass : public RenderPass {
public:
    // connect scene event
    BoundRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addBound(Geometry::AxisAlignedBound3f *aabb, const MaterialCOW &material);
    void addBound(Geometry::SphereBound3f *sphere, const MaterialCOW &material);
    void removeBound(Geometry::AxisAlignedBound3f *aabb);
    void removeBound(Geometry::SphereBound3f *sphere);

protected:
    std::unordered_map<void *, std::unique_ptr<Geometry::SurfaceMesh>> proxy_mesh;
    MeshManager manager;
};

} // namespace Render
} // namespace Vernon

#endif