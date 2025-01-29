#ifndef COLLIDER_RENDERER_H
#define COLLIDER_RENDERER_H

#include "geometry/geometry.hpp"
#include "render_group.h"

namespace Vernon {
class Object;

namespace Render {

class ColliderRenderPass : public RenderPass {
public:
    ColliderRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addCollider(Geometry::BoxCollider3f *box, const MaterialCOW &material);
    void addCollider(Geometry::SphereCollider3f *sphere, const MaterialCOW &material);
    void addCollider(Geometry::CapsuleCollider3f *capsule, const MaterialCOW &material);
    void removeCollider(Geometry::BoxCollider3f *box);
    void removeCollider(Geometry::SphereCollider3f *sphere);
    void removeCollider(Geometry::CapsuleCollider3f *capsule);
    void render() override;

private:
    void renderEdge(MaterialRenderGroup &group);
    RenderContext *context;
    std::unordered_map<void *, std::unique_ptr<Geometry::SurfaceMesh>> proxy_mesh;
    MeshManager manager;
};

} // namespace Render
} // namespace Vernon

#endif