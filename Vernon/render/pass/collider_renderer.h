#ifndef COLLIDER_RENDERER_H
#define COLLIDER_RENDERER_H

#include "geometry/geometry.hpp"
#include "render_group.h"

namespace vernon {
class Object;

namespace render {

class ColliderRenderPass : public RenderPass {
public:
    ColliderRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void addCollider(geometry::BoxCollider3f *box, const MaterialCOW &material);
    void addCollider(geometry::SphereCollider3f *sphere, const MaterialCOW &material);
    void addCollider(geometry::CapsuleCollider3f *capsule, const MaterialCOW &material);
    void removeCollider(geometry::BoxCollider3f *box);
    void removeCollider(geometry::SphereCollider3f *sphere);
    void removeCollider(geometry::CapsuleCollider3f *capsule);
    void render() override;

private:
    void renderEdge(MaterialRenderGroup &group);
    RenderContext *context;
    std::unordered_map<void *, std::unique_ptr<geometry::SurfaceMesh>> proxy_mesh;
    MeshManager manager;
};

} // namespace render
} // namespace vernon

#endif