#ifndef COLLIDER_RENDERER_H
#define COLLIDER_RENDERER_H

#include "geometry/geometry.hpp"
#include "render/render_pass.h"
#include "render/renderer.h"
#include "render_group.h"

namespace vernon {
class Object;
class Scene;

namespace render {

/// Layer-1 Renderer for collider shapes.
/// Creates proxy meshes (BoxMesh, SphereMesh, CapsuleMesh) and proxy materials
/// to produce unified MeshRenderBatch data for the preprocessor.
class ColliderRenderer : public Renderer {
public:
    ColliderRenderer(Scene *scene = nullptr);

    void addObject(Object *obj);
    void removeObject(Object *obj);

    DataCategory category() const override { return DataCategory::Mesh; }
    BatchView collect() override;

private:
    std::unordered_map<void *, std::unique_ptr<geometry::SurfaceMesh>> proxy_meshes_;
    std::unordered_map<void *, std::unique_ptr<ColorMaterial>> proxy_materials_;
    std::unordered_map<void *, PrimitiveDrawBuffer> proxy_buffers_;
    std::vector<MeshRenderBatch> batch_data_;
};

/// Legacy render pass for collider wireframes (kept for backward compat)
class ColliderRenderPass : public RenderPass {
public:
    ColliderRenderPass(Scene *scene = nullptr);
    void addObject(Object *obj);
    void removeObject(Object *obj);
    void render() override;

private:
    RenderContext *context;
    std::unordered_map<void *, std::unique_ptr<geometry::SurfaceMesh>> proxy_mesh;
};

} // namespace render
} // namespace vernon

#endif
