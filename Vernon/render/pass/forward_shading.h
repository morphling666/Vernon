#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "mesh_pass.h"

namespace vernon {
namespace render {

/// \brief forward shading, shadow_pass + shading_pass
class ForwardShading : public RenderPass {
public:
    ForwardShading(RenderContext *ctx, const std::shared_ptr<SurfaceMeshPass> &mesh_pass);
    void render() override;

protected:
    std::shared_ptr<SurfaceMeshPass> _mesh_pass;
    RenderContext *context;
};

class ForwardPass : public RenderPass {
public:
    // light mvp and shadow map as inputs
    ForwardPass(RenderContext *ctx, MeshManager *mesh_manager, const utils::Port &light_mvp = utils::Port(),
                const utils::Port &shadow_map = utils::Port());
    void render() override;

protected:
    void sortTransparent();
    void renderFace(MaterialRenderGroup &group);
    void renderMaterialFace(Shader &shader, RenderCommandEmitter &emitter, const Eigen::Matrix4f &model);
    RenderContext *context;
    MeshManager *mesh_manager;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, render::MaterialId> sorted_transparent_groups;

    const std::vector<Eigen::Matrix4f> *lightMVP;
    const std::vector<render::Texture2D> *shadow_map;
};

} // namespace render
} // namespace vernon

#endif