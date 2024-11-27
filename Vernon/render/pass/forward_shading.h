#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "mesh_pass.h"

namespace Vernon {
namespace Render {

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
    ForwardPass(RenderContext *ctx, MeshManager *mesh_manager, const Utils::Port &light_mvp = Utils::Port(),
                const Utils::Port &shadow_map = Utils::Port());
    void render() override;

protected:
    void sortTransparent();
    void renderFace(MaterialRenderGroup &group);
    void renderMaterialFace(MaterialRenderGroup &group, FaceRenderGroup &face_group, const Eigen::Matrix4f &model);
    RenderContext *context;
    MeshManager *mesh_manager;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, Render::MaterialId> sorted_transparent_groups;

    const std::vector<Eigen::Matrix4f> *lightMVP;
    const std::vector<Render::Texture2D> *shadow_map;
};

} // namespace Render
} // namespace Vernon

#endif