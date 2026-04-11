#ifndef FORWARD_SHADING_H
#define FORWARD_SHADING_H

#include "csm.h"
#include "mesh_preprocessor.h"

namespace vernon {
namespace render {

class ForwardPass : public RenderPass {
public:
    ForwardPass(RenderContext *ctx, MeshPreProcessor *preprocessor, const utils::Port &light_mvp = utils::Port(),
                const utils::Port &shadow_map = utils::Port());
    void render() override;

private:
    Shader &resolveShader(const Material *material, const ShaderFeatureSet &features);
    void setupSceneUniforms(Shader &shader);
    void renderBatch(const DrawBatch &batch);

    RenderContext *context_{nullptr};
    MeshPreProcessor *preprocessor_{nullptr};

    const std::vector<Eigen::Matrix4f> *lightMVP_{nullptr};
    const std::vector<render::Texture2D> *shadow_map_{nullptr};
};

} // namespace render
} // namespace vernon

#endif
