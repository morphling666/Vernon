#include "forward_shading.h"
#include "env.h"
#include "logger/logger.h"
#include "scene/assets.h"
#include "scene/scene.h"

namespace vernon {
namespace render {

ForwardPass::ForwardPass(RenderContext *ctx, MeshPreProcessor *preprocessor, const utils::Port &light_mvp,
                         const utils::Port &shadow)
    : RenderPass("Forward Pass", light_mvp, shadow), context_(ctx), preprocessor_(preprocessor),
      lightMVP_(light_mvp.get<std::vector<Eigen::Matrix4f>>()),
      shadow_map_(shadow.get<std::vector<render::Texture2D>>()) {}

void ForwardPass::render() {
    for (const auto &batch : preprocessor_->opaqueDrawList()) {
        renderBatch(batch);
    }
    for (const auto &batch : preprocessor_->transparentDrawList()) {
        renderBatch(batch);
    }
}

Shader &ForwardPass::resolveShader(const Material *material) {
    switch (material->kind()) {
    case MaterialKind::BlinnPhongMaterial:
        return assets_manager.getShaderByName("BlinnPhong");
    case MaterialKind::PBRMaterial:
        return assets_manager.getShaderByName("PBR");
    default:
        break;
    }
    return assets_manager.getShaderByName("BlinnPhong");
}

void ForwardPass::setupSceneUniforms(Shader &shader) {
    Scene *scene = context_->scene;
    auto &camera = scene->getActiveCamera();

    if (lightMVP_) {
        shader.SetUniformLocation(lightMVP_->at(0).data(), MATRIX4x4, 1, "lightMVP");
    }
    if (shadow_map_) {
        int shadow_map_slice = shadow_map_->size();
        shader.SetUniformLocation(&shadow_map_slice, SCALAR_INT, 1, "cascaded_level");
        for (int slice_id = 0; slice_id < shadow_map_slice; ++slice_id) {
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, SAMPLER2D, 1, utils::format("shadowMap[{}]", slice_id));
            shadow_map_->at(slice_id).bindTexture(GL_TEXTURE0 + shadow_map_sampler);
        }
    }

    int i = 0;
    shader.SetUniformLocation(&i, SCALAR_INT, 1, "light_id");
    shader.SetUniformLocation(camera->projection().data(), MATRIX4x4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), MATRIX4x4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), VECTOR3, 1, "cameraPos");

    int max_light_num = 4;
    int light_num = std::min<int>(max_light_num, scene->getLights().size());
    shader.SetUniformLocation(&light_num, SCALAR_INT, 1, "light_num");
    for (auto &light : scene->getLights()) {
        if (i >= max_light_num)
            break;
        LightType light_type = light->type();
        shader.SetUniformLocation(&light_type, SCALAR_INT, 1, utils::format("lights[{}].type", i));
        if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            shader.SetUniformLocation(dl->direction().data(), VECTOR3, 1, utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(dl->radiance().data(), VECTOR3, 1, utils::format("lights[{}].radiance", i));
        } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            shader.SetUniformLocation(sl->position().data(), VECTOR3, 1, utils::format("lights[{}].position", i));
            shader.SetUniformLocation(sl->direction().data(), VECTOR3, 1, utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(sl->intensity().data(), VECTOR3, 1, utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&sl->inner(), SCALAR_FLOAT, 1, utils::format("lights[{}].cutoff", i));
            shader.SetUniformLocation(&sl->outer(), SCALAR_FLOAT, 1, utils::format("lights[{}].outer_cutoff", i));
            shader.SetUniformLocation(&sl->attenuation().constant, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&sl->attenuation().linear, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&sl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].quadratic", i));
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation(pl->position().data(), VECTOR3, 1, utils::format("lights[{}].position", i));
            shader.SetUniformLocation(pl->intensity().data(), VECTOR3, 1, utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&pl->attenuation().constant, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&pl->attenuation().linear, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&pl->attenuation().quadratic, SCALAR_FLOAT, 1,
                                      utils::format("lights[{}].quadratic", i));
        }
        ++i;
    }
}

void ForwardPass::renderBatch(const DrawBatch &batch) {
    const Material *material = batch.key.material;
    if (!material)
        return;

    Shader &shader = resolveShader(material);
    shader.shaderBind();

    setupSceneUniforms(shader);
    material->loadUniformData(shader);

    if (batch.emitter && !batch.emitter->empty() && batch.instance_bos) {
        std::vector<ShaderInput> inputs(4);
        inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
        inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Normal), 1, 1};
        inputs[2] = ShaderInput{VertexAttrTag(VertexAttrTag::UV2), 2, 1};
        for (u32 id = 0; id < batch.instance_bos->size(); ++id) {
            inputs[3] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 3, 4};
            batch.emitter->bindVertexAttrs(shader.getProgramID(), inputs);
            batch.emitter->drawCall(batch.draw_mode, batch.instance_count);
        }
    }

    shader.shaderRelease();
}

} // namespace render
} // namespace vernon
