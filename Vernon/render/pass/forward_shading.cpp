#include "forward_shading.h"
#include "asset/asset_service.h"
#include "backends/OpenGL/opengl_impl.h"
#include "env.h"
#include "logger/logger.h"
#include "render/bone_buffer.h"
#include "render/shader/asset/shader_provider.h"
#include "scene/scene.h"

namespace vernon {
namespace render {
namespace {

ShaderLibrary &shaderLibrary() {
    auto provider = asset::AssetService::provider<ShaderProvider>();
    if (!provider) {
        VERNON_PANIC("Failed to query ShaderProvider: {}", provider.unwrap_err());
    }
    return provider.unwrap().get().library();
}

} // namespace

ForwardPass::ForwardPass(RenderContext *ctx, MeshPreProcessor *preprocessor, const utils::Port &light_mvp,
                         const utils::Port &shadow)
    : RenderPass("Forward Pass", light_mvp, shadow), context_(ctx), preprocessor_(preprocessor),
      lightMVP_(light_mvp.get<std::vector<Eigen::Matrix4f>>()),
      shadow_map_(shadow.get<std::vector<render::Texture2D>>()) {}

void ForwardPass::render() {
    for (const auto &batch : preprocessor_->opaqueDrawList()) {
        renderBatch(batch);
    }
    if (!preprocessor_->transparentDrawList().empty()) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        glDepthMask(GL_FALSE);
        for (const auto &batch : preprocessor_->transparentDrawList()) {
            renderBatch(batch);
        }
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
    }
}

Shader &ForwardPass::resolveShader(const Material *material, const ShaderFeatureSet &features) {
    auto &shader_lib = shaderLibrary();
    bool skin_mesh = shader_lib.hasFeature("EnableSkinMesh") && features.has(shader_lib.getFeatureId("EnableSkinMesh"));

    switch (material->kind()) {
    case MaterialKind::BlinnPhongMaterial:
        return *asset::AssetService::load<Shader>(skin_mesh ? "SkinMeshBlinnPhong" : "BlinnPhong").unwrap();
    case MaterialKind::PBRMaterial:
        return *asset::AssetService::load<Shader>(skin_mesh ? "SkinMeshPBR" : "PBR").unwrap();
    default:
        break;
    }
    return *asset::AssetService::load<Shader>(skin_mesh ? "SkinMeshBlinnPhong" : "BlinnPhong").unwrap();
}

void ForwardPass::setupSceneUniforms(Shader &shader) {
    Scene *scene = context_->scene;
    auto &camera = scene->getActiveCamera();

    if (lightMVP_) {
        shader.SetUniformLocation(lightMVP_->at(0).data(), UniformType::Matrix4, 1, "lightMVP");
    }
    if (shadow_map_) {
        int shadow_map_slice = shadow_map_->size();
        shader.SetUniformLocation(&shadow_map_slice, UniformType::Int, 1, "cascaded_level");
        for (int slice_id = 0; slice_id < shadow_map_slice; ++slice_id) {
            int shadow_map_sampler = shader.allocateSamplerID();
            shader.SetUniformLocation(&shadow_map_sampler, UniformType::Sampler2D, 1,
                                      utils::format("shadowMap[{}]", slice_id));
            shadow_map_->at(slice_id).bindTexture(GL_TEXTURE0 + shadow_map_sampler);
        }
    }

    int i = 0;
    shader.SetUniformLocation(&i, UniformType::Int, 1, "light_id");
    shader.SetUniformLocation(camera->projection().data(), UniformType::Matrix4, 1, "projection");
    shader.SetUniformLocation(camera->view().data(), UniformType::Matrix4, 1, "view");
    shader.SetUniformLocation(camera->position().data(), UniformType::Vector3, 1, "cameraPos");

    int max_light_num = 4;
    int light_num = std::min<int>(max_light_num, scene->getLights().size());
    shader.SetUniformLocation(&light_num, UniformType::Int, 1, "light_num");
    for (auto &light : scene->getLights()) {
        if (i >= max_light_num)
            break;
        LightType light_type = light->type();
        shader.SetUniformLocation(&light_type, UniformType::Int, 1, utils::format("lights[{}].type", i));
        if (auto dl = std::dynamic_pointer_cast<DirectionalLight>(light)) {
            shader.SetUniformLocation(dl->direction().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(dl->radiance().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].radiance", i));
        } else if (auto sl = std::dynamic_pointer_cast<SpotLight>(light)) {
            shader.SetUniformLocation(sl->position().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].position", i));
            shader.SetUniformLocation(sl->direction().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].direction", i));
            shader.SetUniformLocation(sl->intensity().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&sl->inner(), UniformType::Float, 1, utils::format("lights[{}].cutoff", i));
            shader.SetUniformLocation(&sl->outer(), UniformType::Float, 1, utils::format("lights[{}].outer_cutoff", i));
            shader.SetUniformLocation(&sl->attenuation().constant, UniformType::Float, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&sl->attenuation().linear, UniformType::Float, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&sl->attenuation().quadratic, UniformType::Float, 1,
                                      utils::format("lights[{}].quadratic", i));
        } else if (auto pl = std::dynamic_pointer_cast<PointLight>(light)) {
            shader.SetUniformLocation(pl->position().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].position", i));
            shader.SetUniformLocation(pl->intensity().data(), UniformType::Vector3, 1,
                                      utils::format("lights[{}].intensity", i));
            shader.SetUniformLocation(&pl->attenuation().constant, UniformType::Float, 1,
                                      utils::format("lights[{}].constant", i));
            shader.SetUniformLocation(&pl->attenuation().linear, UniformType::Float, 1,
                                      utils::format("lights[{}].linear", i));
            shader.SetUniformLocation(&pl->attenuation().quadratic, UniformType::Float, 1,
                                      utils::format("lights[{}].quadratic", i));
        }
        ++i;
    }
}

void ForwardPass::renderBatch(const DrawBatch &batch) {
    const Material *material = batch.key.material;
    if (!material)
        return;

    Shader &shader = resolveShader(material, batch.key.features);
    shader.shaderBind();

    setupSceneUniforms(shader);
    material->loadUniformData(shader);

    auto &shader_lib = shaderLibrary();
    bool skin_mesh =
        shader_lib.hasFeature("EnableSkinMesh") && batch.key.features.has(shader_lib.getFeatureId("EnableSkinMesh"));

    if (skin_mesh && batch.key.bone_buffer) {
        batch.key.bone_buffer->bind(shader);
    }

    if (batch.emitter && !batch.emitter->empty() && batch.instance_bos) {
        if (skin_mesh) {
            // skin_mesh.vert layout: pos(0), normal(1), uv(2), weight(3), jointId(4), transform(5)
            std::vector<ShaderInput> inputs(6);
            inputs[0] = ShaderInput{VertexAttrTag(VertexAttrTag::Position), 0, 1};
            inputs[1] = ShaderInput{VertexAttrTag(VertexAttrTag::Normal), 1, 1};
            inputs[2] = ShaderInput{VertexAttrTag(VertexAttrTag::UV2), 2, 1};
            inputs[3] = ShaderInput{VertexAttrTag(VertexAttrTag::JointWeight), 3, 1};
            inputs[4] = ShaderInput{VertexAttrTag(VertexAttrTag::JointIndex), 4, 1};
            for (u32 id = 0; id < batch.instance_bos->size(); ++id) {
                inputs[5] = ShaderInput{VertexAttrTag(VertexAttrTag::Transform, id), 5, 4};
                batch.emitter->bindVertexAttrs(shader.getProgramID(), inputs);
                batch.emitter->drawCall(batch.draw_mode, batch.instance_count);
            }
        } else {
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
    }

    shader.shaderRelease();
}

} // namespace render
} // namespace vernon
