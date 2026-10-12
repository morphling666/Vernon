#ifndef VERNON_RENDER_PASS_ENVIRONMENT_PASS_H
#define VERNON_RENDER_PASS_ENVIRONMENT_PASS_H

#include "program/core/program_binding.h"
#include "render/render_pass.h"
#include "render/renderer.h"
#include "render/shader/shader.h"

namespace vernon::render {

class EnvironmentPass : public RenderPass {
public:
    explicit EnvironmentPass(RenderContext *ctx);
    void render() override;

private:
    Shader shader;
    RenderContext *context;
    std::vector<int> center_lines_element_id;
    std::vector<float> lines_buffer;
    std::vector<int> lines_element_id;
};

class CubeMapEnvironmentPass : public RenderPass {
public:
    CubeMapEnvironmentPass(RenderContext *ctx, TextureCubeMap cube_map);
    CubeMapEnvironmentPass(RenderContext *ctx, const std::string &asset_id);
    void setCubeMap(TextureCubeMap cube_map);
    Result<Unit, std::string> setCubeMap(const std::string &asset_id);
    void render() override;

private:
    void initializePipeline();
    Result<Unit, std::string> initializeBindings();
    Result<Unit, std::string> replaceCubeMap(TextureCubeMap cube_map);
    static constexpr const char *program_asset_id = "pipelines/cube_map";
    static constexpr u32 vertex_count = 36;
    static void requireBinding(Result<Unit, std::string> bound);

    std::shared_ptr<program::ProgramExecutable> program_;
    StreamBufferObject skybox_buffer_;
    RenderContext *context_;
    TextureCubeMap texture_;
    std::unique_ptr<program::ProgramBindingSet> bindings_;
};

} // namespace vernon::render

#endif
