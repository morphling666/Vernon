#ifndef RENDER_H
#define RENDER_H

#include "gbuffer.h"
#include "program/program_binding.h"
#include "shader.h"
#include "utils/module.h"

#include <any>

namespace vernon {

class Scene;
class Camera;

namespace render {

struct RenderContext {
    Scene *scene{nullptr};
    Camera *camera{nullptr};
};

class RenderPass : public utils::Module {
public:
    template <typename... InputT>
    RenderPass(std::string name, const InputT &...inputs) : utils::Module(inputs...), _name(std::move(name)) {
        prolog = []() {};
        epilog = []() {};
    }
    const std::string &name() const { return _name; }
    static void renderQuad();
    virtual void update() {}
    virtual void render();
    virtual ~RenderPass() {}
    // customized action before render()
    std::function<void()> prolog;
    // customized action after render() finish
    std::function<void()> epilog;

protected:
    std::string _name;
};

class ObjectRenderPass : public RenderPass {
public:
    ObjectRenderPass(std::string name) : RenderPass(std::move(name)) {}
};

class EnvironmentPass : public RenderPass {
public:
    EnvironmentPass(RenderContext *ctx);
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

class CustomedRenderPass : public RenderPass {
public:
    CustomedRenderPass() : RenderPass("Customized Pass") {}
    void render() override;
    std::function<void()> render_func;
};

} // namespace render
} // namespace vernon

#endif
