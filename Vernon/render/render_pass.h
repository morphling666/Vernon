#ifndef RENDER_H
#define RENDER_H

#include "gbuffer.h"
#include "reflection/reflection.h"
#include "render/prt.h"
#include "shader.h"
#include "utils/module.h"

#include <any>
#include <eigen3/Eigen/Eigen>

namespace Vernon {

class Scene;
class Camera;

namespace Render {

struct Sampler2D {
    Sampler2D() { sampler = -1; }
    Sampler2D(const std::string &path);
    Sampler2D(const Sampler2D &s) {
        tex_name = s.tex_name;
        sampler = s.sampler;
        texture = s.texture;
    }
    Sampler2D &operator=(const Sampler2D &s) {
        sampler = s.sampler;
        tex_name = s.tex_name;
        texture = s.texture;
        return *this;
    }
    void generateSamplerID(Shader &shader) { sampler = shader.allocateSamplerID(); }
    int sampler;
    Texture2D texture;
    std::string tex_name;
};

struct UniformAttribute {
    UniformAttribute();
    UniformAttribute(UniformType type, int count, void *ptr);
    UniformAttribute(const UniformAttribute &attr);
    UniformAttribute &operator=(const UniformAttribute &attr);
    UniformType type;
    int count;
    void *ptr;
    std::any value;
    std::string name;
};

struct RenderContext {
    Scene *scene;
    Camera *camera;
};

class RenderPass : public Utils::EventBundle, public Utils::Module {
public:
    template <typename... InputT>
    RenderPass(std::string name, const InputT &...inputs) : Utils::Module(inputs...), _name(std::move(name)) {
        prolog = []() {};
        epilog = []() {};
    }
    const std::string &name() const { return _name; }
    static void renderQuad();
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
    CubeMapEnvironmentPass(RenderContext *ctx, const std::array<std::string, 6> &paths);
    void setCubeMap(const std::array<std::string, 6> &paths);
    void render() override;

protected:
    Shader shader;
    RenderContext *context;
    TextureCubeMap texture;
    PrecomputedRadianceTransfer prt;
    std::vector<float> light_coeff;
    std::pair<int, int> env_wh;
    std::vector<Eigen::Vector3f> env_pixels;
    GLfloat skyboxVertices[108] = {// posx
                                   1.0f, -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                   1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
                                   // negx
                                   -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f,
                                   -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                                   // posy
                                   -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, -1.0f,
                                   1.0f, 1.0f, -1.0f, 1.0f, -1.0f,
                                   // negy
                                   -1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
                                   -1.0f, -1.0f, 1.0f, 1.0f, -1.0f, 1.0f,
                                   // posz
                                   -1.0f, -1.0f, 1.0f, -1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f,
                                   -1.0f, 1.0f, -1.0f, -1.0f, 1.0f,
                                   // negz
                                   -1.0f, 1.0f, -1.0f, -1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f, -1.0f,
                                   1.0f, 1.0f, -1.0f, -1.0f, 1.0f, -1.0f};
};

class CustomedRenderPass : public RenderPass {
public:
    CustomedRenderPass() : RenderPass("Customized Pass") {}
    void render() override;
    std::function<void()> render_func;
};

} // namespace Render

CLASS_REFLECTION(Render::Sampler2D)
FIELD_BEGIN(Sampler2D)
FIELD(tex_name, Render::Sampler2D, PROPERTY("Img Panel", "IMG (*.jpg *.jpeg *.png)"), PROPERTY("Hint", "texture path"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

} // namespace Vernon

#endif
