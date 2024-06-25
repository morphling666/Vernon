#ifndef RENDER_H
#define RENDER_H

#include "gbuffer.h"
#include "reflection/reflection.h"
#include "render/prt.h"
#include "shader.h"
#include "utils/resource.h"

#include <any>
#include <eigen3/Eigen/Eigen>

namespace Vernon {

class Scene;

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

struct VertexAttribute {
    size_t size;
    size_t offset;
};

enum RenderStatus { RENDER_ENABLE, RENDER_DISABLE, RENDER_SUSPEND };
typedef int RenderPassHandle;

class RenderContext : public Utils::DynmaicResource {};

class RenderPass {
public:
    RenderPass(const std::string_view &name);
    const std::string_view &name() const { return pass_name; }
    RenderPassHandle handle() const { return _handle; }
    RenderPassHandle &handle() { return _handle; }
    virtual void render(Scene *scene);
    virtual void update() {}
    virtual ~RenderPass() {}
    // customized action before render()
    std::function<void()> prolog;
    // customized action after render() finish
    std::function<void()> epilog;

protected:
    std::string_view pass_name;
    RenderPassHandle _handle;
};

class ObjectRenderPass : public RenderPass {
public:
    ObjectRenderPass(const std::string_view &name) : RenderPass(name) {}
};

class EnvironmentPass : public RenderPass {
public:
    EnvironmentPass(const std::string_view &name);
    void render(Scene *scene) override;

private:
    Shader shader;
    std::vector<int> center_lines_element_id;
    std::vector<float> lines_buffer;
    std::vector<int> lines_element_id;
};

class CubeMapEnvironmentPass : public RenderPass {
public:
    CubeMapEnvironmentPass(const std::string_view &name, const std::array<std::string, 6> &paths);
    void setCubeMap(const std::array<std::string, 6> &paths);
    void render(Scene *scene) override;

protected:
    Shader shader;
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

// class CascadedShadowMapPass : public RenderPass {
// public:
//     CascadedShadowMapPass(const std::string_view &name, int width, int height, int slice = 1);
//     void render(Scene *scene) override;
//     GLuint getShadowTexture(int slice_id) { return shadow_texture[slice_id]; }

// protected:
//     int resolution_width;
//     int resolution_height;
//     int cascaded_slice;
//     GLuint shadowmap_framebuffer;
//     Shader shader;
//     std::vector<GLuint> shadow_texture;
// };

class GBufferPass : public RenderPass {
public:
    GBufferPass(const std::string_view &name, GLuint shadow_tex);
    GBufferPass(const std::string_view &name, int width, int height, GLuint shadow_tex);
    void render(Scene *scene) override;
    GBuffer &getGbuffer() { return gbuffer; }

protected:
    int resolution_width;
    int resolution_height;
    GLuint shadow_texture;
    GLuint gbuffer_framebuffer;
    Shader shader;
    GBuffer gbuffer;
};

class CustomedRenderPass : public RenderPass {
public:
    CustomedRenderPass(const std::string_view &name) : RenderPass(name) {}
    void render(Scene *scene) override;
    std::function<void(Scene *)> render_func;

protected:
    GLuint VAO;
    GLuint VBO;
    GLuint VEO;
    std::vector<float> render_buffer;
};

class MeshRenderPass;

class ForwardRenderPass : public RenderPass {
public:
    ForwardRenderPass(const std::string_view &name);
    ForwardRenderPass(const std::string_view &name, GBuffer &buffer);
    void setRenderMode(Scene *scene, int mode);
    void setGI(bool enable_gi);
    void render(Scene *scene) override;

protected:
    int resolution_width;
    int resolution_height;
    GBuffer gbuffer;
    bool enableGlobalIllumination = false;
};

class DeferredRenderPass : public RenderPass {
public:
    DeferredRenderPass(const std::string_view &name);
    void render(Scene *scene) override;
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
