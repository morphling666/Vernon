#ifndef RENDER_H
#define RENDER_H

#include <any>
#include <eigen3/Eigen/Eigen>

#include "Shader.h"
#include "geometry/mesh/gbuffer.h"
#include "reflection/reflection.h"
#include "render/prt.h"
#include "utils/graph.h"

namespace Vernon {

struct Sampler2D {
    Sampler2D() {
        sampler = -1;
        tex_id = -1;
    }
    Sampler2D(const std::string &path);
    Sampler2D(const Sampler2D &s) {
        tex_name = s.tex_name;
        sampler = s.sampler;
        tex_id = s.tex_id;
    }
    Sampler2D &operator=(const Sampler2D &s) {
        sampler = s.sampler;
        tex_name = s.tex_name;
        tex_id = s.tex_id;
        return *this;
    }
    void generateSamplerID(Shader &shader) { sampler = shader.allocateSamplerID(); }
    int sampler;
    int tex_id;
    std::string tex_name;
};

CLASS_REFLECTION(Sampler2D)
FIELD_BEGIN(Sampler2D, "Sampler2D")
FIELD(tex_name, Sampler2D, PROPERTY("Img Panel", "IMG (*.jpg *.jpeg *.png)"), PROPERTY("Hint", "texture path"))
FIELD_END
REGISTER_TO_F(ClassFactory)
CLASS_REFLECTION_END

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

class RenderPass {
public:
    RenderPass();
    void attachShader(const std::string &vert, const std::string &frag);
    void allocateVertexBuffer(int vertex_size, int size_per_vertex);
    void allocateElementBuffer(int elem_size);
    void commitToVertexBuffer(int slot_id, const UniformAttribute &attr);
    void addAttribute(const UniformAttribute &attr);
    void deleteAttribute(const std::string &name);
    void commitToElementBuffer(int slot_id, int value);
    virtual void render(int primitive_type);
    virtual void resourceRelease();

protected:
    Shader shader;
    std::unordered_map<std::string, UniformAttribute> uniform_attribute;
    std::vector<VertexAttribute> vertex_attribute;
    std::vector<float> vertex_buffer;
    std::vector<int> element_buffer;
    int vertex_num;
    int num_per_vertex;
    RenderStatus status;
    std::string node_name;
    int index;
};

class EnvironmentPass : public RenderPass {
public:
    EnvironmentPass();
    void render(int primitive_type) override;

protected:
    PrecomputedRadianceTransfer prt;
    std::vector<float> light_coeff;
    // std::unordered_map<Object *, std::unordered_map<int, std::vector<float>>> light_transport_coeff;
};

class CubeMapEnvironmentPass : public EnvironmentPass {
public:
    CubeMapEnvironmentPass();
    void setCubeMap(const std::vector<std::string> &paths);
    void render(int primitive_type) override;

protected:
    GLuint envTextureId;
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

class CascadedShadowMapPass : public RenderPass {
public:
    CascadedShadowMapPass(int slice = 1);
    void render(int primitive_type) override;

protected:
    int cascaded_slice;
    int resolution_width;
    int resolution_height;
    GLuint shadowmap_framebuffer;
    std::vector<GLuint> shadow_texture;
};

class GBufferPass : RenderPass {
public:
    GBufferPass();
    void render(int primitive_type) override;

protected:
    int resolution_width;
    int resolution_height;
    GBuffer gbuffer;
};

class RenderGraph {
public:
    RenderGraph();
    void setFixedThreadNumber(int thread_num);
    void build_pass(RenderPass *pass);
    void render();

protected:
    int thread_num;
    Graph render_graph;
};

class MeshFaceRenderPass : public RenderPass {
public:
    MeshFaceRenderPass();
    void render(int primitive_type) override;
};

class ForwardRenderPass : public RenderPass {
public:
    ForwardRenderPass();
    void render(int primitive_type) override;

protected:
    int resolution_width;
    int resolution_height;
    RenderGraph sub_graph;
};

class DeferredRenderPass : public RenderPass {
public:
    DeferredRenderPass();
    void render(int primitive_type) override;
};

} // namespace Vernon

#endif
