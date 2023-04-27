#ifndef RENDER_H
#define RENDER_H

#include <any>
#include <cxxabi.h>
#include <eigen3/Eigen/Eigen>

#include "Shader.h"
#include "geometry/mesh/gbuffer.h"
#include "reflection/reflection.h"
#include "render/prt.h"
#include "utils/graph.h"

namespace Vernon {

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

class Scene;

enum RenderStatus { RENDER_ENABLE, RENDER_DISABLE, RENDER_SUSPEND };

class RenderPass {
public:
    RenderPass(Scene *scene_ = nullptr);
    void setScene(Scene *scene_) { scene = scene_; }
    void attachShader(const std::string &vert, const std::string &frag);
    void allocateVertexBuffer(int vertex_size, int size_per_vertex);
    void allocateElementBuffer(int elem_size);
    void commitToVertexBuffer(int slot_id, const UniformAttribute &attr);
    void addAttribute(const UniformAttribute &attr);
    void deleteAttribute(const std::string &name);
    void commitToElementBuffer(int slot_id, int value);
    virtual void render(int primitive_type);
    virtual void resourceRelease();
    virtual ~RenderPass() {}

protected:
    Scene *scene;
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
    EnvironmentPass(Scene *scene_ = nullptr);
    void render(int primitive_type) override;

private:
    std::vector<int> center_lines_element_id;
    std::vector<float> lines_buffer;
    std::vector<int> lines_element_id;
};

class CubeMapEnvironmentPass : public RenderPass {
public:
    CubeMapEnvironmentPass(const std::vector<std::string> &paths, Scene *scene_ = nullptr);
    void setCubeMap(const std::vector<std::string> &paths);
    void render(int primitive_type) override;

protected:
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

class CascadedShadowMapPass : public RenderPass {
public:
    CascadedShadowMapPass(int width, int height, Scene *scene_ = nullptr, int slice = 1);
    void render(int primitive_type) override;
    GLuint getShadowTexture(int slice_id) { return shadow_texture[slice_id]; }

protected:
    int resolution_width;
    int resolution_height;
    int cascaded_slice;
    GLuint shadowmap_framebuffer;
    std::vector<GLuint> shadow_texture;
};

class GBufferPass : public RenderPass {
public:
    GBufferPass(GLuint shadow_tex, Scene *scene_ = nullptr);
    GBufferPass(int width, int height, GLuint shadow_tex, Scene *scene_ = nullptr);
    void render(int primitive_type) override;
    GBuffer &getGbuffer() { return gbuffer; }

protected:
    int resolution_width;
    int resolution_height;
    GLuint shadow_texture;
    GLuint gbuffer_framebuffer;
    GBuffer gbuffer;
};

class CustomedRenderPass : public RenderPass {
public:
    CustomedRenderPass(Scene *scene_ = nullptr) : RenderPass(scene_) {}
    void render(int primitive_type) override;
    std::function<void()> render_func;

protected:
    GLuint VAO;
    GLuint VBO;
    GLuint VEO;
    std::vector<float> render_buffer;
};

template <typename... Args> class RenderPassFactory {
public:
    static RenderPassFactory &instance() {
        static RenderPassFactory factory;
        return factory;
    }
    void *getObject(const std::string &cls_name, Args &&...args) {
        if (construct_func_map.find(cls_name) == construct_func_map.end())
            return nullptr;
        return construct_func_map[cls_name](std::forward<Args>(args)...);
    }
    void registerClass(const std::string &cls_name, std::function<void *(Args &&...)> func) {
        construct_func_map[cls_name] = func;
    }

private:
    RenderPassFactory() {}
    std::unordered_map<std::string, std::function<void *(Args &&...)>> construct_func_map;
};

template <typename T, typename... Args> class RenderPassCreator {
public:
    struct RegisterHelper {
        RegisterHelper() {
            //            char* demangle_name = nullptr;
            //            std::string type_name;
            //#ifdef __GNUC__
            //            demangle_name = abi::__cxa_demangle(typeid(T).name(), nullptr, nullptr, nullptr);
            //#else
            //            demangle_name = abi::__cxa_demangle(typeid(T).name(), nullptr, nullptr, nullptr);
            //#endif
            //            if (demangle_name)
            //            {
            //                type_name = demangle_name;
            //                free(demangle_name);
            //            }
            RenderPassFactory<Args...>::instance().registerClass(typeid(T).name(), constructObject);
        }
        inline void do_nothing() {}
    };
    static T *constructObject(Args &&...args) { return new T(std::forward<Args>(args)...); }

private:
    RegisterHelper cls_register;
};

void registerRenderPasses();

class RenderGraph {
public:
    RenderGraph();
    void setFixedThreadNumber(int thread_num);
    template <typename T, typename... Args> T *buildPass(Args &&...args) {
        T *pass = (T *)RenderPassFactory<Args...>::instance().getObject(typeid(T).name(), std::forward<Args>(args)...);
        if (pass == nullptr) {
            printf("not find render pass\n");
            return nullptr;
        }
        render_passes.emplace_back(pass);
        return pass;
    }
    void clear();
    void finalize();
    void render();
    ~RenderGraph();

protected:
    int thread_num;
    std::list<int> sequence;
    std::vector<RenderPass *> render_passes;
    Graph render_graph;
};

class PolygonMesh;

class MeshRenderPass : public RenderPass {
public:
    MeshRenderPass(PolygonMesh *obj_, Scene *scene_ = nullptr) : RenderPass(scene_), obj(obj_) {}
    void prepareRenderBuffer();

protected:
    PolygonMesh *obj;
    GLuint VAO;
    GLuint VBO;
    GLuint VEO;
    std::vector<float> render_buffer;
};

class MeshFaceRenderPass : public MeshRenderPass {
public:
    MeshFaceRenderPass(PolygonMesh *obj_, GLuint shadow_id, Scene *scene_ = nullptr);
    void render(int primitive_type) override;

protected:
    GLuint shadow_texture;
};

class ScreenSpaceReflectionPass : public MeshRenderPass {
public:
    ScreenSpaceReflectionPass(PolygonMesh *obj_, GBuffer gbuffer_, Scene *scene_ = nullptr);
    void render(int primitive_type) override;

protected:
    GBuffer gbuffer;
};

class MeshVertexRenderPass : public MeshRenderPass {
public:
    MeshVertexRenderPass(PolygonMesh *obj, Scene *scene_ = nullptr);
    void render(int primitive_type) override;
};

class MeshEdgeRenderPass : public MeshRenderPass {
public:
    MeshEdgeRenderPass(PolygonMesh *obj, Scene *scene_ = nullptr);
    void render(int primitive_type) override;
};

class MeshNormalRenderPass : public MeshRenderPass {
public:
    MeshNormalRenderPass(PolygonMesh *obj, Scene *scene_ = nullptr);
    void render(int primitive_type) override;
};

class ForwardRenderPass : public RenderPass {
public:
    ForwardRenderPass(Scene *scene_ = nullptr);
    ForwardRenderPass(GBuffer &buffer, Scene *scene_ = nullptr);
    void render(int primitive_type) override;

protected:
    int resolution_width;
    int resolution_height;
    GBuffer gbuffer;
    RenderGraph sub_graph;
};

class DeferredRenderPass : public RenderPass {
public:
    DeferredRenderPass();
    void render(int primitive_type) override;
};

} // namespace Vernon

#endif
