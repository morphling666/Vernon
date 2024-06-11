#pragma once
#ifndef MESH_RENDER_H
#define MESH_RENDER_H

#include "geometry/mesh/polygon_mesh.h"
#include "render_pass.h"

#include <functional>

#define ENABLE_COORD 0x00000001
#define ENABLE_FACE 0x00000002
#define ENABLE_EDGE 0x00000004
#define ENABLE_NORMAL 0x00000008
#define ENABLE_VERTEX 0x00000010
#define ENABLE_GEODESIC 0x00000020

namespace Vernon {
namespace Render {

struct RenderGroup {
    Shader edge_shader;
    Shader vertex_shader;
    std::shared_ptr<Material> material;
    // <mesh_name, MaterialGroup>
    std::unordered_map<std::string, MaterialGroup> group_info;
    std::vector<int> triangle_index_buffer;
    std::vector<int> triangle_index_flatten_buffer;
};

class UnifiedMeshRenderPass : public RenderPass {
    UnifiedMeshRenderPass(const std::string_view &name, int mode = ENABLE_FACE) : RenderPass(name), render_mode(mode) {}
    void commitMesh(std::shared_ptr<Geometry::PolygonMesh> &mesh) {}
    virtual void renderFace(Scene *scene);

protected:
    int render_mode;
    GLuint shadow_map;
    Eigen::Matrix4f lightMVP;
    GLuint VAO;
    GLuint VBO;
    std::unordered_map<std::string, std::shared_ptr<Geometry::PolygonMesh>> mesh_map;
    std::unordered_map<std::string, RenderGroup> render_groups;
};

class MeshRenderPass : public ObjectRenderPass {
public:
    MeshRenderPass(Geometry::PolygonMesh *mesh, int mode = ENABLE_FACE);
    MeshRenderPass(const std::string_view &name, Geometry::PolygonMesh *mesh, int mode = ENABLE_FACE);
    void updateRenderInfo(int update_mode);
    void render(Scene *scene) override;
    virtual void renderFace(Scene *scene);
    void renderFlattenFace(Scene *scene);
    void renderEdge(Scene *scene);
    void renderVertex(Scene *scene);
    void renderNormal(Scene *scene);
    void renderGeodesic(Scene *scene);
    void renderSilhouette(Scene *scene);
    void renderShadow();
    void renderGbuffer();
    void hightlightVertices(std::unordered_set<int> &v_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void hightlightEdges(std::unordered_set<uint64_t> &e_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void hightlightFaces(std::unordered_set<int> &f_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void setMVP(const Eigen::Matrix4f &MVP) { lightMVP = MVP; }
    void setGBuffer(GBuffer &buffer) { gbuffer = buffer; }
    void setShadowMap(GLuint &tex) { shadow_map = tex; }
    void setRenderMode(int mode) { render_mode = mode; }
    void setGI(bool enable_gi) { globalIllumination = enable_gi; }
    void prepareRuntimeResource();
    void prepareFlattenRuntimeResource();
    std::unordered_map<std::string, std::vector<int>> &getTriangleIndexBuffer() { return triangle_index_buffer; }
    std::unordered_map<std::string, std::vector<int>> &getFlattenTriangleIndexBuffer() {
        return triangle_index_flatten_buffer;
    }
    GLuint &vertexArrayBuffer() { return VAO; }
    GLuint &dataBuffer() { return VBO; }
    std::function<void(Scene *)> render_face_func;

protected:
    void initShader();
    /// \brief find silhouette in mesh and write to silhouette buffer
    void findSilhouette(Scene *scene);
    void updateWholeMeshRenderInfo();
    Geometry::PolygonMesh *mesh;
    Shader vertex_hightlight_shader;
    Shader edge_hightlight_shader;
    Shader face_hightlight_shader;
    GLuint VAO;
    GLuint VBO;
    Shader edge_shader;
    Shader vertex_shader;
    Shader GlobalIllumionShader;
    bool globalIllumination = false;

    int render_mode;
    GLuint shadow_map;
    Eigen::Matrix4f lightMVP;
    GBuffer gbuffer;
    std::vector<float> render_buffer;
    std::vector<float> flatten_render_buffer;
    // silhouette edges index
    std::vector<int> silhouette;
    // accelarate render, so we prepare vertex information and face index of mesh
    std::unordered_map<std::string, std::vector<int>> triangle_index_buffer;
    std::unordered_map<std::string, std::vector<int>> triangle_index_flatten_buffer;
};

class ScreenSpaceReflectionPass : public MeshRenderPass {
public:
    ScreenSpaceReflectionPass(const std::string_view &name, Geometry::PolygonMesh *mesh, GBuffer gbuffer_,
                              int mode = ENABLE_FACE);
    void renderFace(Scene *scene) override;

protected:
    Shader shader;
    GBuffer gbuffer;
};

} // namespace Render
} // namespace Vernon
#endif
