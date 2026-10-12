#pragma once
#ifndef MESH_RENDER_H
#define MESH_RENDER_H

#include "geometry/volume_mesh/polygon_mesh.h"
#include "render/shader/shader.h"
#include "render_pass.h"

#include <functional>

#define ENABLE_COORD 0x00000001
#define ENABLE_FACE 0x00000002
#define ENABLE_EDGE 0x00000004
#define ENABLE_NORMAL 0x00000008
#define ENABLE_VERTEX 0x00000010
#define ENABLE_GEODESIC 0x00000020

namespace vernon {
namespace render {

class MeshRenderPass : public ObjectRenderPass {
public:
    MeshRenderPass(RenderContext *ctx, geometry::PolygonMesh *mesh, int mode = ENABLE_FACE);

    void updateRenderInfo(int update_mode);
    void render() override;
    virtual void renderFace(Scene *scene);
    void renderFlattenFace(Scene *scene);
    void renderEdge(Scene *scene);
    void renderVertex(Scene *scene);
    void renderNormal(Scene *scene);
    void renderGeodesic(Scene *scene);
    void renderSilhouette(Scene *scene);
    void renderShadow();
    void hightlightVertices(std::unordered_set<int> &v_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void hightlightEdges(std::unordered_set<uint64_t> &e_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void hightlightFaces(std::unordered_set<int> &f_id, const Eigen::Vector3f &color, Scene *scene = nullptr);
    void setMVP(const Eigen::Matrix4f &MVP) { lightMVP = MVP; }
    void setShadowMap(u32 &tex) { shadow_map = tex; }
    void setRenderMode(int mode) { render_mode = mode; }
    void setGI(bool enable_gi) { globalIllumination = enable_gi; }
    void prepareRuntimeResource();
    void prepareFlattenRuntimeResource();
    std::unordered_map<std::string, std::vector<int>> &getTriangleIndexBuffer() { return triangle_index_buffer; }
    std::unordered_map<std::string, std::vector<int>> &getFlattenTriangleIndexBuffer() {
        return triangle_index_flatten_buffer;
    }
    u32 &vertexArrayBuffer() { return VAO; }
    u32 &dataBuffer() { return VBO; }
    std::function<void(Scene *)> render_face_func;

protected:
    void initShader();
    /// \brief find silhouette in mesh and write to silhouette buffer
    void findSilhouette(Scene *scene);
    void updateWholeMeshRenderInfo();
    geometry::PolygonMesh *mesh;
    RenderContext *context;
    Shader vertex_hightlight_shader;
    Shader edge_hightlight_shader;
    Shader face_hightlight_shader;
    u32 VAO;
    u32 VBO;
    Shader edge_shader;
    Shader vertex_shader;
    Shader GlobalIllumionShader;
    bool globalIllumination = false;

    int render_mode;
    u32 shadow_map;
    Eigen::Matrix4f lightMVP;
    std::vector<float> render_buffer;
    std::vector<float> flatten_render_buffer;
    // silhouette edges index
    std::vector<int> silhouette;
    // accelarate render, so we prepare vertex information and face index of mesh
    std::unordered_map<std::string, std::vector<int>> triangle_index_buffer;
    std::unordered_map<std::string, std::vector<int>> triangle_index_flatten_buffer;
};

} // namespace render
} // namespace vernon
#endif
