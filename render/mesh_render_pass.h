#pragma once
#ifndef MESH_RENDER_H
#define MESH_RENDER_H

#include "geometry/mesh/polygon_mesh.h"
#include "render_pass.h"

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

class UnifiedMeshRenderPass: public RenderPass {
    UnifiedMeshRenderPass(const std::string_view &name, int mode = ENABLE_FACE) : RenderPass(name), render_mode(mode) {}
    void commitMesh(std::shared_ptr<Geometry::PolygonMesh> &mesh) {}
    virtual void renderFace(Scene *scene);
protected:
    void prepareRuntimeResource();
    void prepareFlattenRuntimeResource();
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
    void renderShadow(Scene *scene);
    void renderGbuffer(Scene *scene);

protected:
    void findSilhouette(Scene *scene);
    void updateWholeMeshRenderInfo();
    void prepareRuntimeResource();
    void prepareFlattenRuntimeResource();
    Geometry::PolygonMesh *mesh;
    int render_mode;
    GLuint shadow_map;
    GLuint VAO;
    GLuint VBO;
    Shader edge_shader;
    Shader vertex_shader;
    Eigen::Matrix4f lightMVP;
    std::vector<float> render_buffer;
    std::vector<float> flatten_render_buffer;
    // silhouette edges index
    std::vector<int> silhouette;
    std::unordered_map<std::string, std::vector<int>> triangle_index_buffer;
    std::unordered_map<std::string, std::vector<int>> triangle_index_flatten_buffer;
};

class ScreenSpaceReflectionPass : public MeshRenderPass {
public:
    ScreenSpaceReflectionPass(const std::string_view &name, Geometry::PolygonMesh *mesh, GBuffer gbuffer_,
                              int mode = ENABLE_FACE);
    void renderFace(Scene *scene) override;

protected:
    GBuffer gbuffer;
};

} // namespace Render
} // namespace Vernon
#endif
