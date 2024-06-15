#ifndef MESH_PASS_H
#define MESH_PASS_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

struct RenderGroup {
    void prepareRuntimeResource();
    Shader edge_shader;
    Shader vertex_shader;
    std::shared_ptr<Material> material;
    // <mesh_name, MaterialGroup>
    std::unordered_map<std::string, MaterialGroup> group_info;
    std::vector<int> triangle_index_buffer;
    std::vector<int> triangle_index_flatten_buffer;
    std::vector<float> render_buffer;
    GLuint VAO;
    GLuint VBO;
};

struct UnifiedMaterialGroup {
    std::shared_ptr<Material> material;
    // {object name, {group name: mesh_group}}
    std::unordered_map<Geometry::PolygonMesh *, std::unordered_set<MeshGroup *>> mesh_groups;
};

/// \brief unified surface mesh render pass which will combine same material and batch draw call
class UnifiedSurfaceMeshPass : public RenderPass {
public:
    UnifiedSurfaceMeshPass(RenderContext *ctx);
    void update();
    void render();

protected:
    // std::vector<std::shared_ptr<Geometry::Object>> culled_objects;
    // { material_name: { mesh_name: face_set } }
    std::unordered_map<std::string, std::unordered_map<std::string, MaterialGroup>> material_groups;
    std::vector<RenderGroup> render_groups;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, RenderGroup> sorted_groups;

    Texture2D shadow_map;
    // only use one light MVP to avoid two much lights shadow map
    Eigen::Matrix4f lightMVP;
    RenderContext *context;
};

} // namespace Render
} // namespace Vernon

#endif