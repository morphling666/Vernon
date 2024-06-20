#ifndef MESH_PASS_H
#define MESH_PASS_H

#include "render/framebuffer.h"
#include "render/render_graph.h"

namespace Vernon {
namespace Render {

struct RenderGroup {
    void prepareRuntimeResource();
    void render(RenderContext *ctx);
    void addGroup(const std::shared_ptr<Geometry::PolygonMesh> &mesh, const MaterialGroup &mg);
    ~RenderGroup();
    Shader edge_shader;
    Shader vertex_shader;
    std::shared_ptr<Material> material;
    float transparency;
    size_t unique_vertex_idx = 0;
    std::vector<int> triangle_index_buffer;
    std::vector<float> render_buffer;
    GLuint VAO;
    GLuint VBO;
    GLuint EBO;
    Eigen::Matrix4f lightMVP;
    Render::Texture2D shadow_map;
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
    void render(Scene *scene) override;

protected:
    // std::vector<std::shared_ptr<Geometry::Object>> culled_objects;
    // { material_name: { mesh_name: face_set } }
    std::unordered_map<Render::MaterialId, RenderGroup> opaque_groups;
    std::unordered_map<Render::MaterialId, RenderGroup> transparent_groups;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, Render::MaterialId> sorted_transparent_groups;

    Texture2D shadow_map;
    // only use one light MVP to avoid two much lights shadow map
    Eigen::Matrix4f lightMVP;
    RenderContext *context;
};

} // namespace Render
} // namespace Vernon

#endif