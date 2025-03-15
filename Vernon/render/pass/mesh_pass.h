#ifndef MESH_PASS_H
#define MESH_PASS_H

#include "render/material/material.h"
#include "render/render_graph.h"

namespace vernon {

class Object;

namespace render {

struct RenderGroup {
    void prepareRuntimeResource();
    void releaseRuntimeResource();
    void setShadowMap(const std::vector<Texture2D> &texture);
    void setLightVP(const std::vector<Eigen::Matrix4f> &lightVP);
    void render(RenderContext *ctx);
    void renderShadowMap(RenderContext *ctx);
    void addGroup(geometry::PolygonMesh *mesh, const geometry::MaterialGroup &mg);
    void updateGroup(geometry::PolygonMesh *mesh, const geometry::MaterialGroup &mg, int mask);
    void removeGroup(geometry::PolygonMesh *mesh, const geometry::MaterialGroup &mg);
    ~RenderGroup();
    Shader edge_shader;
    Shader vertex_shader;
    GLuint VAO;
    GLuint VBO;
    GLuint EBO;
    float transparency;
    size_t unique_vertex_idx = 0;
    std::shared_ptr<Material> material;
    std::vector<int> triangle_index_buffer;
    std::vector<float> render_buffer;
    std::unordered_map<geometry::PolygonMesh *, std::unordered_map<int, size_t>> vertex_id_to_unique_id;
    std::vector<Eigen::Matrix4f> lightMVP;
    std::vector<render::Texture2D> shadow_map;
};

/// \brief surface mesh render pass which will combine same material and batch draw call
class SurfaceMeshPass : public RenderPass {
public:
    enum MaterialGroupType { OpaqueGroup = 0, TransparentGroup = 1 };
    SurfaceMeshPass(RenderContext *ctx);
    void setShadowMap(const std::vector<Texture2D> &texture);
    void setLightVP(const std::vector<Eigen::Matrix4f> &lightVP);
    std::unordered_map<render::MaterialId, RenderGroup> &opaqueGroups() { return opaque_groups; }
    std::unordered_map<render::MaterialId, RenderGroup> &transparentGroups() { return transparent_groups; }
    void transparentGroupsUpdate();

    void addObject(Object *object);
    void updateObject(Object *object);
    void removeObject(Object *object);

    void addSurfaceMesh(geometry::PolygonMesh *mesh);
    void updateSurfaceMesh(geometry::PolygonMesh *mesh);
    void removeSurfaceMesh(geometry::PolygonMesh *mesh);

    void update() override;
    void render() override;
    void renderShadowMap();

protected:
    // std::vector<std::shared_ptr<geometry::Object>> culled_objects;
    std::unordered_map<geometry::PolygonMesh *, bool> transparent_group;
    // { material_name: { mesh_name: face_set } }
    std::unordered_map<render::MaterialId, RenderGroup> opaque_groups;
    std::unordered_map<render::MaterialId, RenderGroup> transparent_groups;
    std::unordered_map<render::MaterialId, std::unordered_map<int, RenderGroup>> material_groups;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, render::MaterialId> sorted_transparent_groups;
    RenderContext *context;
};

} // namespace render
} // namespace vernon

#endif