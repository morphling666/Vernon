#ifndef MESH_PASS_H
#define MESH_PASS_H

#include "render/material/material.h"
#include "render/render_graph.h"

namespace Vernon {

class Object;

namespace Render {

struct RenderGroup {
    void prepareRuntimeResource();
    void releaseRuntimeResource();
    void setShadowMap(const std::vector<Texture2D> &texture);
    void setLightVP(const std::vector<Eigen::Matrix4f> &lightVP);
    void render(RenderContext *ctx);
    void renderShadowMap(RenderContext *ctx);
    void addGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg);
    void updateGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg, int mask);
    void removeGroup(Geometry::PolygonMesh *mesh, const Geometry::MaterialGroup &mg);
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
    std::unordered_map<Geometry::PolygonMesh *, std::unordered_map<int, size_t>> vertex_id_to_unique_id;
    std::vector<Eigen::Matrix4f> lightMVP;
    std::vector<Render::Texture2D> shadow_map;
};

/// \brief surface mesh render pass which will combine same material and batch draw call
class SurfaceMeshPass : public RenderPass {
public:
    enum MaterialGroupType { OpaqueGroup = 0, TransparentGroup = 1 };
    SurfaceMeshPass(RenderContext *ctx);
    void setShadowMap(const std::vector<Texture2D> &texture);
    void setLightVP(const std::vector<Eigen::Matrix4f> &lightVP);
    std::unordered_map<Render::MaterialId, RenderGroup> &opaqueGroups() { return opaque_groups; }
    std::unordered_map<Render::MaterialId, RenderGroup> &transparentGroups() { return transparent_groups; }
    void transparentGroupsUpdate();

    void addObject(Object *object);
    void updateObject(Object *object);
    void removeObject(Object *object);

    void addSurfaceMesh(Geometry::PolygonMesh *mesh);
    void updateSurfaceMesh(Geometry::PolygonMesh *mesh);
    void removeSurfaceMesh(Geometry::PolygonMesh *mesh);

    void update() override;
    void render(Scene *scene) override;
    void renderShadowMap();

protected:
    // std::vector<std::shared_ptr<Geometry::Object>> culled_objects;
    std::unordered_map<Geometry::PolygonMesh *, bool> transparent_group;
    // { material_name: { mesh_name: face_set } }
    std::unordered_map<Render::MaterialId, RenderGroup> opaque_groups;
    std::unordered_map<Render::MaterialId, RenderGroup> transparent_groups;
    std::unordered_map<Render::MaterialId, std::unordered_map<int, RenderGroup>> material_groups;
    // render opaque faces groups first, then transparent faces groups
    std::map<float, Render::MaterialId> sorted_transparent_groups;
    RenderContext *context;
};

} // namespace Render
} // namespace Vernon

#endif