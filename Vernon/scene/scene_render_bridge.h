#ifndef VERNON_SCENE_RENDER_BRIDGE_H
#define VERNON_SCENE_RENDER_BRIDGE_H

#include "geometry/surface_mesh/skin.h"
#include "render/camera.h"
#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"
#include "scene/scene.h"

#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

/// Mirrors the mesh components of a `Scene` into the tables a `render::FrameGraph` draws: a geometry per surface mesh
/// with a section per non-empty mesh group in name order (skinned when its groups carry joint influences), a proxy per
/// component placed by its `model()` and posed by its skin, and a material instance row per distinct material. Scene
/// and component events only mark what changed; `synchronize` applies it. The scene must outlive the bridge.
class SceneRenderBridge : public utils::EventBundle {
public:
    explicit SceneRenderBridge(Scene &scene);

    /// Applies the scene's changes since the previous call.
    Result<Unit, std::string> synchronize();

    /// The frame graph drawing it must be the only consumer of its deltas.
    render::RenderScene &renderScene() { return proxies_; }
    const render::GeometryTable &geometry() const { return geometry_; }
    const render::MaterialInstanceTable &materials() const { return materials_; }
    /// The proxy of a component, as of the last `synchronize`.
    Option<render::RenderProxyHandle> proxy(const Primitive3f *component) const;
    /// From the next `synchronize` on, the proxies of the components of `objects` and of their descendants are
    /// Selected and all others are not.
    void setSelection(const std::vector<Object *> &objects);
    /// The object whose component the frame drew where it wrote `object_id` into `FrameGraph::objectIds()`. A slot
    /// reused since that frame resolves to its new holder, as of the last `synchronize`.
    Option<Object *> objectAt(u32 object_id) const;

    /// Checks the tables, and that the reference counts of meshes and materials match the components and sections
    /// that hold them.
    Result<Unit, std::string> validate() const;

private:
    struct MeshEntry {
        // Held so that the address keying this entry cannot be reused while the entry lives.
        std::shared_ptr<const geometry::SurfaceMesh> mesh;
        // None while the mesh has no triangles.
        Option<render::GeometryHandle> geometry;
        // Mesh groups in section order.
        std::vector<std::string> groups;
        u64 revision{};
        usize users{};
        bool dirty{true};
    };
    struct MaterialEntry {
        render::MaterialInstanceHandle handle;
        usize users{};
    };
    /// What a component holds in the tables; components leaving the scene hand it over until the next synchronize.
    struct Holdings {
        const geometry::SurfaceMesh *mesh{nullptr};
        Option<render::RenderProxyHandle> proxy;
        // Content keys of the section materials, in section order.
        std::vector<std::string> materials;
    };
    struct SectionMaterial {
        std::string key;
        render::MaterialInstanceTable::Instance instance;
    };
    struct ComponentEntry {
        const Primitive3f *component{nullptr};
        // The object whose geometry components hold it.
        Object *owner{nullptr};
        std::function<std::shared_ptr<const geometry::SurfaceMesh>()> mesh;
        std::function<const SkinComponent *()> skin;
        const GroupMaterials *materials{nullptr};
        Holdings holdings;
        // The pose the proxy shows; null unless its geometry is skinned.
        std::shared_ptr<const render::SkinPose> pose;
        // The materials of the mesh entry's groups, resolved when they or the groups last changed.
        std::vector<SectionMaterial> sections;
        // The revision of the mesh entry the proxy's geometry was last set from.
        u64 mesh_revision{};
        // The revision of the mesh entry `sections` was resolved for.
        u64 sections_revision{};
        bool geometry_dirty{false};
        bool materials_dirty{true};
        bool transform_dirty{false};
    };

    void addObject(Object *object);
    void removeObject(Object *object);
    template <typename Component> void addComponent(Component *component, Object *owner);
    void removeComponent(Primitive3f *component);

    Result<Unit, std::string> release(const Holdings &holdings);
    void acquireMesh(const std::shared_ptr<const geometry::SurfaceMesh> &mesh);
    Result<Unit, std::string> releaseMesh(const geometry::SurfaceMesh *mesh);
    Result<Unit, std::string> rebuildMeshes(std::vector<render::GeometryHandle> &emptied);
    /// The material of each of `mesh`'s groups that `entry`'s component assigns, or the default one.
    Result<std::vector<SectionMaterial>, std::string> resolveSections(const ComponentEntry &entry,
                                                                      const MeshEntry &mesh);
    Result<Unit, std::string> acquireMaterial(const SectionMaterial &material);
    Result<Unit, std::string> releaseMaterial(const std::string &key);
    Result<Unit, std::string> synchronizeComponent(ComponentEntry &entry, const MeshEntry *mesh,
                                                   const std::vector<SectionMaterial> &sections);
    /// The pose `entry`'s skinned geometry shows now: its skin's joints, or the bind pose without a skin. The previous
    /// pose object when nothing moved, so an unchanged pose uploads nothing.
    Result<std::shared_ptr<const render::SkinPose>, std::string> currentPose(const ComponentEntry &entry,
                                                                             const render::Geometry &geometry) const;
    /// The flags of `component`'s proxy under the current selection.
    render::ProxyFlags proxyFlags(const Primitive3f &component) const;

    render::RenderScene proxies_;
    render::GeometryTable geometry_;
    render::MaterialInstanceTable materials_;
    std::unordered_map<const Primitive3f *, ComponentEntry> components_;
    std::unordered_map<const geometry::SurfaceMesh *, MeshEntry> meshes_;
    std::unordered_map<std::string, MaterialEntry> material_rows_;
    // Loaded on first use.
    MaterialRef default_material_;
    std::vector<Holdings> retired_;
    std::unordered_set<const utils::Transform3f *> selection_;
};

/// The camera's view. Matrices are camera-relative, so the camera's translation moves into `FrameView::position`.
render::FrameView frameView(Camera &camera);
/// The direction and radiance of the scene's first directional light; everything else keeps its default.
render::FrameLighting frameLighting(Scene &scene);

} // namespace vernon

#endif
