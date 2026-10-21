#ifndef VERNON_SCENE_RENDER_BRIDGE_H
#define VERNON_SCENE_RENDER_BRIDGE_H

#include "render/camera.h"
#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"
#include "scene/scene.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

/// Mirrors the geometry components of a `Scene` into the tables a `render::FrameGraph` draws: a geometry per mesh or
/// terrain resource the components draw, following its revisions and writes, a proxy per component placed by its world
/// transform and posed by its skin, and a material instance row per distinct material. Component events mark materials
/// and transforms changed, and every `synchronize` compares each mesh with its resource, then applies what changed. The
/// scene must outlive the bridge.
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
    Option<render::RenderProxyHandle> proxy(const GeometryComponent *component) const;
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
        render::GeometryHandle geometry;
        // The registry revision and write count of the resource the geometry shows.
        u64 source_revision{};
        u64 source_writes{};
        // Advances with every change of the geometry, writes included, so proxies take its new bounds.
        u64 revision{};
        usize users{};
    };
    struct MaterialEntry {
        render::MaterialInstanceHandle handle;
        usize users{};
    };
    /// What a component holds in the tables; components leaving the scene hand it over until the next synchronize.
    struct Holdings {
        MeshHandle mesh;
        Option<render::RenderProxyHandle> proxy;
        // Content keys of the section materials, in section order.
        std::vector<std::string> materials;
    };
    struct SectionMaterial {
        std::string key;
        render::MaterialInstanceTable::Instance instance;
    };
    struct ComponentEntry {
        const GeometryComponent *component{nullptr};
        // The object whose geometry components hold it.
        Object *owner{nullptr};
        Holdings holdings;
        // The pose the proxy shows; null unless its geometry is skinned.
        std::shared_ptr<const render::SkinPose> pose;
        // The materials of the mesh's section slots, resolved when they or the slots last changed.
        std::vector<SectionMaterial> sections;
        // The mesh entry revision the proxy's geometry was last set from.
        u64 mesh_revision{};
        // The resource revision `sections` were resolved for; writes keep the slots.
        u64 sections_revision{};
        bool materials_dirty{true};
        bool transform_dirty{false};
    };

    void addObject(Object *object);
    void removeObject(Object *object);
    void addComponent(GeometryComponent *component, Object *owner);
    void removeComponent(GeometryComponent *component);

    Result<Unit, std::string> release(const Holdings &holdings);
    Result<Unit, std::string> acquireMesh(const MeshHandle &mesh);
    Result<Unit, std::string> releaseMesh(const MeshHandle &mesh);
    /// Brings each mesh entry's geometry to its resource's current revision and writes.
    Result<Unit, std::string> mirrorMeshes();
    /// The material `entry`'s component assigns each of `geometry`'s section slots, or the default one.
    Result<std::vector<SectionMaterial>, std::string> resolveSections(const ComponentEntry &entry,
                                                                      const render::Geometry &geometry);
    Result<Unit, std::string> acquireMaterial(const SectionMaterial &material);
    Result<Unit, std::string> releaseMaterial(const std::string &key);
    Result<Unit, std::string> synchronizeComponent(ComponentEntry &entry, const MeshEntry *mesh,
                                                   const std::vector<SectionMaterial> &sections);
    /// The pose `entry`'s skinned geometry shows now: its skin's joints, or the bind pose without a skin. The previous
    /// pose object when nothing moved, so an unchanged pose uploads nothing.
    Result<std::shared_ptr<const render::SkinPose>, std::string> currentPose(const ComponentEntry &entry,
                                                                             const render::Geometry &geometry) const;
    /// The flags of `component`'s proxy under the current selection.
    render::ProxyFlags proxyFlags(const GeometryComponent &component) const;

    render::RenderScene proxies_;
    render::GeometryTable geometry_;
    render::MaterialInstanceTable materials_;
    std::unordered_map<const GeometryComponent *, ComponentEntry> components_;
    std::unordered_map<MeshHandle, MeshEntry> meshes_;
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
