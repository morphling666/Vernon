#ifndef VERNON_SCENE_RENDER_TABLES_H
#define VERNON_SCENE_RENDER_TABLES_H

#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"
#include "scene/render_proxies.h"
#include "world/world.h"

#include <string>
#include <unordered_map>
#include <unordered_set>

namespace vernon {

/// The tables a `render::FrameGraph` draws, mirroring a world one-to-one: a geometry row per mesh record, a material
/// instance row per material record and one for the default lit material, and a proxy per `DrawnProxy`. The world
/// must derive the proxies (`RenderProxies`) and outlive the tables.
class RenderTables {
public:
    /// What the tables mirror.
    using Source =
        world::Access<world::Reads<const MeshResource, const MaterialResource, const DrawnProxy, const UndrawnProxy>>;

    explicit RenderTables(world::World &world);
    RenderTables(const RenderTables &) = delete;
    RenderTables &operator=(const RenderTables &) = delete;

    /// Applies the changes to the world the tables were made from since the previous call; an error names a renderer
    /// that cannot draw.
    Result<Unit, std::string> synchronize(Source world);

    /// The frame graph drawing it must be the only consumer of its deltas.
    render::RenderScene &renderScene() { return proxies_; }
    const render::GeometryTable &geometry() const { return geometry_; }
    const render::MaterialInstanceTable &materials() const { return materials_; }
    /// The proxy of an entity's renderer, as of the last `synchronize`.
    Option<render::RenderProxyHandle> proxy(world::Entity entity) const;
    /// What the frame drew where it wrote `object_id` into `FrameGraph::objectIds()`: the entity and the index of the
    /// instance among its `MeshInstances`, 0 without them. An id reused since that frame resolves to its new holder, as
    /// of the last `synchronize`.
    struct Picked {
        world::Entity entity;
        u32 instance{};
    };
    Option<Picked> pick(u32 object_id) const;

    /// Checks the tables, the world's proxies, and that the rows and proxies match the world's records and proxies
    /// one-to-one, as of the last `synchronize`.
    Result<Unit, std::string> validate(world::World &world) const;

private:
    struct DrawnEntry {
        render::RenderProxyHandle handle;
        /// What the proxy was last set from.
        DrawnProxy drawn;
    };

    Result<Unit, std::string> mirrorMeshes(Source world, const world::Changes &changes,
                                           std::unordered_set<world::Entity> &reset);
    Result<Unit, std::string> mirrorMaterials(Source world, const world::Changes &changes);
    Result<Unit, std::string> mirrorProxies(Source world, const world::Changes &changes,
                                            const std::unordered_set<world::Entity> &reset);
    Result<Unit, std::string> removeRows(const world::Changes &meshes, const world::Changes &materials);
    /// The rows drawing each of a proxy's sections; the default lit material for null, loaded on first use.
    Result<std::vector<render::MaterialInstanceHandle>, std::string> sectionRows(const DrawnProxy &drawn);
    static render::ProxyFlags proxyFlags(const DrawnProxy &drawn);

    world::ChangeCursor<MeshResource> mesh_records_;
    world::ChangeCursor<MaterialResource> material_records_;
    world::ChangeCursor<DrawnProxy> drawn_;
    render::RenderScene proxies_;
    render::GeometryTable geometry_;
    render::MaterialInstanceTable materials_;
    std::unordered_map<world::Entity, render::GeometryHandle> mesh_rows_;
    std::unordered_map<world::Entity, render::MaterialInstanceHandle> material_rows_;
    Option<render::MaterialInstanceHandle> default_material_;
    std::unordered_map<world::Entity, DrawnEntry> drawn_entries_;
    // The entity of each proxy slot.
    std::unordered_map<u32, world::Entity> slot_entities_;
    // Per mesh record, the entities whose proxies draw it, so a changed row resets their geometry.
    std::unordered_map<world::Entity, std::unordered_set<world::Entity>> mesh_proxies_;
};

} // namespace vernon

#endif
