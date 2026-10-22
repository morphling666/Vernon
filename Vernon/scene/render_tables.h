#ifndef VERNON_SCENE_RENDER_TABLES_H
#define VERNON_SCENE_RENDER_TABLES_H

#include "render/material/material_instance_table.h"
#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"
#include "scene/render_components.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {

/// What a source of drawn items reports about each of them. `RenderTables::synchronize` reads every item it holds,
/// so a source must answer for an item from its `add` until its `remove`.
class RenderSource {
public:
    virtual ~RenderSource() = default;

    virtual MeshHandle mesh(u64 item) const = 0;
    virtual const SlotMaterials &materials(u64 item) const = 0;
    virtual render::ProxyTransform transform(u64 item) const = 0;
    virtual bool selected(u64 item) const = 0;
    /// The `count` joint matrices posing the item's SkinnedMesh in its local space, none for its bind pose.
    virtual Result<Option<std::vector<Eigen::Matrix4f>>, std::string> joints(u64 item, u32 count) const = 0;
    virtual std::string describe(u64 item) const = 0;
};

/// The tables a `render::FrameGraph` draws, mirroring the items of its sources: a geometry per mesh resource the items
/// draw, following its revisions and writes, a proxy per item, and a material instance row per distinct material.
/// Sources add and remove their items and mark their materials and transforms changed; every `synchronize` compares
/// each mesh with its resource, polls meshes, selection and skin poses, then applies what changed. Sources must
/// outlive the items they add.
class RenderTables {
public:
    struct Item {
        const RenderSource *source{nullptr};
        u64 id{};

        friend bool operator==(const Item &left, const Item &right) {
            return left.source == right.source && left.id == right.id;
        }
    };

    void add(Item item);
    /// The item's rows stay until the next `synchronize`, which no longer asks its source about it.
    void remove(Item item);
    void markMaterials(Item item);
    void markMoved(Item item);

    /// Applies the sources' changes since the previous call.
    Result<Unit, std::string> synchronize();

    /// The frame graph drawing it must be the only consumer of its deltas.
    render::RenderScene &renderScene() { return proxies_; }
    const render::GeometryTable &geometry() const { return geometry_; }
    const render::MaterialInstanceTable &materials() const { return materials_; }
    /// The proxy of an item, as of the last `synchronize`.
    Option<render::RenderProxyHandle> proxy(Item item) const;
    /// The item the frame drew where it wrote `object_id` into `FrameGraph::objectIds()`. A slot reused since that
    /// frame resolves to its new holder, as of the last `synchronize`.
    Option<Item> itemAt(u32 object_id) const;

    /// Checks the tables, and that the reference counts of meshes and materials match the items and sections that
    /// hold them.
    Result<Unit, std::string> validate() const;

private:
    struct ItemHash {
        usize operator()(const Item &item) const {
            return std::hash<const void *>()(item.source) ^ (std::hash<u64>()(item.id) << 1);
        }
    };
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
    /// What an item holds in the tables; removed items hand it over until the next synchronize.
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
    struct Entry {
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

    Result<Unit, std::string> release(const Holdings &holdings);
    Result<Unit, std::string> acquireMesh(const MeshHandle &mesh);
    Result<Unit, std::string> releaseMesh(const MeshHandle &mesh);
    /// Brings each mesh entry's geometry to its resource's current revision and writes.
    Result<Unit, std::string> mirrorMeshes();
    /// The material the item assigns each of `geometry`'s section slots, or the default one.
    Result<std::vector<SectionMaterial>, std::string> resolveSections(Item item, const render::Geometry &geometry);
    Result<Unit, std::string> acquireMaterial(const SectionMaterial &material);
    Result<Unit, std::string> releaseMaterial(const std::string &key);
    Result<Unit, std::string> synchronizeEntry(Item item, Entry &entry, const MeshEntry *mesh);
    /// The pose the item's skinned geometry shows now. The previous pose object when nothing moved, so an unchanged
    /// pose uploads nothing.
    Result<std::shared_ptr<const render::SkinPose>, std::string> currentPose(Item item, const Entry &entry,
                                                                             const render::Geometry &geometry) const;
    render::ProxyFlags proxyFlags(Item item) const;

    render::RenderScene proxies_;
    render::GeometryTable geometry_;
    render::MaterialInstanceTable materials_;
    std::unordered_map<Item, Entry, ItemHash> entries_;
    std::unordered_map<MeshHandle, MeshEntry> meshes_;
    std::unordered_map<std::string, MaterialEntry> material_rows_;
    // Loaded on first use.
    MaterialRef default_material_;
    std::vector<Holdings> retired_;
};

} // namespace vernon

#endif
