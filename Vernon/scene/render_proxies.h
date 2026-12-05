#ifndef VERNON_SCENE_RENDER_PROXIES_H
#define VERNON_SCENE_RENDER_PROXIES_H

#include "scene/render_components.h"
#include "world/derivation.h"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"

#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

/// What a renderer draws, derived by `RenderProxies` on each placed renderer whose mesh is a record.
struct DrawnProxy {
    static constexpr bool derived = true;

    world::Entity mesh;
    /// The material record of each of the mesh's sections, in section order; null for the default lit material.
    std::vector<world::Entity> section_materials;
    render::ProxyTransform transform;
    /// Of the entity's `MeshInstances`, relative to `transform`; none without them.
    std::vector<render::ProxyTransform> instances;
    /// What the mesh's kind draws the renderer with: for a SkinnedMesh the `render::SkinPose` of its `Skin`, its bind
    /// pose without one; for a DeformedMesh or a ParticleMesh its `Deformation`'s pose; null for the kinds that take
    /// none. Replaced only
    /// when it changes, so unchanged kind data uploads nothing.
    std::shared_ptr<const render::GeometryKindData> kind_data;
    /// The kind's bounds of the mesh under the kind data (`render::GeometryKind::kindDataBounds`).
    geometry::AxisAlignedBound3f local_bounds;
    /// Whether the entity or an owner up its `world::OwnedBy` chain is `Selected`.
    bool selected{false};
};

/// Why a renderer that would draw cannot, such as a skin naming fewer joints than its mesh weights; derived instead of
/// a `DrawnProxy`.
struct UndrawnProxy {
    static constexpr bool derived = true;

    std::string reason;
};

/// Keeps every renderer's `DrawnProxy` or `UndrawnProxy` current. Each update re-derives only the renderers an input
/// change can affect, found through reverse indices of the records and joints they name and the owners they inherit
/// selection from.
class RenderProxies
    : public world::Derivation<RenderProxies,
                               world::Reads<MeshRenderer, MeshInstances, WorldFromLocal, MeshResource, MaterialResource,
                                            Skin, Deformation, Selected, world::OwnedBy>,
                               world::Writes<DrawnProxy, UndrawnProxy>> {
public:
    explicit RenderProxies(world::World &world);

    void update(Context &context);

private:
    /// The records and joints a renderer named when it was last indexed.
    struct Uses {
        world::Entity mesh;
        std::vector<world::Entity> materials;
        std::vector<world::Entity> joints;
    };

    void reindex(const Context &world, world::Entity renderer);
    void unindex(world::Entity renderer);
    /// Adds the renderers among `entity` and what it owns, transitively, to `dirty`.
    void addOwned(const Context &world, world::Entity entity, std::unordered_set<world::Entity> &dirty) const;

    world::ChangeCursor<MeshRenderer> renderers_;
    world::ChangeCursor<MeshInstances> instances_;
    world::ChangeCursor<WorldFromLocal> transforms_;
    world::ChangeCursor<MeshResource> meshes_;
    world::ChangeCursor<MaterialResource> materials_;
    world::ChangeCursor<Skin> skins_;
    world::ChangeCursor<Deformation> deformations_;
    world::ChangeCursor<Selected> selected_;
    world::ChangeCursor<world::OwnedBy> owners_;
    std::unordered_map<world::Entity, Uses> uses_;
    // Reverse indices of `uses_`: the renderers naming each record or joint.
    std::unordered_map<world::Entity, std::unordered_set<world::Entity>> mesh_users_;
    std::unordered_map<world::Entity, std::unordered_set<world::Entity>> material_users_;
    std::unordered_map<world::Entity, std::unordered_set<world::Entity>> joint_users_;
};

/// The proxy transform of a world or instance transform; lossy for a shear, which a proxy's rotation and scale cannot
/// hold.
render::ProxyTransform proxyTransform(const SpaceTransform &transform);

/// What a proxy is derived from.
using ProxyInputs = world::Access<
    world::Reads<const MeshRenderer, const MeshInstances, const WorldFromLocal, const MeshResource,
                 const MaterialResource, const Skin, const Deformation, const Selected, const world::OwnedBy>>;

/// What `entity`'s renderer draws now: none when it draws nothing, an error when it would draw but cannot. `previous`
/// is the proxy it last drew, whose kind data is kept when the new data is equal.
Result<Option<DrawnProxy>, std::string> deriveProxy(ProxyInputs world, world::Entity entity,
                                                    const DrawnProxy *previous = nullptr);

/// Checks that every renderer holds what `deriveProxy` derives now, and nothing else does.
Result<Unit, std::string> validateProxies(world::World &world);

} // namespace vernon

#endif
