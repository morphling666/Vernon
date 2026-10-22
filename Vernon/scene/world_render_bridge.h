#ifndef VERNON_SCENE_WORLD_RENDER_BRIDGE_H
#define VERNON_SCENE_WORLD_RENDER_BRIDGE_H

#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "scene/render_tables.h"
#include "scene/transform_hierarchy.h"
#include "world/world.h"

#include <unordered_set>

namespace vernon {

/// Feeds the `MeshRenderer`s of a world into `RenderTables`: an item per renderer entity, placed by its
/// `WorldFromLocal`, posed by its `Skin` and selected by `Selected` on it or an owner. The world and the tables must
/// outlive the bridge, which removes its items when destroyed.
class WorldRenderBridge : public RenderSource {
public:
    WorldRenderBridge(world::World &world, RenderTables &tables);
    ~WorldRenderBridge() override;
    WorldRenderBridge(const WorldRenderBridge &) = delete;
    WorldRenderBridge &operator=(const WorldRenderBridge &) = delete;

    /// Hands the world's changes since the previous call to the tables; call before `RenderTables::synchronize`.
    void collect();

    /// The proxy of an entity's renderer, as of the last `RenderTables::synchronize`.
    Option<render::RenderProxyHandle> proxy(world::Entity entity) const;
    /// The entity the frame drew where it wrote `object_id` into `FrameGraph::objectIds()`, as of the last
    /// synchronize; none when another source drew it.
    Option<world::Entity> entityAt(u32 object_id) const;

    MeshHandle mesh(u64 item) const override;
    const SlotMaterials &materials(u64 item) const override;
    render::ProxyTransform transform(u64 item) const override;
    bool selected(u64 item) const override;
    Result<Option<std::vector<Eigen::Matrix4f>>, std::string> joints(u64 item, u32 count) const override;
    std::string describe(u64 item) const override;

private:
    static u64 idOf(world::Entity entity) { return (static_cast<u64>(entity.generation) << 32) | entity.index; }
    static world::Entity entityOf(u64 item) {
        return {static_cast<u32>(item & 0xFFFFFFFFU), static_cast<u32>(item >> 32)};
    }
    RenderTables::Item item(world::Entity entity) const { return {this, idOf(entity)}; }

    world::World &world_;
    RenderTables &tables_;
    world::ChangeCursor<MeshRenderer> renderers_;
    world::ChangeCursor<WorldFromLocal> transforms_;
    std::unordered_set<world::Entity> drawn_;
};

/// The pose of a camera (`CameraLens`) at `eye` looking at `focus`, with `up` toward the image's top row; an error
/// when `eye` is `focus` or `up` lies along the view.
Result<utils::RigidTransform<f64, 3>, std::string>
cameraLookAt(const Eigen::Vector3d &eye, const Eigen::Vector3d &focus, const Eigen::Vector3d &up);

/// The view of a placed entity's `CameraLens` for an image `aspect` times as wide as it is high.
Result<render::FrameView, std::string> frameView(const world::World &world, world::Entity camera, f64 aspect);

/// The direction and radiance of the world's placed `Sunlight`; none leaves the frame without a sun, and more than one
/// is an error.
Result<render::FrameLighting, std::string> frameLighting(world::World &world);

} // namespace vernon

#endif
