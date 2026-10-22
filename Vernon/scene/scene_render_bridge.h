#ifndef VERNON_SCENE_RENDER_BRIDGE_H
#define VERNON_SCENE_RENDER_BRIDGE_H

#include "render/camera.h"
#include "render/frame/frame_inputs.h"
#include "render/frame/frame_view.h"
#include "scene/render_tables.h"
#include "scene/scene.h"

#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace vernon {

/// Feeds the geometry components of a `Scene` into `RenderTables`: an item per component, placed by its world
/// transform; skinned meshes show their bind pose. Component events mark materials and transforms changed. The scene
/// and the tables must outlive the bridge, which removes its items when destroyed.
class SceneRenderBridge : public utils::EventBundle, public RenderSource {
public:
    SceneRenderBridge(Scene &scene, RenderTables &tables);
    ~SceneRenderBridge() override;
    SceneRenderBridge(const SceneRenderBridge &) = delete;
    SceneRenderBridge &operator=(const SceneRenderBridge &) = delete;

    /// The proxy of a component, as of the last `RenderTables::synchronize`.
    Option<render::RenderProxyHandle> proxy(const GeometryComponent *component) const;
    /// From the next synchronize on, the proxies of the components of `objects` and of their descendants are
    /// Selected and all others are not.
    void setSelection(const std::vector<Object *> &objects);
    /// The object whose component the frame drew where it wrote `object_id` into `FrameGraph::objectIds()`, as of
    /// the last synchronize; none when another source drew it.
    Option<Object *> objectAt(u32 object_id) const;

    /// Checks that each item is a geometry component of its owner.
    Result<Unit, std::string> validate() const;

    MeshHandle mesh(u64 item) const override;
    const SlotMaterials &materials(u64 item) const override;
    render::ProxyTransform transform(u64 item) const override;
    bool selected(u64 item) const override;
    Result<Option<std::vector<Eigen::Matrix4f>>, std::string> joints(u64 item, u32 count) const override;
    std::string describe(u64 item) const override;

private:
    void addObject(Object *object);
    void removeObject(Object *object);
    void addComponent(GeometryComponent *component, Object *owner);
    void removeComponent(GeometryComponent *component);

    static const GeometryComponent &component(u64 item) { return *reinterpret_cast<const GeometryComponent *>(item); }
    RenderTables::Item item(const GeometryComponent *component) const {
        return {this, reinterpret_cast<u64>(component)};
    }

    RenderTables &tables_;
    // The object whose geometry components hold each component.
    std::unordered_map<const GeometryComponent *, Object *> owners_;
    std::unordered_set<const utils::Transform3f *> selection_;
};

/// The camera's view. Matrices are camera-relative, so the camera's translation moves into `FrameView::position`.
render::FrameView frameView(Camera &camera);
/// The direction and radiance of the scene's first directional light; everything else keeps its default.
render::FrameLighting frameLighting(Scene &scene);

} // namespace vernon

#endif
