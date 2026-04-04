#ifndef VERNON_MESH_PREPROCESSOR_H
#define VERNON_MESH_PREPROCESSOR_H

#include "render/renderer.h"
#include <Eigen/Core>
#include <algorithm>
#include <unordered_map>
#include <vector>

namespace vernon {

class Camera;

namespace render {

class MeshPreProcessor : public utils::EventBundle {
public:
    void collectFromRenderer(Renderer *renderer);

    void setVisibleComponents(const std::vector<const Primitive3f *> &visible);

    void buildInstanceBuffers();

    void sortTransparent(const Camera *camera);

    const std::vector<DrawBatch> &opaqueDrawList() const { return opaque_draw_list_; }
    const std::vector<DrawBatch> &transparentDrawList() const { return transparent_draw_list_; }

    void clear();

private:
    void addComponent(const Primitive3f *comp, const InstanceKey &key, DrawMode draw_mode);
    void rebuildEmitter(const InstanceKey &key);
    void removeComponent(const Primitive3f *comp, const InstanceKey &key);
    void removeComponentAll(const Primitive3f *comp);
    void onTransformUpdate(const Primitive3f *comp);

    /// \brief remove components if visible
    void removeVisibleInGroup(const Primitive3f *comp, const InstanceKey &key);
    void rebuildDrawLists();

    struct InstanceGroup {
        InstanceKey key;
        DrawMode draw_mode{DrawMode::Triangles};
        RenderCommandEmitter emitter;
        std::unordered_set<const Primitive3f *> all_components;
        std::vector<const Primitive3f *> visible_components;
        std::vector<Eigen::Matrix4f> transforms;
        std::vector<StreamBufferObject> instance_bos;
        std::vector<AttrStreamHandle> instance_handles;
        std::unordered_map<const Primitive3f *, usize> comp_visible_index;
    };

    void eraseGroupIfEmpty(const InstanceKey &key);

    // {InstanceKey -> group} for all registered components
    std::unordered_map<InstanceKey, InstanceGroup, InstanceKey::Hash> groups_;
    // reverse lookup: component -> all its InstanceKeys (one per material/mesh group)
    std::unordered_map<const Primitive3f *, std::vector<InstanceKey>> comp_to_keys_;
    // visible component set (for fast lookup)
    std::unordered_set<const Primitive3f *> visible_set_;

    std::vector<DrawBatch> opaque_draw_list_;
    std::vector<DrawBatch> transparent_draw_list_;
};

} // namespace render
} // namespace vernon

#endif
