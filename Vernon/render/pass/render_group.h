#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "render/renderer.h"
#include "scene/component/mesh_component.h"
#include <type_traits>
#include <unordered_map>

using vernon::geometry::VertexAttrTag;

namespace vernon {

class Object;

namespace render {

class PrimitiveDrawBuffer {
public:
    void createBuffers(const geometry::PrimitiveAttrBuffer &attr_buffer, bool is_dynamic = false);
    void clear();
    const StreamBuffers &getStreamBuffers() const;
    const IndexBufferObject &getIndexBuffer() const;

private:
    StreamBuffers stream_buffers_;
    IndexBufferObject index_buffer_;
};

struct InstanceBatch {
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, std::vector<AttrStreamHandle>>>
        handles;
    std::unordered_map<const geometry::SurfaceMesh *, std::vector<StreamBufferObject>> bos;

    std::unordered_map<const geometry::SurfaceMesh *, std::vector<Eigen::Matrix4f>> transform;
    std::unordered_map<const geometry::SurfaceMesh *, std::vector<const Primitive3f *>> instance;
};

/// \brief static group's have the same transform, dynamic group can have different transform
class MaterialRenderGroup : public utils::EventBundle {
public:
    MaterialRenderGroup() = default;
    MaterialRenderGroup(Material *mat, float transp = 0);

    void setMaterial(Material *mat, float transp = 0);

    template <typename MeshTy>
    void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name,
                  const PrimitiveDrawBuffer &buffer) {
        const auto *mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        addGroup(comp, mesh, is_dynamic, group_name, buffer);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        const auto *mesh = comp->getMesh();
        removeGroup(comp, mesh, group_name);
    }

    void addInstanceGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void buildInstanceData();
    void clearInstanceData();

    Material *getMateral() { return material_; }

    MaterialId getMaterialId() const;

    const f32 &getTransparent() const { return transparency_; }
    /// \brief get total components num
    usize getComponentsNum(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_set<const Primitive3f *> &getComponents(const geometry::SurfaceMesh *mesh) const;
    const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
    getComponents() const;
    /// \brief get instance draw batch num
    usize getInstanceBatchNum(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_map<const geometry::SurfaceMesh *, std::vector<StreamBufferObject>> &getInstanceBatch() const;

    std::unordered_map<std::string, RenderCommandEmitter> &getEmitter(const geometry::SurfaceMesh *mesh);

private:
    void addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name,
                  const PrimitiveDrawBuffer &buffer);
    void removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);

    f32 transparency_{0};
    Material *material_{nullptr};
    // {mesh, [instance data]}
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> comps_map_;

    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter_;
    // visible instance batch
    InstanceBatch instance_batch_;
};

class SurfaceMeshInstanceRenderer : public Renderer {
public:
    SurfaceMeshInstanceRenderer() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);
    /// \brief when camera/object transform, visible components may change
    void addInstanceComponent(const Primitive3f *comp);
    void buildInstanceData();
    void clearInstanceData();

    std::unordered_map<render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups_; }
    std::unordered_map<render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups_; }

    /// \brief add surface mesh component to material group
    template <typename MeshTy> void addSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        const auto *mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            // create stream buffers for mesh attributes
            createStreamBuffers(mesh, is_dynamic, group_name);

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
                mat_group->setMaterial(const_cast<Material *>(mat_ptr), 1.0);
            } else {
                mat_group = &opaque_groups_[id];
                mat_group->setMaterial(const_cast<Material *>(mat_ptr));
            }
            mat_group->addGroup(comp, group_name, mesh_draw_buffer_[mesh][group_name]);
        }
        bindEvents(comp, mesh, is_dynamic);
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        const auto *mesh = comp->getMesh();
        for (auto &mat : comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;
            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->removeGroup(comp, group_name);
            // when instance num reduce to zero release attr buffer
            if (mat_group->getComponentsNum(mesh) == 0) {
                releaseStreamBuffers(mesh, group_name);
            }
        }
        unbindEvents(comp);
    }

private:
    void createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name);
    void releaseStreamBuffers(const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void bindEvents(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic);
    void unbindEvents(Primitive3f *comp);

    std::unordered_map<render::MaterialId, MaterialRenderGroup> opaque_groups_;
    std::unordered_map<render::MaterialId, MaterialRenderGroup> transparent_groups_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, PrimitiveDrawBuffer>>
        mesh_draw_buffer_;
};

} // namespace render
} // namespace vernon

#endif