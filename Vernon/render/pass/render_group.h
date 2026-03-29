#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "render/material/material.h"
#include "render/renderer.h"
#include "render/shader.h"
#include "scene/component/mesh_component.h"
#include "scene/component/primitive.h"
#include "utils/event.h"
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <vector>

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

/// Tracks which components share a material, grouped by mesh and group name.
class MaterialRenderGroup {
public:
    MaterialRenderGroup() = default;
    explicit MaterialRenderGroup(Material *mat);

    template <typename MeshTy> void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        const auto *mesh = comp->getMesh();
        addGroup(comp, mesh, group_name);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        const auto *mesh = comp->getMesh();
        removeGroup(comp, mesh, group_name);
    }

    Material *getMateral() { return material_; }

    usize getComponentsNum(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_set<const Primitive3f *> &getComponents(const geometry::SurfaceMesh *mesh) const;
    const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
    getComponents() const;

    const std::unordered_set<std::string> &getGroupNames(const geometry::SurfaceMesh *mesh) const;

private:
    void addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);

    Material *material_{nullptr};
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> comps_map_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<std::string>> group_names_;
};

class SurfaceMeshRenderer : public Renderer {
public:
    SurfaceMeshRenderer() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);

    DataCategory category() const override { return DataCategory::Mesh; }
    BatchView collect() override;

    template <typename MeshTy> void addSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        const auto *mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        for (auto &mat : comp->materials()) {
            const auto *material = mat.second.read();
            const auto &group_name = mat.first;
            createStreamBuffers(mesh, is_dynamic, group_name);
            material_groups_[material].addGroup(comp, group_name);
            auto &draw_buf = mesh_draw_buffer_[mesh][group_name];
            InstanceKey key;
            key.features = material->features();
            key.material = material;
            key.stream_buffers = &draw_buf.getStreamBuffers();
            key.index_buffer = &draw_buf.getIndexBuffer();
            publish(BatchAdded{key, DrawMode::Triangles, comp});
        }
        bindEvents(comp, mesh, is_dynamic);
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        const auto *mesh = comp->getMesh();
        for (auto &mat : comp->materials()) {
            const auto *material = mat.second.read();
            const auto &group_name = mat.first;
            auto &draw_buf = mesh_draw_buffer_[mesh][group_name];
            InstanceKey key;
            key.features = material->features();
            key.material = material;
            key.stream_buffers = &draw_buf.getStreamBuffers();
            key.index_buffer = &draw_buf.getIndexBuffer();
            publish(BatchRemoved{key, comp});
            material_groups_[material].removeGroup(comp, group_name);
            if (material_groups_[material].getComponentsNum(mesh) == 0) {
                releaseStreamBuffers(mesh, group_name);
            }
        }
        unbindEvents(comp);
    }

private:
    void createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name);
    void releaseStreamBuffers(const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void rebuildBuffersAndNotify(const geometry::SurfaceMesh *mesh);
    void bindEvents(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic);
    void unbindEvents(Primitive3f *comp);

    std::unordered_map<const render::Material *, MaterialRenderGroup> material_groups_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, PrimitiveDrawBuffer>>
        mesh_draw_buffer_;
    std::vector<MeshRenderBatch> mesh_batch_data_;
};

} // namespace render
} // namespace vernon

#endif