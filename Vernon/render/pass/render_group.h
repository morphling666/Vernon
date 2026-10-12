#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "render/bone_buffer.h"
#include "render/material/material.h"
#include "render/renderer.h"
#include "render/shader/shader.h"
#include "scene/component/mesh_component.h"
#include "scene/component/primitive.h"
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
        const auto &mesh = comp->getMesh();
        addGroup(comp, mesh.get(), group_name);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        const auto &mesh = comp->getMesh();
        removeGroup(comp, mesh.get(), group_name);
    }

    Material *getMateral() { return material_; }

    usize getComponentsNum(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_set<const Primitive3f *> &getComponents(const geometry::SurfaceMesh *mesh) const;
    const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
    getComponents() const;

    const std::unordered_set<std::string> &getGroupNames(const geometry::SurfaceMesh *mesh) const;

    void addGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);

private:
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
        const auto &mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        comp_cache_[comp] = ComponentCache{mesh.get(), {}, comp->getSkin()};
        ComponentCache &cache = comp_cache_[comp];
        for (auto &mat : comp->materials()) {
            const auto *material = mat.second.read();
            const auto &group_name = mat.first;
            cache.materials[group_name] = material;
        }
        addComponentCache(comp, is_dynamic);
        if constexpr (is_dynamic) {
            // only dynamic mesh will change buffers
            bindEvents(comp);
        }
    }
    template <typename MeshTy> void removeSurfaceMeshComponent(SurfaceMeshComponent<MeshTy> *comp) {
        removeComponentCache(comp);
        unbindEvents(comp);
    }

private:
    struct ComponentCache {
        const geometry::SurfaceMesh *mesh{nullptr};
        std::unordered_map<std::string, const render::Material *> materials;
        const SkinComponent *skin{nullptr};
    };
    static ShaderFeatureSet computeMeshFeatures(const Material *material, const StreamBuffers &stream_bufs);
    void createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name);
    void releaseStreamBuffers(const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void rebuildBuffersAndNotify(const geometry::SurfaceMesh *mesh);
    /// \brief handle component update
    template <typename MeshTy> void bindEvents(SurfaceMeshComponent<MeshTy> *comp) {
        utils::EventBundle::connect<geometry::SurfaceMesh::AttributeUpdate>(
            comp, this, [this, comp](const geometry::SurfaceMesh::AttributeUpdate &) {
                const auto &mesh = comp->getMesh();
                rebuildBuffersAndNotify(mesh.get());
            });
        utils::EventBundle::connect<geometry::SurfaceMesh::TopologyUpdate>(
            comp, this, [this, comp](const geometry::SurfaceMesh::TopologyUpdate &) {
                const auto &mesh = comp->getMesh();
                rebuildBuffersAndNotify(mesh.get());
            });
        // trigger if setMesh/setMaterial/setSkin
        utils::EventBundle::connect<MeshRefresh>(comp, this,
                                                 [comp, this](const MeshRefresh &event) { refreshSurfaceMesh(comp); });
        // defer update
        utils::EventBundle::connect<SkinJointsUpdate>(
            comp, this, [comp, this](const SkinJointsUpdate &) { uploadBoneBuffers(comp, comp->getSkin()); },
            utils::DeferMode::Coalesce);
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            comp, this,
            [comp, this](const Primitive3f::TransformUpdate &) { uploadBoneBuffers(comp, comp->getSkin()); },
            utils::DeferMode::Coalesce);
    }
    void unbindEvents(Primitive3f *comp);
    /// Upload bone matrices from each skinned Object's SkinComponent to its BoneBuffer.
    void uploadBoneBuffers(const Primitive3f *comp, const SkinComponent *skin);

    void addComponentCache(const Primitive3f *comp, bool is_dynamic);

    void removeComponentCache(const Primitive3f *comp);

    template <typename MeshTy> void refreshSurfaceMesh(SurfaceMeshComponent<MeshTy> *comp) {
        // remove old data
        removeComponentCache(comp);
        // add new data
        const auto &mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        // new cache
        comp_cache_[comp] = ComponentCache{mesh.get(), {}, comp->getSkin()};
        ComponentCache &cache = comp_cache_[comp];
        for (auto &mat : comp->materials()) {
            const auto *material = mat.second.read();
            const auto &group_name = mat.first;
            cache.materials[group_name] = material;
        }
        addComponentCache(comp, is_dynamic);
    }
    std::unordered_map<const render::Material *, MaterialRenderGroup> material_groups_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, PrimitiveDrawBuffer>>
        mesh_draw_buffer_;
    std::unordered_map<const Primitive3f *, std::unique_ptr<BoneBuffer>> bone_buffer_;
    std::unordered_map<const Primitive3f *, ComponentCache> comp_cache_;
    std::vector<MeshRenderBatch> mesh_batch_data_;
};

} // namespace render
} // namespace vernon

#endif