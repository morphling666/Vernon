#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "logger/logger.h"
#include "scene/scene.h"
#include "utils/utils.h"
#include <algorithm>
#include <functional>

using namespace vernon::geometry;

namespace vernon {
namespace render {

// shader0: draw comp0-mesh0,comp1-mesh1,comp2-mesh0, instance=2
// shader1: draw comp0-mesh0,comp1-mesh1, instance=1
// mesh vertex attr is shader unrelated, but instance attr is shader related

MaterialRenderGroup::MaterialRenderGroup(Material *mat) : material_(mat) {}

void MaterialRenderGroup::addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                   const std::string &group_name) {
    group_names_[mesh].insert(group_name);
    comps_map_[mesh].insert(comp);
}

void MaterialRenderGroup::removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                      const std::string &group_name) {
    comps_map_[mesh].erase(comp);
    if (comps_map_[mesh].empty()) {
        comps_map_.erase(mesh);
        group_names_.erase(mesh);
    }
}

usize MaterialRenderGroup::getComponentsNum(const geometry::SurfaceMesh *mesh) const {
    auto it = comps_map_.find(mesh);
    return it != comps_map_.end() ? it->second.size() : 0;
}

const std::unordered_set<const Primitive3f *> &
MaterialRenderGroup::getComponents(const geometry::SurfaceMesh *mesh) const {
    return comps_map_.at(mesh);
}

const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
MaterialRenderGroup::getComponents() const {
    return comps_map_;
}

const std::unordered_set<std::string> &MaterialRenderGroup::getGroupNames(const geometry::SurfaceMesh *mesh) const {
    static const std::unordered_set<std::string> empty;
    auto it = group_names_.find(mesh);
    return it != group_names_.end() ? it->second : empty;
}

void PrimitiveDrawBuffer::createBuffers(const geometry::PrimitiveAttrBuffer &attr_buffer, bool is_dynamic) {
    clear();
    for (const auto &[tag, buf] : attr_buffer.attributeBuffer()) {
        AttributeStream stream;
        stream.base_ptr = buf.data();
        stream.dynamic = is_dynamic;
        // setup layout
        stream.layout.stride = buf.elemNum() * getBytes(tag.getDataType());
        stream.layout.count = buf.size();
        stream.layout.attr_offset[tag] = 0;
        // create stream buffer
        stream_buffers_[tag].createStreamBuffer(stream);
    }
    // create index buffer
    const auto &index_buffer = attr_buffer.indexBuffer();
    IndexBuffer buf{index_buffer.data(), index_buffer.size(), is_dynamic};
    index_buffer_.createIndexBuffer(buf);
}

void PrimitiveDrawBuffer::clear() {
    for (auto &stream : stream_buffers_) {
        stream.second.releaseStreamBuffer();
    }
    index_buffer_.releaseIndexBuffer();
}

const StreamBuffers &PrimitiveDrawBuffer::getStreamBuffers() const { return stream_buffers_; }

const IndexBufferObject &PrimitiveDrawBuffer::getIndexBuffer() const { return index_buffer_; }

void SurfaceMeshRenderer::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { addSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        addObject(sub_obj);
    }
}

void SurfaceMeshRenderer::removeObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { removeSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        removeObject(sub_obj);
    }
}

void SurfaceMeshRenderer::createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                              const std::string &group_name) {

    if (!mesh_draw_buffer_.count(mesh) || !mesh_draw_buffer_[mesh].count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].createBuffers(mesh->attributeBuffer(group_name));
    }
}

void SurfaceMeshRenderer::releaseStreamBuffers(const geometry::SurfaceMesh *mesh, const std::string &group_name) {

    if (mesh_draw_buffer_.count(mesh) && mesh_draw_buffer_.at(mesh).count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].clear();
        mesh_draw_buffer_[mesh].erase(group_name);
    }
}

void SurfaceMeshRenderer::rebuildBuffersAndNotify(const geometry::SurfaceMesh *mesh) {
    for (const auto &[name, _] : mesh->meshGroups()) {
        if (!mesh_draw_buffer_.count(mesh) || !mesh_draw_buffer_[mesh].count(name))
            continue;
        mesh_draw_buffer_[mesh][name].createBuffers(mesh->attributeBuffer(name));
        auto &draw_buf = mesh_draw_buffer_[mesh][name];
        for (auto &[material, group] : material_groups_) {
            if (!group.getGroupNames(mesh).count(name))
                continue;
            InstanceKey key;
            key.features = material->features();
            key.material = material;
            key.stream_buffers = &draw_buf.getStreamBuffers();
            key.index_buffer = &draw_buf.getIndexBuffer();
            publish(BuffersInvalidated{key});
        }
    }
}

void SurfaceMeshRenderer::bindEvents(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic) {
    if (is_dynamic) {
        utils::EventBundle::connect<SurfaceMesh::AttributeUpdate>(
            comp, this, [this, mesh](const SurfaceMesh::AttributeUpdate &) { rebuildBuffersAndNotify(mesh); });
        utils::EventBundle::connect<SurfaceMesh::TopologyUpdate>(
            comp, this, [this, mesh](const SurfaceMesh::TopologyUpdate &) { rebuildBuffersAndNotify(mesh); });
    }
}

void SurfaceMeshRenderer::unbindEvents(Primitive3f *comp) {
    utils::EventBundle::disconnect<SurfaceMesh::AttributeUpdate>(comp, this);
    utils::EventBundle::disconnect<SurfaceMesh::TopologyUpdate>(comp, this);
}

BatchView SurfaceMeshRenderer::collect() {
    mesh_batch_data_.clear();
    for (auto &[material, group] : material_groups_) {
        for (const auto &[mesh, comps] : group.getComponents()) {
            if (comps.empty())
                continue;
            for (const auto &gname : group.getGroupNames(mesh)) {
                auto &draw_buf = mesh_draw_buffer_[mesh][gname];
                MeshRenderBatch batch;
                batch.key.features = material->features();
                batch.key.material = material;
                batch.key.stream_buffers = &draw_buf.getStreamBuffers();
                batch.key.index_buffer = &draw_buf.getIndexBuffer();
                batch.draw_mode = DrawMode::Triangles;
                batch.components = comps;
                mesh_batch_data_.push_back(std::move(batch));
            }
        }
    }
    return {mesh_batch_data_.data(), mesh_batch_data_.size()};
}

} // namespace render
} // namespace vernon
