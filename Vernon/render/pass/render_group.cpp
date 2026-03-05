#include "render_group.h"
#include "backends/OpenGL/opengl_impl.h"
#include "geometry/surface_mesh/mesh_manager.h"
#include "logger/logger.h"
#include "scene/scene.h"
#include "utils/utils.h"

using namespace vernon::geometry;

namespace vernon {
namespace render {

// shader0: draw comp0-mesh0,comp1-mesh1,comp2-mesh0, instance=2
// shader1: draw comp0-mesh0,comp1-mesh1, instance=1
// mesh vertex attr is shader unrelated, but instance attr is shader related

MaterialRenderGroup::MaterialRenderGroup(Material *mat, float transp) : material_(mat), transparency_(transp) {}

void MaterialRenderGroup::setMaterial(Material *mat, float transp) {
    material_ = mat;
    transparency_ = transp;
}

void MaterialRenderGroup::addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                   const std::string &group_name, const PrimitiveDrawBuffer &buffer) {
    if (!cmd_emitter_.count(mesh) || !cmd_emitter_[mesh].count(group_name)) {
        auto &emitter = cmd_emitter_[mesh][group_name];
        for (const auto &buffer : buffer.getStreamBuffers()) {
            emitter.addStreamBuffer(buffer.second);
        }
        emitter.setIndexBuffer(buffer.getIndexBuffer());
    }
    comps_map_[mesh].insert(comp);
}

void MaterialRenderGroup::removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                      const std::string &group_name) {
    cmd_emitter_[mesh].erase(group_name);
    comps_map_[mesh].erase(comp);
}

void MaterialRenderGroup::addInstanceGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                           const std::string &group_name) {
    instance_batch_.instance[mesh].emplace_back(comp);
    instance_batch_.transform[mesh].emplace_back(comp->model());
}

void MaterialRenderGroup::buildInstanceData() {
    if (transparency_ > utils::epsilon<float>()) {
        // transparent group only use instance_count=1
        for (const auto &[mesh, comps] : instance_batch_.instance) {
            for (usize i = 0; i < comps.size(); ++i) {
                const auto &transform = instance_batch_.transform[mesh][i];
                // make id as slot id
                VertexAttrTag tag(VertexAttrTag::Transform, i);
                AttributeLayout layout{sizeof(Eigen::Matrix4f), static_cast<u32>(transform.size()), {}};
                layout.attr_offset[tag] = 0;
                AttributeStream stream{layout, transform.data(), 1, true};
                StreamBufferObject instance_bo;
                instance_bo.createStreamBuffer(stream);
                instance_batch_.bos[mesh].emplace_back(instance_bo);
                for (auto &emitter : cmd_emitter_[mesh]) {
                    auto handle = emitter.second.addStreamBuffer(instance_batch_.bos[mesh].back());
                    instance_batch_.handles[mesh][emitter.first].emplace_back(handle);
                }
                // connect transform event
                Primitive3f *comp = const_cast<Primitive3f *>(comps[i]);
                utils::EventBundle::connect<Primitive3f::TransformUpdate>(
                    comp, this, [this, i, mesh](const Primitive3f::TransformUpdate &event) {
                        instance_batch_.transform[mesh][i] = instance_batch_.instance[mesh][i]->model();
                        const auto &transform = instance_batch_.transform[mesh][i];
                        instance_batch_.bos[mesh][i].updateStreamBuffer(transform.data(), sizeof(Eigen::Matrix4f));
                    });
            }
        }
    } else {
        // opaque
        for (const auto &[mesh, comps] : instance_batch_.instance) {
            const auto &transform = instance_batch_.transform[mesh];
            // make id as slot id
            VertexAttrTag tag(VertexAttrTag::Transform);
            AttributeLayout layout{sizeof(Eigen::Matrix4f), static_cast<u32>(transform.size()), {}};
            layout.attr_offset[tag] = 0;
            AttributeStream stream{layout, transform.data(), 1, true};
            StreamBufferObject instance_bo;
            instance_bo.createStreamBuffer(stream);
            instance_batch_.bos[mesh].emplace_back(instance_bo);
            for (auto &emitter : cmd_emitter_[mesh]) {
                auto handle = emitter.second.addStreamBuffer(instance_batch_.bos[mesh].back());
                instance_batch_.handles[mesh][emitter.first].emplace_back(handle);
            }
            // connect transform event
            for (usize i = 0; i < comps.size(); ++i) {
                Primitive3f *comp = const_cast<Primitive3f *>(comps[i]);
                utils::EventBundle::connect<Primitive3f::TransformUpdate>(
                    comp, this, [this, i, mesh](const Primitive3f::TransformUpdate &event) {
                        instance_batch_.transform[mesh][i] = instance_batch_.instance[mesh][i]->model();
                        const auto &transform = instance_batch_.transform[mesh][i];
                        instance_batch_.bos[mesh][0].updateStreamBuffer(transform.data(), sizeof(Eigen::Matrix4f));
                    });
            }
        }
    }
}

void MaterialRenderGroup::clearInstanceData() {
    for (auto &[mesh, groups] : instance_batch_.handles) {
        for (auto &[gname, handles] : groups) {
            auto &emitter = cmd_emitter_[mesh][gname];
            for (auto &handle : handles) {
                emitter.removeStreamBuffer(handle);
            }
        }
    }
    instance_batch_.handles.clear();
    instance_batch_.instance.clear();
    instance_batch_.bos.clear();
    instance_batch_.transform.clear();
}

usize MaterialRenderGroup::getComponentsNum(const geometry::SurfaceMesh *mesh) const {
    return comps_map_.at(mesh).size();
}

const std::unordered_set<const Primitive3f *> &
MaterialRenderGroup::getComponents(const geometry::SurfaceMesh *mesh) const {
    return comps_map_.at(mesh);
}

const std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> &
MaterialRenderGroup::getComponents() const {
    return comps_map_;
}

MaterialId MaterialRenderGroup::getMaterialId() const { return reinterpret_cast<MaterialId>(material_); }

const std::unordered_map<const geometry::SurfaceMesh *, std::vector<StreamBufferObject>> &
MaterialRenderGroup::getInstanceBatch() const {
    return instance_batch_.bos;
}

usize MaterialRenderGroup::getInstanceBatchNum(const geometry::SurfaceMesh *mesh) const {
    if (!instance_batch_.bos.count(mesh)) {
        // no instance now
        return 0;
    }
    if (instance_batch_.bos.at(mesh).size() == 1) {
        return instance_batch_.instance.at(mesh).size();
    }
    // transparent group use instance 1
    return 1;
}

std::unordered_map<std::string, RenderCommandEmitter> &
MaterialRenderGroup::getEmitter(const geometry::SurfaceMesh *mesh) {
    return cmd_emitter_[mesh];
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

void SurfaceMeshInstanceRenderer::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { addSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        addObject(sub_obj);
    }
}

void SurfaceMeshInstanceRenderer::removeObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { removeSurfaceMeshComponent(geo_comp); });
    for (auto &sub_obj : obj->objects()) {
        removeObject(sub_obj);
    }
}

void SurfaceMeshInstanceRenderer::createStreamBuffers(const geometry::SurfaceMesh *mesh, bool is_dynamic,
                                                      const std::string &group_name) {

    if (!mesh_draw_buffer_.count(mesh) || !mesh_draw_buffer_[mesh].count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].createBuffers(mesh->attributeBuffer(group_name));
    }
}

void SurfaceMeshInstanceRenderer::releaseStreamBuffers(const geometry::SurfaceMesh *mesh,
                                                       const std::string &group_name) {

    if (mesh_draw_buffer_.count(mesh) && mesh_draw_buffer_.at(mesh).count(group_name)) {
        // register vertex attrs
        mesh_draw_buffer_[mesh][group_name].clear();
        mesh_draw_buffer_[mesh].erase(group_name);
    }
}

void SurfaceMeshInstanceRenderer::bindEvents(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic) {
    if (is_dynamic) {
        // deformable/editable mesh may change vertex data runtime
        // when mesh change, update/reset stream
        utils::EventBundle::connect<Primitive3f::TransformUpdate>(
            comp, this, [this, mesh](const Primitive3f::TransformUpdate &event) {
                /// TODO: updateAttrStream if DeformableMesh/EditableMesh update attr or EditableMesh update topo
                for (const auto &group : mesh->meshGroups()) {
                    // emitter.updateAttrStream(tag, stream);
                    // mesh_draw_buffer_[mesh][group.first]
                }
            });
    }
    /// TODO: add material/mesh change handler (component may set new material and mesh)
}

void SurfaceMeshInstanceRenderer::unbindEvents(Primitive3f *comp) {
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
}

void SurfaceMeshInstanceRenderer::addInstanceComponent(const Primitive3f *comp) {
    const SurfaceMesh *mesh = nullptr;
    if (const auto *mesh_comp = dynamic_cast<const NonDeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    } else if (const auto *mesh_comp = dynamic_cast<const DeformableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    } else if (const auto *mesh_comp = dynamic_cast<const EditableMeshComponent *>(comp)) {
        mesh = mesh_comp->getMesh();
        for (const auto &mat : mesh_comp->materials()) {
            const auto *mat_ptr = mat.second.read();
            auto id = mat.second.id().value();
            const auto &group_name = mat.first;

            MaterialRenderGroup *mat_group = nullptr;
            if (mat_ptr->isTransparent()) {
                /// TODO: get transparency
                mat_group = &transparent_groups_[id];
            } else {
                mat_group = &opaque_groups_[id];
            }
            mat_group->addInstanceGroup(comp, mesh, group_name);
        }
    }
}

void SurfaceMeshInstanceRenderer::buildInstanceData() {
    for (auto &[id, group] : opaque_groups_) {
        group.buildInstanceData();
    }
    for (auto &[id, group] : transparent_groups_) {
        group.buildInstanceData();
    }
}

void SurfaceMeshInstanceRenderer::clearInstanceData() {
    for (auto &[id, group] : opaque_groups_) {
        group.clearInstanceData();
    }
    for (auto &[id, group] : transparent_groups_) {
        group.clearInstanceData();
    }
}

} // namespace render
} // namespace vernon
