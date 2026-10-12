#include "render_group.h"
#include "asset/asset_service.h"
#include "render/shader/asset/shader_provider.h"
#include "scene/object.h"

using namespace vernon::geometry;

namespace vernon {
namespace render {

// shader0: draw comp0-mesh0,comp1-mesh1,comp2-mesh0, instance=2
// shader1: draw comp0-mesh0,comp1-mesh1, instance=1
// mesh vertex attr is shader unrelated, but instance attr is shader related

MaterialRenderGroup::MaterialRenderGroup(Material *mat) : material_(mat) {}

void MaterialRenderGroup::addGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh,
                                   const std::string &group_name) {
    group_names_[mesh].insert(group_name);
    comps_map_[mesh].insert(comp);
}

void MaterialRenderGroup::removeGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh,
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

ShaderFeatureSet SurfaceMeshRenderer::computeMeshFeatures(const Material *material, const StreamBuffers &stream_bufs) {
    ShaderFeatureSet features = material->features();
    if (stream_bufs.count(VertexAttrTag(VertexAttrTag::JointWeight)) &&
        stream_bufs.count(VertexAttrTag(VertexAttrTag::JointIndex))) {
        auto &library = asset::AssetService::provider<ShaderProvider>().unwrap().get().library();
        features.add(library.getFeatureId("EnableSkinMesh"));
    }
    return features;
}

void SurfaceMeshRenderer::addObject(Object *obj) {
    obj->geometries().visit([this](auto &&geo_comp) { addSurfaceMeshComponent(geo_comp); });
    // recursive add surface mesh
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
            key.features = computeMeshFeatures(material, draw_buf.getStreamBuffers());
            key.material = material;
            key.stream_buffers = &draw_buf.getStreamBuffers();
            key.index_buffer = &draw_buf.getIndexBuffer();
            publish(BuffersInvalidated{key});
        }
    }
}

void SurfaceMeshRenderer::addComponentCache(const Primitive3f *comp, bool is_dynamic) {
    const ComponentCache &cache = comp_cache_[comp];
    uploadBoneBuffers(comp, cache.skin);
    BoneBuffer *bone_buffer = nullptr;
    auto iter = bone_buffer_.find(comp);
    if (iter != bone_buffer_.end()) {
        bone_buffer = iter->second.get();
    }
    const auto *mesh = cache.mesh;
    for (const auto &[name, material] : cache.materials) {
        createStreamBuffers(mesh, is_dynamic, name);
        material_groups_[material].addGroup(comp, mesh, name);
        auto &draw_buf = mesh_draw_buffer_[mesh][name];
        InstanceKey key;
        key.features = computeMeshFeatures(material, draw_buf.getStreamBuffers());
        key.material = material;
        key.stream_buffers = &draw_buf.getStreamBuffers();
        key.index_buffer = &draw_buf.getIndexBuffer();
        key.bone_buffer = bone_buffer;
        publish(BatchAdded{key, DrawMode::Triangles, comp});
    }
}

void SurfaceMeshRenderer::removeComponentCache(const Primitive3f *comp) {
    const ComponentCache &cache = comp_cache_[comp];
    const auto *mesh = cache.mesh;
    BoneBuffer *bone_buffer = nullptr;
    auto iter = bone_buffer_.find(comp);
    if (iter != bone_buffer_.end()) {
        bone_buffer = iter->second.get();
    }
    for (const auto &[name, material] : cache.materials) {
        auto &draw_buf = mesh_draw_buffer_[mesh][name];
        InstanceKey key;
        /// TODO: risk material maybe invalid here, should only use as number
        key.features = computeMeshFeatures(material, draw_buf.getStreamBuffers());
        key.material = material;
        key.stream_buffers = &draw_buf.getStreamBuffers();
        key.index_buffer = &draw_buf.getIndexBuffer();
        key.bone_buffer = bone_buffer;
        publish(BatchRemoved{key, comp});
        material_groups_[material].removeGroup(comp, mesh, name);
        if (material_groups_[material].getComponentsNum(mesh) == 0) {
            releaseStreamBuffers(mesh, name);
        }
    }
    bone_buffer_.erase(comp);
    comp_cache_.erase(comp);
}

void SurfaceMeshRenderer::unbindEvents(Primitive3f *comp) {
    utils::EventBundle::disconnect<SurfaceMesh::AttributeUpdate>(comp, this);
    utils::EventBundle::disconnect<SurfaceMesh::TopologyUpdate>(comp, this);
    utils::EventBundle::disconnect<MeshRefresh>(comp, this);
    utils::EventBundle::disconnect<SkinJointsUpdate>(comp, this);
    utils::EventBundle::disconnect<Primitive3f::TransformUpdate>(comp, this);
}

void SurfaceMeshRenderer::uploadBoneBuffers(const Primitive3f *comp, const SkinComponent *skin) {
    if (skin == nullptr) {
        return;
    }
    u32 joint_count = skin->jointCount();
    bool created = false;
    if (!bone_buffer_.count(comp)) {
        bone_buffer_[comp] = std::make_unique<BoneBuffer>(joint_count);
        created = true;
    }

    std::vector<Eigen::Matrix4f> joint_matrix(joint_count);
    const auto &inv_bind = skin->invBindMatrix();
    const auto &joints = skin->joints();
    // GLTF spec: jointMatrix = inv(meshNodeWorld) * jointNodeWorld * invBind
    // Without inv(meshNodeWorld), the shader's instance transform (model())
    // applies the shared ancestor transforms a second time.
    Eigen::Matrix4f inv_mesh_world = comp->model().inverse();
    for (u32 i = 0; i < joint_count; ++i) {
        joint_matrix[i] = inv_mesh_world * joints[i]->getWorldTransform() * inv_bind[i];
    }
    bone_buffer_[comp]->upload(joint_matrix);
}

BatchView SurfaceMeshRenderer::collect() {
    mesh_batch_data_.clear();
    for (auto &[material, group] : material_groups_) {
        for (const auto &[mesh, comps] : group.getComponents()) {
            for (const auto &comp : comps) {
                // set bone buffer if exists
                auto iter = bone_buffer_.find(comp);
                BoneBuffer *bone_buffer = nullptr;
                if (iter != bone_buffer_.end()) {
                    bone_buffer = iter->second.get();
                }
                for (const auto &gname : group.getGroupNames(mesh)) {
                    auto &draw_buf = mesh_draw_buffer_[mesh][gname];
                    MeshRenderBatch batch;
                    batch.key.features = computeMeshFeatures(material, draw_buf.getStreamBuffers());
                    batch.key.material = material;
                    batch.key.stream_buffers = &draw_buf.getStreamBuffers();
                    batch.key.index_buffer = &draw_buf.getIndexBuffer();
                    batch.key.bone_buffer = bone_buffer;
                    batch.draw_mode = DrawMode::Triangles;
                    batch.components = comps;
                    mesh_batch_data_.push_back(std::move(batch));
                }
            }
        }
    }
    return {mesh_batch_data_.data(), mesh_batch_data_.size()};
}

} // namespace render
} // namespace vernon
