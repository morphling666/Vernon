#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/mesh_manager.h"
#include "scene/component/mesh_component.h"
#include "utils/resource.h"
#include "utils/types.h"
#include <type_traits>
#include <unordered_map>

using vernon::geometry::VertexAttrTag;

namespace vernon {

class Object;

namespace render {

/// TODO: current mode is from OpenGL3.3, should consider vulkan, dx in the future
enum class DrawMode : u8 {
    Points,
    LineStrip,
    LineLoop,
    Lines,
    LineStripAdjacency,
    LinesAdjacency,
    TriangleStrip,
    TriangleFan,
    Triangles,
    TriangleStripAdjacency,
    TrianglesAdjacency,
    Patches
};

enum class GPUBufferTarget : u8 { StreamBuffer, IndexBuffer };

/// \brief base class of vertex buffer object and element buffer object
class GPUBufferObject : public utils::DeviceResource<GPUBufferObject> {
    using BaseType = utils::DeviceResource<GPUBufferObject>;

public:
    bool valid() const;
    void bind() const;
    void unbind() const;

    static void releaseResource(u32 id);
    virtual ~GPUBufferObject();

protected:
    GPUBufferObject(GPUBufferTarget target);
    GPUBufferObject(const GPUBufferObject &buffer);
    GPUBufferObject(GPUBufferObject &&buffer) noexcept;
    GPUBufferObject &operator=(const GPUBufferObject &buffer);
    GPUBufferObject &operator=(GPUBufferObject &&buffer) noexcept;

    void releaseBuffer();
    void initBufferObject(GLenum target, usize bytes, const void *src, bool dynamic);
    // orphan + map + memcpy + unmap (fast path for GL3.3)
    void orphanAndUpload(usize bytes, const void *src);

    u32 getBufferId() const;

private:
    u32 id_{0};
    usize buffer_bytes_{0};
    GPUBufferTarget target_;
};
struct AttributeLayout {
    usize attributeBytes() const { return stride * count; }
    u32 stride{0};
    u32 count{0};
    std::unordered_map<VertexAttrTag, u32> attr_offset;
};

struct AttributeStream {

    AttributeLayout layout;
    // data base ptr
    const void *base_ptr{nullptr};
    // 0 is vertex, 1 is instance
    i32 divisor{0};
    // buffer will be runtime updated
    bool dynamic{false};
};

class StreamBufferObject : public GPUBufferObject {
public:
    StreamBufferObject();
    StreamBufferObject(const StreamBufferObject &buffer);
    StreamBufferObject(StreamBufferObject &&buffer) noexcept;
    StreamBufferObject &operator=(const StreamBufferObject &buffer);
    StreamBufferObject &operator=(StreamBufferObject &&buffer) noexcept;

    const AttributeStream &streamBuffer() const;

    void createStreamBuffer(const AttributeStream &stream);
    void updateStreamBuffer();
    void releaseStreamBuffer();
    ~StreamBufferObject() = default;

private:
    AttributeStream stream_;
};

struct IndexBuffer {
    const void *base_ptr{nullptr};
    usize index_count{0};
    bool dynamic{false};
};

/// \brief index buffer
class IndexBufferObject : public GPUBufferObject {
public:
    IndexBufferObject();
    IndexBufferObject(const IndexBufferObject &buffer);
    IndexBufferObject(IndexBufferObject &&buffer) noexcept;
    IndexBufferObject &operator=(const IndexBufferObject &buffer);
    IndexBufferObject &operator=(IndexBufferObject &&buffer) noexcept;
    void createIndexBuffer(const IndexBuffer &index_buffer);

    const IndexBuffer &indexBuffer() const;

    void updateIndexBuffer();
    void releaseIndexBuffer();
    ~IndexBufferObject() = default;

private:
    IndexBuffer index_buffer_;
};

struct ShaderInput {
    VertexAttrTag key;
    i32 location{0};
    i32 count{1};
};

class GPUVertexArrayObject : public utils::DeviceResource<GPUVertexArrayObject> {
    using BaseType = utils::DeviceResource<GPUVertexArrayObject>;

public:
    GPUVertexArrayObject() = default;
    GPUVertexArrayObject(const GPUVertexArrayObject &array);
    GPUVertexArrayObject(GPUVertexArrayObject &&array) noexcept;
    GPUVertexArrayObject &operator=(const GPUVertexArrayObject &array);
    GPUVertexArrayObject &operator=(GPUVertexArrayObject &&array) noexcept;

    void createArray(const IndexBufferObject &ebo, const std::vector<ShaderInput> &inputs,
                     const std::unordered_map<VertexAttrTag, StreamBufferObject> &vbos);

    bool valid() const;
    void bind() const;
    void unbind() const;

    static void releaseResource(u32 id);
    ~GPUVertexArrayObject();

private:
    void releaseBuffer();

    u32 id_{0};
};

struct AttrStreamHandle {
    u32 index{0};
    u32 version{0};
};

struct RenderCommandEmitter {
    /// \brief bind attrs slots to locations, {tag, location}
    AttrStreamHandle addStreamBuffer(const StreamBufferObject &buffer);

    void removeStreamBuffer(const AttrStreamHandle &h);

    void setIndexBuffer(const IndexBufferObject &buffer);

    /// \brief create and bind VAO on stream, auto calc localtion in sequence
    void bindVertexAttrs(u32 prog_id, const std::vector<ShaderInput> &inputs);

    void drawCall(DrawMode mode, int instance_count = 1);

    bool valid(const AttrStreamHandle &h) const;

    bool empty() const;
    void clear();

    ~RenderCommandEmitter();

private:
    struct StreamRecord {
        StreamBufferObject buffer;
        u32 version{0};
        bool alive{false};
    };
    // vbos
    std::vector<StreamRecord> streams_;
    // index buffer
    IndexBufferObject ebo_;
    std::unordered_map<VertexAttrTag, AttrStreamHandle> attr_to_stream_;
    std::unordered_map<u32, GPUVertexArrayObject> vaos_;
    std::vector<u32> free_list_;
};

using StreamBuffers = std::unordered_map<VertexAttrTag, StreamBufferObject>;

struct InstanceBatch {
    std::unordered_map<const geometry::SurfaceMesh *, std::vector<u32>> ids;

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
    void addGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name, const StreamBuffers &buffers,
                  const IndexBufferObject &index_buffer) {
        const auto *mesh = comp->getMesh();
        constexpr bool is_dynamic = !std::is_same_v<MeshTy, geometry::NonDeformableMesh>;
        addGroup(comp, mesh, is_dynamic, group_name, buffers, index_buffer);
    }
    template <typename MeshTy> void removeGroup(SurfaceMeshComponent<MeshTy> *comp, const std::string &group_name) {
        const auto *mesh = comp->getMesh();
        removeGroup(comp, mesh, group_name);
    }

    void addVisibleGroup(const Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);
    void buildVisibleData();
    void clearVisibleData();

    Material *getMateral() { return material_; }

    MaterialId getMaterialId() const;

    const f32 &getTransparent() const { return transparency_; }

    usize getInstanceNum(const geometry::SurfaceMesh *mesh) const;

    const std::unordered_map<const geometry::SurfaceMesh *, std::vector<u32>> &getVisibleInstance() const;

    usize getVisibleInstanceNum(const geometry::SurfaceMesh *mesh) const;

    std::unordered_map<std::string, RenderCommandEmitter> &getEmitter(const geometry::SurfaceMesh *mesh);

private:
    void addGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, bool is_dynamic, const std::string &group_name,
                  const StreamBuffers &buffers, const IndexBufferObject &index_buffer);
    void removeGroup(Primitive3f *comp, const geometry::SurfaceMesh *mesh, const std::string &group_name);

    f32 transparency_{0};
    Material *material_{nullptr};
    // {mesh, [instance data]}
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_set<const Primitive3f *>> instance_map_;

    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, RenderCommandEmitter>>
        cmd_emitter_;
    // visible instance batch
    InstanceBatch instance_batch_;
};

class SurfaceMeshPass : public utils::EventBundle {
public:
    SurfaceMeshPass() = default;
    void addObject(Object *obj);
    void removeObject(Object *obj);
    /// \brief when camera/object transform, visible components may change
    void addVisibleComponent(const Primitive3f *comp);
    void buildVisibleData();
    void clearVisibleData();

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
            mat_group->addGroup(comp, group_name, mesh_streams_[mesh][group_name],
                                mesh_index_buffer_[mesh][group_name]);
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
            if (mat_group->getInstanceNum(mesh) == 0) {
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
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, StreamBuffers>> mesh_streams_;
    std::unordered_map<const geometry::SurfaceMesh *, std::unordered_map<std::string, IndexBufferObject>>
        mesh_index_buffer_;
};

} // namespace render
} // namespace vernon

#endif