#ifndef VERNON_MESH_PROXY_H
#define VERNON_MESH_PROXY_H

#include "geometry/common.h"
#include "utils/common.hpp"
#include <Eigen/Eigen>
#include <unordered_map>
#include <vector>

namespace vernon::geometry {
struct VertexAttrTag {
    /// \brief attr lower 16 bit is attribute id, upper 16 bit is element num, for example, position/normal has 3
    /// element(3d vector)
    enum Kind : uint32_t {
        Position = 3 << 16 | 0,
        Normal = 3 << 16 | 1,
        /*1d uv*/ UV1 = 1 << 16 | 2,
        /*2d uv*/ UV2 = 2 << 16 | 3,
        /*3d uv*/ UV3 = 3 << 16 | 4,
        Curvate = 1 << 16 | 5
    };
    bool operator==(const VertexAttrTag &tag) const { return (kind == tag.kind) && (slot_id == tag.slot_id); }
    int elemNum() const { return kind >> 16; }
    int attrId() const { return kind & 0x0000ffff; }

    Kind kind{Position};
    // allow one kind attr have multiple slots, uvs may need
    int slot_id{0};
};

} // namespace vernon::geometry

namespace std {
template <> struct hash<vernon::geometry::VertexAttrTag> {
    std::size_t operator()(const vernon::geometry::VertexAttrTag &tag) const noexcept {
        size_t seed = 0;
        vernon::hashCombine(seed, std::hash<int>()(tag.kind));
        vernon::hashCombine(seed, std::hash<int>()(tag.slot_id));
        return seed;
    }
};
} // namespace std

namespace vernon {
namespace geometry {

using MeshId = int;

struct IndexTriangle {
    std::string triangleKey() const;
    // ccw sequence
    VertexId a, b, c;
    Eigen::Vector3f normal;
};

struct IndexFace {
    std::unordered_set<VertexId> vertexIndice() const {
        std::unordered_set<VertexId> indice;
        for (auto &tri : triangles) {
            indice.insert(tri.a);
            indice.insert(tri.b);
            indice.insert(tri.c);
        }
        return indice;
    }
    FaceId fid;
    std::vector<IndexTriangle> triangles;
    Eigen::Vector3f normal;
};

class VertexAttr {
public:
    using Iterator = std::unordered_map<VertexAttrTag, Eigen::VectorXf>::iterator;
    using ConstIterator = std::unordered_map<VertexAttrTag, Eigen::VectorXf>::const_iterator;
    void setAttr(const VertexAttrTag &tag, Eigen::VectorXf data);
    void removeAttr(const VertexAttrTag &tag);

    bool hasAttr(const VertexAttrTag &tag) const;

    const Eigen::VectorXf &getAttr(const VertexAttrTag &tag) const;

    Iterator begin();
    Iterator end();
    ConstIterator begin() const;
    ConstIterator end() const;
    ConstIterator cbegin() const;
    ConstIterator cend() const;

private:
    std::unordered_map<VertexAttrTag, Eigen::VectorXf> attrs_;
};

class VertexAttrBuffer {
public:
    VertexAttrBuffer(int elem_num = -1);
    void append(const Eigen::VectorXf &data);

    Eigen::Map<Eigen::VectorXf> operator[](size_t index);
    Eigen::Map<const Eigen::VectorXf> at(size_t index) const;
    /// \brief erase data and swap with tail element
    void erase(size_t index);
    void swap(size_t a, size_t b);
    void pop_back(size_t num = 1);
    const std::vector<float> &attr() const;
    int elemNum() const;
    size_t size() const;
    void clear();

private:
    std::vector<float> attr_;
    int elem_num_;
};

/// \brief surface mesh face buffer only
class SurfaceMeshFaceBuffer {
public:
    using BufferId = int;
    /// \brief modify vertex position in multiple faces
    /// \param vid: vertex id in current mesh
    /// \param position: world position of the vertex
    /// \param bid: buffer id, when bid == -1, that means it has not been managed by proxy
    void addVertex(VertexId vid, const Eigen::Vector3f &position, BufferId bid = -1);
    void removeVertex(VertexId vid, BufferId bid = -1);

    void addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs, BufferId bid = -1);
    void removeFace(const IndexFace &face, BufferId bid = -1);

    VertexAttr faceVertexAttr(FaceId fid, VertexId vid, BufferId bid = -1) const;
    Eigen::VectorXf faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, BufferId bid = -1) const;
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data,
                              BufferId bid = -1);
    std::unordered_set<FaceId> adjacentFaceIndice(VertexId vid, BufferId bid = -1) const;
    const std::vector<int> &indexBuffer() const { return index_buffer; }
    const std::unordered_map<VertexAttrTag, VertexAttrBuffer> &attributeBuffer() const { return triangle_attr_buffer; }
    bool hasAttr(const VertexAttrTag &tag) const;
    size_t size() const;
    void clear(BufferId id);
    /// \brief cleanup mesh data
    void clear();

private:
    using TriangleKey = std::string;
    struct OffsetTriangleInfo {
        BufferId bid;
        FaceId fid;
        TriangleKey tri;
        VertexId vid;
    };
    // 1~n: store triangle attr
    std::unordered_map<VertexAttrTag, VertexAttrBuffer> triangle_attr_buffer;
    std::unordered_map<
        BufferId, std::unordered_map<VertexId, std::unordered_map<FaceId, std::unordered_map<TriangleKey, size_t>>>>
        attr_offset;
    std::unordered_map<size_t, OffsetTriangleInfo> offset_info;
    std::vector<int> index_buffer;
};

/// \brief surface mesh buffer including vertex buffer and face buffer
class SurfaceMeshBuffer {
public:
    SurfaceMeshBuffer() : position_buffer(3) {}
    using BufferId = int;
    /// \brief add vertex position to target mesh
    /// \param vid: vertex id in current mesh
    /// \param position: world position of the vertex
    /// \param mesh_id: target mesh id, when mesh_id == -1, that means it has not been managed by proxy
    void addVertex(VertexId vid, const Eigen::Vector3f &position, BufferId bid = -1);
    void removeVertex(VertexId vid, BufferId bid = -1);

    void addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs, BufferId bid = -1);
    void removeFace(const IndexFace &face, BufferId bid = -1);

    Eigen::Vector3f vertex(VertexId vid, BufferId bid = -1) const;
    VertexAttr faceVertexAttr(FaceId fid, VertexId vid, BufferId bid = -1) const;
    Eigen::VectorXf faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, BufferId bid = -1) const;
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data,
                              BufferId bid = -1);
    std::unordered_set<FaceId> adjacentFaceIndice(VertexId vid, BufferId bid = -1) const;
    bool hasAttr(const VertexAttrTag &tag) const;
    /// \brief cleanup mesh data
    void clear();

private:
    VertexAttrBuffer position_buffer;
    std::unordered_map<BufferId, std::unordered_map<VertexId, size_t>> pos_offset;
    // store face vertex attr
    SurfaceMeshFaceBuffer face_buffer;
};

class SurfaceMesh;

class SurfaceMeshManagerTrait {
public:
    virtual void addMesh(SurfaceMesh *mesh) = 0;
    virtual void removeMesh(SurfaceMesh *mesh) = 0;

    /// \brief if existing, update position, otherwise, change static mesh to dynamic mesh and add face
    virtual void addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) = 0;
    /// \brief add face
    virtual void addFace(SurfaceMesh *mesh, const IndexFace &face,
                         const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                         const std::string &group_name = "") = 0;
    /// \brief remove face
    virtual void removeFace(SurfaceMesh *mesh, const IndexFace &face) = 0;

    virtual void updateTransform(SurfaceMesh *mesh, const Eigen::Matrix4f &model) = 0;
    /// \brief remove 'from' mesh but make memory owned by 'to' mesh
    virtual void substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) = 0;
    virtual void updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                      const Eigen::VectorXf &data) = 0;
    /// \brief clear mesh data but not equal to remove mesh
    virtual void clear(SurfaceMesh *mesh) = 0;
};

class SurfaceMeshManager : public SurfaceMeshManagerTrait {
public:
    /// \brief allocate id for mesh and fill buffer
    void addMesh(SurfaceMesh *mesh) override;
    /// \brief remove mesh and clear buffer
    void removeMesh(SurfaceMesh *mesh) override;

    /// \brief if existing, update position, otherwise, change static mesh to dynamic mesh and add face
    void addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) override;
    /// \brief add face
    void addFace(SurfaceMesh *mesh, const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                 const std::string &group_name = "") override;
    /// \brief remove face
    void removeFace(SurfaceMesh *mesh, const IndexFace &face) override;

    void updateTransform(SurfaceMesh *mesh, const Eigen::Matrix4f &model) override;
    /// \brief remove 'from' mesh but make memory owned by 'to' mesh
    void substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) override;

    void updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                              const Eigen::VectorXf &data) override;
    void clear(SurfaceMesh *mesh) override;
    /// \brief get vertex position
    Eigen::Vector3f vertex(const SurfaceMesh *mesh, VertexId vid) const;
    /// \brief get face vertex attr
    VertexAttr faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const;
    /// \brief get face vertex specific attr
    Eigen::VectorXf faceVertexAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid) const;
    std::unordered_set<FaceId> adjacentFaceIndice(const SurfaceMesh *mesh, VertexId vid) const;
    bool hasAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag) const;

private:
    // mesh attr cache
    SurfaceMeshBuffer mesh_data_buffer;
};

class SurfaceMeshProxy {
public:
    SurfaceMeshProxy(SurfaceMesh *mesh);
    SurfaceMeshProxy(const SurfaceMeshProxy &proxy) = delete;
    SurfaceMeshProxy &operator=(const SurfaceMeshProxy &proxy) = delete;
    SurfaceMeshProxy(SurfaceMeshProxy &&proxy) noexcept;
    SurfaceMeshProxy &operator=(SurfaceMeshProxy &&proxy) noexcept;
    /// \brief user can customize mesh memory management, it can be helpful in rendering or other scenariors
    void addManager(SurfaceMeshManagerTrait *manager);
    /// \brief remove mesh memory manager, but at least need one manager
    void removeManager(SurfaceMeshManagerTrait *manager);
    void addVertex(VertexId vid, const Eigen::Vector3f &position);
    void removeVertex(VertexId vid);
    void addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                 const std::string &group_name = "");
    void removeFace(const IndexFace &face);
    /// \brief identity transform will go to static buffer, otherwise to dynamic buffer
    void updateTransform(const Eigen::Matrix4f &model);
    Eigen::Vector3f vertex(VertexId vid) const;
    /// \brief get face vertex attr
    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;
    /// \brief get face vertex with target attr
    Eigen::VectorXf faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid) const;
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data);
    std::unordered_set<FaceId> adjacentFaceIndice(VertexId vid) const;
    /// \brief check whether face vertex has attr
    bool hasAttr(const VertexAttrTag &tag) const;
    void destroy();
    void clear();

private:
    SurfaceMesh *mesh_{nullptr};
    std::unordered_set<SurfaceMeshManagerTrait *> managers_;
    SurfaceMeshManager default_manager_;
};

} // namespace geometry
} // namespace vernon

#endif