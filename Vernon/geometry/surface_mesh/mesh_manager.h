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
        Tangent = 3 << 16 | 2,
        BiTangent = 3 << 16 | 3,
        Color = 4 << 16 | 4,
        /*1d uv*/ UV1 = 1 << 16 | 5,
        /*2d uv*/ UV2 = 2 << 16 | 6,
        /*3d uv*/ UV3 = 3 << 16 | 7,
        Curvate = 1 << 16 | 8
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
    float area;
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
    float area() const {
        float face_area = 0;
        for (const auto &tri : triangles) {
            face_area += tri.area;
        }
        return face_area;
    }
    Eigen::Vector3f normal() const {
        float face_area = 0;
        Eigen::Vector3f face_normal(0, 0, 0);
        for (const auto &tri : triangles) {
            face_normal += tri.area * tri.normal;
            face_area += tri.area;
        }
        // \integral_{face}{face.normal} = \sum{\integral_{tri}{tri.normal}} / face.area()
        return (face_normal / face_area).normalized();
    }
    FaceId fid;
    std::vector<IndexTriangle> triangles;
    // 0 is always outer boundry, remains are holes
    std::vector<std::vector<VertexId>> boundries;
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

class SurfaceMesh;
using BufferId = int;
using TriangleKey = std::string;

/// \brief surface mesh face buffer only
class SurfaceMeshAttrBuffer {
public:
    Eigen::Vector3f vertex(VertexId vid, BufferId bid = -1) const;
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
    const std::vector<int> &indexBuffer() const { return index_buffer_; }
    const std::unordered_map<VertexAttrTag, VertexAttrBuffer> &attributeBuffer() const { return triangle_attr_buffer_; }
    bool hasAttr(const VertexAttrTag &tag) const;
    size_t size() const;
    void clear(BufferId id);
    /// \brief cleanup mesh data
    void clear();

private:
    struct OffsetTriangleInfo {
        BufferId bid;
        FaceId fid;
        TriangleKey tri;
        VertexId vid;
    };
    // 1~n: store triangle attr
    std::unordered_map<VertexAttrTag, VertexAttrBuffer> triangle_attr_buffer_;
    std::unordered_map<
        BufferId, std::unordered_map<VertexId, std::unordered_map<FaceId, std::unordered_map<TriangleKey, size_t>>>>
        attr_offset_;
    std::unordered_map<size_t, OffsetTriangleInfo> offset_info_;
    std::vector<int> index_buffer_;
};

class SurfaceMeshManagerTrait {
public:
    virtual Eigen::Vector3f vertex(const SurfaceMesh *mesh, VertexId vid) const = 0;
    virtual void addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) = 0;

    virtual void removeVertex(SurfaceMesh *mesh, VertexId vid) = 0;

    /// \brief add face
    virtual void addFace(SurfaceMesh *mesh, const IndexFace &face,
                         const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                         const std::string &group_name = "") = 0;
    /// \brief remove face
    virtual void removeFace(SurfaceMesh *mesh, const IndexFace &face) = 0;

    /// \brief remove 'from' mesh but make memory owned by 'to' mesh
    virtual void substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) = 0;

    virtual std::unordered_map<VertexId, VertexAttr> faceVertexAttr(const SurfaceMesh *mesh, FaceId fid) const = 0;
    virtual VertexAttr faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const = 0;
    /// \brief update attributes
    virtual void updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                                      const Eigen::VectorXf &data) = 0;
    virtual void updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid,
                                      const std::unordered_map<VertexId, VertexAttr> &attrs) = 0;
    /// \brief clear mesh data but not equal to remove mesh
    virtual void clear(SurfaceMesh *mesh) = 0;

    const geometry::SurfaceMeshAttrBuffer &attributeBuffer() const { return mesh_data_buffer_; }

protected:
    SurfaceMeshAttrBuffer mesh_data_buffer_;
};

/// \brief Single surface mesh manager
class SurfaceMeshManager : public SurfaceMeshManagerTrait {
public:
    /// \brief if existing, update position, otherwise, record in positions
    void addVertex(SurfaceMesh *mesh, VertexId vid, const Eigen::Vector3f &position) override;

    void removeVertex(SurfaceMesh *mesh, VertexId vid) override;

    /// \brief add face
    void addFace(SurfaceMesh *mesh, const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs = {},
                 const std::string &group_name = "") override;
    /// \brief remove face
    void removeFace(SurfaceMesh *mesh, const IndexFace &face) override;

    /// \brief remove 'from' mesh but make memory owned by 'to' mesh
    void substitute(SurfaceMesh *old_mesh, SurfaceMesh *new_mesh) override;

    void updateFaceVertexAttr(SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid,
                              const Eigen::VectorXf &data) override;
    void updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid,
                              const std::unordered_map<VertexId, VertexAttr> &attrs) override;
    void clear(SurfaceMesh *mesh) override;
    /// \brief get vertex position
    Eigen::Vector3f vertex(const SurfaceMesh *mesh, VertexId vid) const override;
    /// \brief get face vertex attr
    std::unordered_map<VertexId, VertexAttr> faceVertexAttr(const SurfaceMesh *mesh, FaceId fid) const override;

    VertexAttr faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const override;
    /// \brief get face vertex specific attr
    Eigen::VectorXf faceVertexAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid, VertexId vid) const;
    // std::unordered_set<FaceId> adjacentFaceIndice(const SurfaceMesh *mesh, VertexId vid) const;
    bool hasAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag) const;
};

class SurfaceMeshProxy {
public:
    SurfaceMeshProxy(SurfaceMesh *mesh);
    SurfaceMeshProxy(const SurfaceMeshProxy &proxy);
    SurfaceMeshProxy(SurfaceMeshProxy &&proxy) noexcept;
    SurfaceMeshProxy &operator=(const SurfaceMeshProxy &proxy);
    SurfaceMeshProxy &operator=(SurfaceMeshProxy &&proxy) noexcept;

    Eigen::Vector3f vertex(VertexId vid) const;
    const std::unordered_set<VertexId> &vertexIndice() const;
    const std::unordered_set<FaceId> &faceIndice() const;

    void setManager(const std::shared_ptr<SurfaceMeshManagerTrait> &manager, const std::string &group_name = "");

    VertexId addVertex(const Eigen::Vector3f &position);
    void addVertex(VertexId vid, const Eigen::Vector3f &position);
    /// \brief update face normal and vertex normal according to transform matrxi
    void updateNormalFromTransform(const Eigen::Matrix4f &trs);

    void removeVertex(VertexId vid);
    /// \brief allocate face id only
    FaceId addFace();
    void addFace(FaceId fid);
    /// \brief face indice
    const std::unordered_map<FaceId, IndexFace> &indexFaces() const;

    IndexFace &indexFace(FaceId fid);
    const IndexFace &indexFace(FaceId fid) const;

    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;
    std::unordered_map<VertexId, VertexAttr> faceVertexAttr(FaceId fid) const;

    void updateFaceVertexAttr(FaceId fid, const std::unordered_map<VertexId, VertexAttr> &attrs);
    void updateFaceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid, const Eigen::VectorXf &data);

    void addFace(const IndexFace &index_face, const std::unordered_map<VertexId, VertexAttr> &attrs,
                 const std::string &group_name = "");

    void removeFace(FaceId fid);

    std::unordered_map<std::string, MeshGroup> &meshGroups();
    const std::unordered_map<std::string, MeshGroup> &meshGroups() const;

    const geometry::SurfaceMeshAttrBuffer &attributeBuffer(const std::string &group_name = "") const;

    void clear();

private:
    std::string getGroupName(FaceId fid) const;

    IDManager vertex_id_manager_;
    IDManager face_id_manager_;
    std::unordered_map<VertexId, Eigen::Vector3f> positions_;
    std::unordered_map<FaceId, IndexFace> index_faces_;
    std::unordered_map<std::string, MeshGroup> mesh_groups_;
    std::unordered_map<std::string, std::shared_ptr<SurfaceMeshManagerTrait>> data_manager_;
    SurfaceMesh *mesh_{nullptr};
};

} // namespace geometry
} // namespace vernon

#endif