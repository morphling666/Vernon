#ifndef VERNON_MESH_PROXY_H
#define VERNON_MESH_PROXY_H

#include "geometry/common.h"
#include "utils/common.hpp"
#include "utils/option.hpp"
#include "utils/types.h"
#include <Eigen/Eigen>
#include <unordered_map>
#include <vector>

namespace vernon::geometry {

struct VertexAttrTag {
    /// \brief attr encoding
    /// +--------+--------+--------+--------+
    /// |  8bit  |  8bit  |  8bit  |  8bit  |
    /// +--------+--------+--------+--------+
    ///  shape0    shape1   dtype   tagtype
    enum Kind : u32 {
        // 3x1 float
        Position = 3 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 0,
        // 3x1 float
        Normal = 3 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 1,
        // 3x1 float
        Tangent = 3 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 2,
        // 3x1 float
        BiTangent = 3 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 3,
        // 4x1 float
        Color = 4 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 4,
        // 1x1 float
        /*1d uv*/ UV1 = 1 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 5,
        // 2x1 float
        /*2d uv*/ UV2 = 2 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 6,
        // 3x1 float
        /*3d uv*/ UV3 = 3 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 7,
        // 4x1 uint
        JointIndex = 4 << 24 | 1 << 16 | static_cast<int>(DataType::I32) << 8 | 8,
        // 4x1 float
        JointWeight = 4 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 9,
        // 1x1 float
        Curvate = 1 << 24 | 1 << 16 | static_cast<int>(DataType::F32) << 8 | 10,
        // 4x4 float
        Transform = 4 << 24 | 4 << 16 | static_cast<int>(DataType::F32) << 8 | 11,
        // customzed type use tagtype=10
    };
    VertexAttrTag() = default;
    VertexAttrTag(Kind kind, u32 slot_id = 0);
    VertexAttrTag(std::string attr_key, DataType dtype, u8 shape0, u8 shape1 = 1, u32 slot_id = 0);

    bool operator==(const VertexAttrTag &tag) const;

    DataType getDataType() const;

    u32 elemNum() const;

    std::pair<u32, u32> getShape() const;

    u32 kind() const;

    u32 slotId() const;

    const Option<std::string> &attrKey() const;

private:
    u32 getShape0() const;
    u32 getShape1() const;

    u32 getCustomzedKind(DataType dtype, u8 shape0, u8 shape1) const;

    u32 kind_{Position};
    // allow one kind attr have multiple slots, uvs may need
    u32 slot_id_{0};
    // when user need customed Attr, set and attr key as identidier
    Option<std::string> attr_key_;
};

} // namespace vernon::geometry

namespace std {
template <> struct hash<vernon::geometry::VertexAttrTag> {
    std::size_t operator()(const vernon::geometry::VertexAttrTag &tag) const noexcept {
        size_t seed = 0;
        vernon::hashCombine(seed, std::hash<uint32_t>()(tag.kind()));
        vernon::hashCombine(seed, std::hash<uint32_t>()(tag.slotId()));
        if (tag.attrKey().has_value()) {
            vernon::hashCombine(seed, std::hash<std::string>()(tag.attrKey().value()));
        }
        return seed;
    }
};
} // namespace std

namespace vernon::geometry {

struct IndexTriangle {
    std::string triangleKey() const;
    // ccw sequence
    VertexId a, b, c;
    f32 area;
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
    f32 area() const {
        f32 face_area = 0;
        for (const auto &tri : triangles) {
            face_area += tri.area;
        }
        return face_area;
    }
    Eigen::Vector3f normal() const {
        f32 face_area = 0;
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
    using Iterator = std::unordered_map<VertexAttrTag, std::vector<u8>>::iterator;
    using ConstIterator = std::unordered_map<VertexAttrTag, std::vector<u8>>::const_iterator;
    template <typename T> void setAttr(const VertexAttrTag &tag, const Eigen::MatrixX<T> &data) {
        u32 elem_num = tag.elemNum();
        if (data.size() == elem_num) {
            setAttr(tag, data.data());
        }
    }
    void setAttr(const VertexAttrTag &tag, const void *data);

    void removeAttr(const VertexAttrTag &tag);

    bool hasAttr(const VertexAttrTag &tag) const;

    template <typename T> Eigen::Map<const Eigen::MatrixX<T>> getAttr(const VertexAttrTag &tag) const {
        const auto &raw_data = attrs_.at(tag);
        usize elem_bytes = getBytes(tag.getDataType());
        u32 elem_num = tag.elemNum();
        usize len = elem_num * elem_bytes;
        auto shape = tag.getShape();
        return Eigen::Map<const Eigen::MatrixX<T>>(reinterpret_cast<const T *>(raw_data.data()), shape.first,
                                                   shape.second);
    }
    const void *getAttrPtr(const VertexAttrTag &tag) const;

    Iterator begin();
    Iterator end();
    ConstIterator begin() const;
    ConstIterator end() const;
    ConstIterator cbegin() const;
    ConstIterator cend() const;

private:
    std::unordered_map<VertexAttrTag, std::vector<u8>> attrs_;
};

class VertexAttrBuffer {
public:
    VertexAttrBuffer(VertexAttrTag tag = VertexAttrTag(VertexAttrTag::Position)) : tag_(std::move(tag)) {}
    template <typename T> void append(const Eigen::MatrixX<T> &data) {
        // data_type_v<T> == tag_.getDataType()
        if (data.size() == elemNum()) {
            append(data.data());
        }
    }
    /// \brief won't check if out-of-bound
    void append(const void *ptr);

    void setAttr(usize index, const void *ptr);

    template <typename T> void setAttr(usize index, const Eigen::MatrixX<T> &data) { setAttr(index, data.data()); }
    template <typename T> Eigen::Map<const Eigen::MatrixX<T>> getAttr(usize index) const {
        auto shape = tag_.getShape();
        return Eigen::Map<const Eigen::MatrixX<T>>(reinterpret_cast<const T *>(getAttrPtr(index)), shape.first,
                                                   shape.second);
    }
    const void *getAttrPtr(usize index) const;

    /// \brief erase data and swap with tail element
    void erase(usize index);
    void swap(usize a, usize b);

    void pop_back(usize num = 1);
    const u8 *data() const;
    u32 elemNum() const;
    usize size() const;
    void clear();

private:
    VertexAttrTag tag_;
    std::vector<u8> raw_data_;
};

class SurfaceMesh;
using TriangleKey = std::string;

class PrimitiveAttrBuffer {
public:
    const std::vector<int> &indexBuffer() const { return index_buffer_; }
    const std::unordered_map<VertexAttrTag, VertexAttrBuffer> &attributeBuffer() const { return attr_buffer_; }
    bool hasAttr(const VertexAttrTag &tag) const;
    size_t size() const;
    virtual void clear();

protected:
    std::unordered_map<VertexAttrTag, VertexAttrBuffer> attr_buffer_;
    std::vector<int> index_buffer_;
};

/// \brief surface mesh face buffer only
class SurfaceMeshAttrBuffer : public PrimitiveAttrBuffer {
public:
    Eigen::Vector3f vertex(VertexId vid) const;
    /// \brief modify vertex position in multiple faces
    /// \param vid: vertex id in current mesh
    /// \param position: world position of the vertex
    void addVertex(VertexId vid, const Eigen::Vector3f &position);
    void removeVertex(VertexId vid);

    void addFace(const IndexFace &face, const std::unordered_map<VertexId, VertexAttr> &attrs);
    void removeFace(const IndexFace &face);

    VertexAttr faceVertexAttr(FaceId fid, VertexId vid) const;

    template <typename T> Eigen::MatrixX<T> faceVertexAttr(const VertexAttrTag &tag, FaceId fid, VertexId vid) const {
        size_t offset = attr_offset_.at(vid).at(fid).begin()->second;
        return attr_buffer_.at(tag).getAttr<T>(offset);
    }
    void updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr);
    std::unordered_set<FaceId> adjacentFaceIndice(VertexId vid) const;

    /// \brief cleanup mesh data
    void clear() override;

private:
    struct OffsetTriangleInfo {
        FaceId fid;
        TriangleKey tri;
        VertexId vid;
    };

    std::unordered_map<VertexId, std::unordered_map<FaceId, std::unordered_map<TriangleKey, usize>>> attr_offset_;
    std::unordered_map<usize, OffsetTriangleInfo> offset_info_;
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
    virtual void updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid, VertexId vid, const VertexAttr &attr) = 0;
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

    void updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid, VertexId vid, const VertexAttr &attr) override;
    void updateFaceVertexAttr(SurfaceMesh *mesh, FaceId fid,
                              const std::unordered_map<VertexId, VertexAttr> &attrs) override;
    void clear(SurfaceMesh *mesh) override;
    /// \brief get vertex position
    Eigen::Vector3f vertex(const SurfaceMesh *mesh, VertexId vid) const override;
    /// \brief get face vertex attr
    std::unordered_map<VertexId, VertexAttr> faceVertexAttr(const SurfaceMesh *mesh, FaceId fid) const override;

    VertexAttr faceVertexAttr(const SurfaceMesh *mesh, FaceId fid, VertexId vid) const override;
    /// \brief get face vertex specific attr
    template <typename T>
    Eigen::MatrixX<T> faceVertexAttr(const SurfaceMesh *mesh, const VertexAttrTag &tag, FaceId fid,
                                     VertexId vid) const {
        return mesh_data_buffer_.faceVertexAttr<T>(tag, fid, vid);
    }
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
    void updateFaceVertexAttr(FaceId fid, VertexId vid, const VertexAttr &attr);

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

} // namespace vernon::geometry

#endif