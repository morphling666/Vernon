#ifndef VERNON_MESH_RENDERER_H
#define VERNON_MESH_RENDERER_H

#include "geometry/surface_mesh/surface_mesh.h"

namespace Vernon {

class Object;

namespace Render {

enum class VertexAttrTag { Position, Normal, UV1, UV2, UV3, Curvate };

class VertexAttr {
public:
    VertexAttr();
    void setAttr(VertexAttrTag tag, Eigen::VectorXf data);
    void removeAttr(VertexAttrTag tag);

    bool hasAttr(VertexAttrTag tag) const;

    const Eigen::VectorXf &getAttr(VertexAttrTag tag) const;

    auto begin();
    auto end();
    auto begin() const;
    auto end() const;
    auto cbegin() const;
    auto cend() const;

private:
    std::unordered_map<int, Eigen::VectorXf> _attrs;
};

class VertexAttrBuffer {
public:
    VertexAttrBuffer(int elem_num = -1) : _elem_num(elem_num) {}
    void append(const Eigen::VectorXf &data) {
        assert(data.size() == _elem_num);
        for (int i = 0; i < _elem_num; ++i)
            _attr.emplace_back(data(i));
    }
    Eigen::Map<Eigen::VectorXf> operator[](size_t index) {
        return Eigen::Map<Eigen::VectorXf>(_attr.data() + index * _elem_num, _elem_num);
    }
    Eigen::VectorXf operator[](size_t index) const {
        Eigen::VectorXf data(_elem_num);
        for (int i = 0; i < _elem_num; ++i)
            data(i) = _attr[index * _elem_num + i];
        return data;
    }
    void erase(size_t index) {
        if (!size())
            return;
        if (index != size() - 1) {
            size_t last_idx = size() - 1;
            for (int i = 0; i < _elem_num; ++i) {
                std::swap(_attr[index * _elem_num + i], _attr[last_idx * _elem_num + i]);
            }
        }
        _attr.resize(_attr.size() - _elem_num);
    }
    const std::vector<float> &attr() const { return _attr; }
    int elemNum() const { return _elem_num; }
    size_t size() const { return _attr.size() / _elem_num; }

private:
    std::vector<float> _attr;
    int _elem_num;
};

/// TODO: current mode is from OpenGL3.2, should consider vulkan, dx in the future
enum class DrawMode {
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

/// \brief helper class for batching data and reducing draw calls
struct RenderGroupBase {
    /// \brief bind all attrs
    void bindVertexAttrs();
    /// \brief bind attrs slots to locations, {tag, location}
    void bindVertexAttrs(const std::unordered_map<int, int> &locations);

    void drawCall(DrawMode mode);
    void unbindVertexAttrs();
    // {tag, buffer}
    std::unordered_map<int, VertexAttrBuffer> _attr_buffers;
    std::vector<int> index_buffer;
    GLuint VAO;
    GLuint EBO;
    std::vector<GLuint> VBOs;
};

struct VertexRenderGroup : public RenderGroupBase {};

struct EdgeRenderGroup : public RenderGroupBase {};

/// \brief record a group of vertex attributions
class FaceRenderGroup : public RenderGroupBase {
    struct VertexInfo {
        int mesh_id;
        Geometry::FaceId fid;
        Geometry::VertexId vid;
    };
    using VertexAttrCallback = std::function<VertexAttr(Geometry::SurfaceMesh *, Geometry::VertexId, Geometry::FaceId)>;
    using TriangleKey = std::string;

public:
    FaceRenderGroup(VertexAttrCallback attr_get = nullptr);
    void addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name);
    /// \brief update vertex attr in each face which contain the vertex
    void updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid);
    void substitute(Geometry::SurfaceMesh *from, Geometry::SurfaceMesh *to);

private:
    void addFace(Geometry::SurfaceMesh *mesh, Geometry::FaceId fid);
    void removeFace(Geometry::SurfaceMesh *mesh, Geometry::FaceId fid);

    VertexAttr getVertexAttr(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid, Geometry::FaceId fid);

    IDManager mesh_id_manager;
    std::unordered_map<Geometry::SurfaceMesh *, int> surface_mesh_id;
    // vertex may have multiple data in different triangles
    std::unordered_map<int, std::unordered_map<Geometry::VertexId, std::unordered_map<Geometry::FaceId, size_t>>>
        vertex_to_offset;
    std::unordered_map<int, std::unordered_set<Geometry::FaceId>> existed_face;
    // {offset, vertex_info}
    std::unordered_map<size_t, VertexInfo> offset_to_vertex;
    // triangle index buffer info
    std::unordered_map<int, std::unordered_map<TriangleKey, size_t>> triangle_to_offset;
    std::unordered_map<size_t, std::pair<int, TriangleKey>> offset_to_triangle;

    VertexAttrCallback vertex_attr_callback;
};

/// \brief static group's have the same transform, dynamic group can have different transform
struct MaterialRenderGroup {
    void addGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name);
    void removeGroup(Geometry::SurfaceMesh *mesh, const std::string &group_name);

    void updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid, const std::string &group_name);

    float transparency;
    Material *material;
    FaceRenderGroup static_group;
    std::unordered_map<Geometry::SurfaceMesh *, FaceRenderGroup> dynamic_group;
};

class MeshManager : public Utils::EventBundle {
public:
    MeshManager();
    void addObject(Object *obj);
    void removeObject(Object *obj);
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &opaqueGroups() { return opaque_groups; }
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> &transparentGroups() { return transparent_groups; }
    const std::unordered_set<Geometry::SurfaceMesh *> &getMeshes() const { return meshes; }

private:
    void addSurfaceMesh(Geometry::SurfaceMesh *mesh);
    void removeSurfaceMesh(Geometry::SurfaceMesh *mesh);

    void updateVertex(Geometry::SurfaceMesh *mesh, Geometry::VertexId vid);

    std::unordered_set<Geometry::SurfaceMesh *> meshes;
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> opaque_groups;
    std::unordered_map<Render::MaterialId, MaterialRenderGroup> transparent_groups;
};

} // namespace Render
} // namespace Vernon

#endif