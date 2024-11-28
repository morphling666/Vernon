#include "surface_mesh.h"
// #include "geometry/algorithm/marching_cubes.h"
#include "logger/logger.h"
#include "macro.h"
// #include "scene/assets.h"
#include "utils/kdtree.h"

#include <fstream>

namespace Vernon {
namespace Geometry {

MeshMaterialGroup::MeshMaterialGroup() {
    // default material
    material = Utils::makeCopyOnWrite<Render::BlinnPhongMaterial>();
}
//         |       shader 1 require        |
//         |   shader 0 require   |
// mesh 0: position: [], normal: [], uv0: []
// mesh 1: position: [], normal: []
// mesh 2: position: [], normal: [], uv0: [], uv1: []
// bind buffer data:
// prepass -> LOD0 mesh 0, LOD1 mesh 1, LOD1 mesh2

std::string IndexTriangle::triangleKey() const {
    std::string key;
    for (auto val : Utils::canonPermutation({a, b, c})) {
        key += std::to_string(val) + "_";
    }
    return key;
}

SurfaceMesh::SurfaceMesh(std::string name) : Primitive(std::move(name)), _center(0, 0, 0), _static_mesh(true) {}

SurfaceMesh::SurfaceMesh(const SurfaceMesh &mesh) { *this = mesh; }

SurfaceMesh &SurfaceMesh::operator=(const SurfaceMesh &mesh) {
    clear();
    Primitive::operator=(mesh);
    _static_mesh = mesh._static_mesh;

    for (auto &group : mesh.material_group) {
        applyMaterial(group.second.material, group.first);
        setSmoothLevel(group.second.smooth_level, group.first);
        for (auto &face_id : group.second.face_index) {
            // fill attrs
            std::vector<FaceVertexAttr> attrs;
            const BMeshFace *f = mesh.mesh_topo.face(face_id);
            /// TODO: consider face has holes, now we only use one boundry case
            for (auto &loop : f->loops) {
                std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
                for (size_t i = 0; i < face_circle.size(); ++i) {
                    VertexId vid = face_circle[i]->v->vertex_id;
                    attrs.emplace_back(mesh.vertex(vid).adj_attr.at(face_id));
                }
            }
            addFace(face_id, attrs, group.first);
        }
    }
    return *this;
}

SurfaceMesh::SurfaceMesh(SurfaceMesh &&mesh) noexcept { *this = std::move(mesh); }

SurfaceMesh &SurfaceMesh::operator=(SurfaceMesh &&mesh) noexcept {
    Primitive::operator=(std::move(mesh));

    vertex_id_manager = std::move(mesh.vertex_id_manager);
    face_id_manager = std::move(mesh.face_id_manager);

    _center = std::move(mesh._center);

    index_vertices = std::move(mesh.index_vertices);

    index_faces = std::move(mesh.index_faces);

    material_group = std::move(mesh.material_group);

    mesh_topo = std::move(mesh.mesh_topo);

    _static_mesh = mesh._static_mesh;

    return *this;
}

VertexId SurfaceMesh::addVertex(Eigen::Vector3f position) {
    VertexId id = vertex_id_manager.allocateID();
    addVertex(id, std::move(position));
    return id;
}

void SurfaceMesh::addVertex(VertexId id, Eigen::Vector3f position) {
    size_t vertex_num = vertexNum();
    if (vertex_id_manager.usedIds().count(id)) {
        // update center
        _center = (_center * vertex_num - index_vertices[id].position + position) / vertex_num;
        // already exist, update position
        index_vertices[id].position = std::move(position);
        // rebuild bounds
        buildBounds();
        // update vertex event
        emit(VertexUpdate{id, false});
    } else {
        vertex_id_manager.allocateID(id);
        mesh_topo.addVertex(id);
        // update center
        _center = (_center * vertex_num + position) / (vertex_num + 1);
        index_vertices[id].position = std::move(position);
        // update bounds
        _bounds.get<AxisAlignedBound3f>()->Union(index_vertices[id].position);
        _bounds.get<SphereBound3f>()->Union(index_vertices[id].position);
        // add vertex event;
        emit(VertexUpdate{id, true});
    }
}

FaceId SurfaceMesh::addFace(const std::vector<FaceVertexAttr> &ccw_vertex_attr, const std::string &group_name) {
    FaceId id = face_id_manager.allocateID();
    addFace(id, ccw_vertex_attr, group_name);
    return id;
}

void SurfaceMesh::addFace(FaceId id, const std::vector<FaceVertexAttr> &ccw_vertex_attr,
                          const std::string &group_name) {
    face_id_manager.allocateID(id);

    std::vector<VertexId> vids;
    size_t i = 0;
    for (auto &attr : ccw_vertex_attr) {
        vids.emplace_back(attr.id);
        index_vertices[attr.id].adj_attr[id] = attr;
    }
    if (!face_id_manager.usedIds().count(id)) {
        face_id_manager.allocateID(id);
        mesh_topo.addFace(id, vids);
    } else {
        // if exist, remove old face data first
        removeFace(id);
        mesh_topo.addFace(id, vids);
    }
    material_group[group_name].face_index.insert(id);
    triangulate(id);
}

void SurfaceMesh::removeFace(FaceId id) {
    auto result = mesh_topo.removeFace(id);
    if (result.ok()) {
        face_id_manager.deallocateID(id);
        // erase face vertex attr
        for (auto &tri : face(id).triangles) {
            index_vertices[tri.a].adj_attr.erase(id);
            index_vertices[tri.b].adj_attr.erase(id);
            index_vertices[tri.c].adj_attr.erase(id);
        }
        // if vertex is deleted, erase vertex
        for (auto &vid : result.unwrap()) {
            vertex_id_manager.deallocateID(vid);
            index_vertices.erase(vid);
        }
        index_faces.erase(id);
    }
}

void SurfaceMesh::applyMaterial(const Render::MaterialCOW &material) {
    for (auto &group : material_group) {
        applyMaterial(material, group.first);
    }
}

void SurfaceMesh::applyMaterial(const Render::MaterialCOW &material, const std::string &group_name) {
    material_group[group_name].material = material;
    /// TODO: emit material change event
    emit(MaterialChange{material});
}

void SurfaceMesh::buildBVH() {}

void SurfaceMesh::buildBounds() {
    // build bounds with iterator
    _bounds.get<AxisAlignedBound3f>()->buildBound(index_vertices.begin(), index_vertices.end(),
                                                  [](auto &it) { return it->second.position; });
    _bounds.get<SphereBound3f>()->buildBound(index_vertices.begin(), index_vertices.end(),
                                             [](auto &it) { return it->second.position; });
}

const IndexVertex &SurfaceMesh::vertex(Geometry::VertexId vid) const { return index_vertices.at(vid); }

void SurfaceMesh::triangulate(FaceId id) {
    const BMeshFace *f = mesh_topo.face(id);
    assert(f != nullptr && f->vertex_count >= 3);
    /// TODO: apply ear clip to triangulation,
    /// current impl only work for convex polygon
    index_faces[id].fid = id;
    Eigen::Vector3f face_normal(0, 0, 0);
    for (auto &loop : f->loops) {
        std::vector<BMeshPartialEdge *> face_circle = loop->faceCircle();
        VertexId v0 = face_circle[0]->v->vertex_id;
        const Eigen::VectorXf &pos_0 = index_vertices[v0].position;
        for (size_t i = 1; i < face_circle.size() - 1; ++i) {
            VertexId v1 = face_circle[i]->v->vertex_id;
            VertexId v2 = face_circle[(i + 1) % face_circle.size()]->v->vertex_id;

            const Eigen::VectorXf &pos_1 = index_vertices[v1].position;
            const Eigen::VectorXf &pos_2 = index_vertices[v2].position;
            Eigen::Vector3f e1 = pos_1 - pos_0;
            Eigen::Vector3f e2 = pos_2 - pos_1;
            index_faces[id].triangles.emplace_back(IndexTriangle{v0, v1, v2, e1.cross(e2).normalized()});
            face_normal += index_faces[id].triangles.back().normal;
        }
    }
    index_faces[id].normal = (face_normal / index_faces[id].triangles.size()).normalized();
}

const IndexFace &SurfaceMesh::face(FaceId id) const { return index_faces.at(id); }

const std::unordered_map<FaceId, IndexFace> &SurfaceMesh::faces() const { return index_faces; }

void SurfaceMesh::inferNormalFromPosition(bool flatten) {
    for (auto &vertex : index_vertices) {
        Eigen::Vector3f normal(0, 0, 0);
        int adj_face_num = 0;
        for (auto &adj_face : vertex.second.adj_attr) {
            FaceId fid = adj_face.first;
            // flatten normal
            if (flatten) {
                // flatten mode directly use face normal
                adj_face.second.normal = index_faces[fid].normal;
            }
            normal += index_faces[fid].normal;
            ++adj_face_num;
        }
        if (adj_face_num)
            normal = (normal / adj_face_num).normalized();
        if (!flatten) {
            // use average normal of adjacent faces
            for (auto &adj_face : vertex.second.adj_attr) {
                adj_face.second.normal = normal;
            }
        }
    }
}

void SurfaceMesh::clear() {
    index_vertices.clear();
    index_faces.clear();
    mesh_topo.clear();
    vertex_id_manager.clear();
    face_id_manager.clear();
    index_faces.clear();
    material_group.clear();
    _static_mesh = true;
}

SurfaceMesh::~SurfaceMesh() {}

} // namespace Geometry
} // namespace Vernon
