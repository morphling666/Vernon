#include "logger/logger.h"
#include "polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace Geometry {

HalfEdgeVertex::HalfEdgeVertex(int index, const Eigen::Vector3f &pos, PolygonMesh *parent_)
    : Primitive(), parent(parent_) {
    position = pos;
    vertex_id = index;
    edge = NULL;
    isBoundary = false;
    tex.setZero();
    normal.setZero();
    _centroid = position;
    transform.origin() = pos;
    _name = Utils::format("vertex_{}", index);
    primitive_type = POINT;
    initFunction();
}

void HalfEdgeVertex::translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord,
                                           int mask) {
    Eigen::Vector3f world_offset = ref_coord.mapFromLocalToWorldVector(offset);
    position += world_offset;
    parent->meshUpdate();
}

void HalfEdgeVertex::scaleWithRefCoord(const Eigen::Vector3f &sc, const Utils::Transformf &ref_coord, int mask) {
    Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(position).cwiseProduct(sc);
    position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    parent->meshUpdate();
}

void HalfEdgeVertex::rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {
    Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(position);
    local_pos = rotation * local_pos;
    position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    parent->meshUpdate();
}

void HalfEdgeVertex::generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                                  int mask) {
    Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(position);
    Eigen::Vector4f tmp_pos = trans * Eigen::Vector4f(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
    position = ref_coord.mapFromLocalToWorldPosition(tmp_pos.head<3>());
    parent->meshUpdate();
}

HalfEdgeEdge::HalfEdgeEdge(HalfEdgeVertex *vert) {
    vertex = vert;
    pair = NULL;
    next = NULL;
    prev = NULL;
    face = NULL;
    isBoundary = false;
}

std::vector<HalfEdgeVertex *> HalfEdgeEdge::getVertices() {
    std::vector<HalfEdgeVertex *> vertices(2, nullptr);
    vertices[0] = vertex;
    vertices[1] = pair->vertex;
    return vertices;
}

MeshEdge::MeshEdge(HalfEdgeEdge *e1, HalfEdgeEdge *e2) : Primitive() {
    positive_edge = e1;
    negtive_edge = e2;
    int u = e1->vertex->vertex_id;
    int v = e2->vertex->vertex_id;
    if (u < v)
        edge_id = static_cast<uint64_t>(u) << 32 | static_cast<uint64_t>(v);
    else
        edge_id = static_cast<uint64_t>(v) << 32 | static_cast<uint64_t>(u);
    _centroid.setZero();
    _centroid += e1->vertex->position;
    _centroid += e2->vertex->position;
    _centroid /= 2.0;
    transform.origin() = _centroid;
    _name = Utils::format("edge_{}_{}", u, v);
    primitive_type = EDGE;
    initFunction();
}

void MeshEdge::translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = positive_edge->vertex->parent;
    Eigen::Vector3f world_offset = ref_coord.mapFromLocalToWorldVector(offset);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        v->position += world_offset;
    }
    parent->meshUpdate();
}

void MeshEdge::scaleWithRefCoord(const Eigen::Vector3f &sc, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = positive_edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position).cwiseProduct(sc);
        v->position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    }
    parent->meshUpdate();
}

void MeshEdge::rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = positive_edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position);
        local_pos = rotation * local_pos;
        v->position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    }
    parent->meshUpdate();
}

void MeshEdge::generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                            int mask) {
    PolygonMesh *parent = positive_edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position);
        Eigen::Vector4f tmp_pos = trans * Eigen::Vector4f(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        v->position = ref_coord.mapFromLocalToWorldPosition(tmp_pos.head<3>());
    }
    parent->meshUpdate();
}

std::vector<HalfEdgeVertex *> MeshEdge::getVertices() { return positive_edge->getVertices(); }

HalfEdgeFace::HalfEdgeFace(int index, HalfEdgeEdge *e) : Primitive(), edge(e), face_id(index) {
    _name = Utils::format("face_{}", index);
    primitive_type = FACE;
    initFunction();
}

std::vector<HalfEdgeVertex *> HalfEdgeFace::getVertices() {
    std::vector<HalfEdgeVertex *> vertices;
    HalfEdgeEdge *tmp_edge = edge;
    do {
        vertices.emplace_back(tmp_edge->vertex);
        tmp_edge = tmp_edge->next;
    } while (tmp_edge != edge);
    return vertices;
}

std::vector<HalfEdgeEdge *> HalfEdgeFace::getEdges() {
    std::vector<HalfEdgeEdge *> edges;
    HalfEdgeEdge *tmp_edge = edge;
    do {
        edges.emplace_back(tmp_edge);
        tmp_edge = tmp_edge->next;
    } while (tmp_edge != edge);
    return edges;
}

void HalfEdgeFace::translateWithRefCoord(const Eigen::Vector3f &offset, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = edge->vertex->parent;
    Eigen::Vector3f world_offset = ref_coord.mapFromLocalToWorldVector(offset);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        v->position += world_offset;
    }
    parent->meshUpdate();
}

void HalfEdgeFace::scaleWithRefCoord(const Eigen::Vector3f &sc, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position);
        local_pos.x() *= sc.x();
        local_pos.y() *= sc.y();
        local_pos.z() *= sc.z();
        v->position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    }
    parent->meshUpdate();
}

void HalfEdgeFace::rotateWithRefCoord(const Eigen::Matrix3f &rotation, const Utils::Transformf &ref_coord, int mask) {
    PolygonMesh *parent = edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position);
        local_pos = rotation * local_pos;
        v->position = ref_coord.mapFromLocalToWorldPosition(local_pos);
    }
    parent->meshUpdate();
}

void HalfEdgeFace::generalTransformWithRefCoord(const Eigen::Matrix4f &trans, const Utils::Transformf &ref_coord,
                                                int mask) {
    PolygonMesh *parent = edge->vertex->parent;
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        Eigen::Vector3f local_pos = ref_coord.mapFromWorldToLocalPosition(v->position);
        Eigen::Vector4f tmp_pos = trans * Eigen::Vector4f(local_pos.x(), local_pos.y(), local_pos.z(), 1.0);
        v->position = ref_coord.mapFromLocalToWorldPosition(tmp_pos.head<3>());
    }
    parent->meshUpdate();
}

void HalfEdgeFace::rayIntersection(const Geometry::Ray3f &ray, Geometry::Intersection &intersection) {
    MeshFaceIntersection mesh_inter;
    mesh_inter.t = std::numeric_limits<float>::max();
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    int face_vertex_size = vertices.size();
    for (int i = 1; i < face_vertex_size - 1; ++i) {
        Eigen::Vector3f v0 = vertices[0]->position;
        Eigen::Vector3f v1 = vertices[i]->position;
        Eigen::Vector3f v2 = vertices[i + 1]->position;
        Eigen::Vector3f e1 = v1 - v0;
        Eigen::Vector3f e2 = v2 - v0;
        Eigen::Vector3f P = ray.direction.cross(e2);
        Eigen::Vector3f T;
        float det = P.dot(e1);
        if (det > 0)
            T = ray.position - v0;
        else {
            T = v0 - ray.position;
            det = -det;
        }
        if (det < 1e-10) {
            continue;
        }
        float u = T.dot(P);
        // cout<<"u = "<<u<<endl;
        if (u < 0.0 || u > det)
            continue;
        Eigen::Vector3f Q = T.cross(e1);
        float v = ray.direction.dot(Q);
        // cout<<"v = "<<u<<endl;
        if (v < 0.0 || u + v > det)
            continue;
        float t = e2.dot(Q);
        t /= det;

        if (t < mesh_inter.t && t > 0.01) {
            mesh_inter.is_hit = true;
            mesh_inter.t = t;
            mesh_inter.face_id = face_id;
            break;
        }
    }
    static_cast<MeshFaceIntersection &>(intersection) = mesh_inter;
}

void HalfEdgeFace::regionSelection(ViewField &region, SurfaceRelation &relation,
                                   std::function<bool(SurfaceRelationType)> filter) {
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    std::vector<HalfEdgeEdge *> edges = getEdges();
    int face_vertex_size = vertices.size();
    int edge_size = edges.size();
    // std::vector<SurfaceRelationType> vertex_rel(face_vertex_size, BELOW);
    std::unordered_map<int, SurfaceRelationType> vertex_rel;
    SurfaceRelationType face_rel = BELOW;
    for (int i = 0; i < face_vertex_size; ++i) {
        SurfaceRelationType tmp = region.checkCollision(vertices[i]->position);
        vertex_rel[vertices[i]->vertex_id] = tmp;
        if (tmp != BELOW) {
            face_rel = INTERSECT;
        }
    }
    if (relation.type == OBJECT_RELATION) {
        if (filter(face_rel)) {
            static_cast<SurfaceObjectRelation &>(relation).relation.emplace_back(face_rel);
        }
    } else if (relation.type == MESHFACE_RELATION) {
        // VLogging.getLogger("geometry").VWarning("face_id={}, relation={}", face_id, face_rel);
        if (filter(face_rel)) {
            static_cast<SurfaceFaceRelation &>(relation).relation.emplace_back(face_rel);
            static_cast<SurfaceFaceRelation &>(relation).face_id.emplace_back(face_id);
        }
    } else if (relation.type == MESHEDGE_RELATION) {
        for (int i = 0; i < edge_size; ++i) {
            int u = edges[i]->vertex->vertex_id;
            int v = edges[i]->pair->vertex->vertex_id;
            SurfaceRelationType edge_rel = BELOW;
            if (vertex_rel[u] == BELOW && vertex_rel[v] == BELOW) {
                edge_rel = BELOW;
            } else
                edge_rel = INTERSECT;
            if (filter(edge_rel)) {
                uint64_t edge_id = MeshEdge::getEdgeId(u, v);
                static_cast<SurfaceEdgeRelation &>(relation).relation.emplace_back(edge_rel);
                static_cast<SurfaceEdgeRelation &>(relation).edge_id.emplace_back(edge_id);
            }
        }
    } else if (relation.type == MESHVERTEX_RELATION) {
        for (auto &v_rel : vertex_rel) {
            if (filter(v_rel.second)) {
                static_cast<SurfaceVertexRelation &>(relation).relation.emplace_back(v_rel.second);
                static_cast<SurfaceVertexRelation &>(relation).vertex_id.emplace_back(v_rel.first);
            }
        }
    }
}

} // namespace Geometry
} // namespace Vernon
