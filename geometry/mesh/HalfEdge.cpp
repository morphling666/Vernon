#include "polygon_mesh.h"

namespace Vernon {

void HalfEdgeVertex::setParent(Primitive *parent_) {
    Primitive::setParent(parent_);
    local_position = transform.mapFromWorldToLocalPoint(position);
}

void HalfEdgeVertex::primitiveTranslate(const Eigen::Vector3f &offset) {
    Primitive::primitiveTranslate(offset);
    position += offset;
    local_position = transform.mapFromWorldToLocalPoint(position);
}

void HalfEdgeVertex::primitiveScale(const Eigen::Vector3f &sc) {
    transform.scaleOnPosition(sc, position);
    Primitive::primitiveScale(sc);
    local_position = transform.mapFromWorldToLocalPoint(position);
}

void HalfEdgeVertex::primitiveRotate(float angle, const Eigen::Vector3f &axis) {
    transform.rotateOnPosition(angle, axis, position);
    Primitive::primitiveRotate(angle, axis);
    local_position = transform.mapFromWorldToLocalPoint(position);
}

void HalfEdgeVertex::primitiveTransform(const Eigen::Matrix4f &trans) {
    transform.transformOnPosition(trans, position);
    Primitive::primitiveTransform(trans);
    // transform.transformOnPosition(trans, position);
    local_position = transform.mapFromWorldToLocalPoint(position);
}

void HalfEdgeVertex::updatePosition(const Eigen::Vector3f &scale_factor) {
    local_position = local_position.cwiseProduct(scale_factor);
    position = transform.mapFromLocalToWorldPoint(local_position);
    // local_position = transform.mapFromWorldToLocalPoint(position);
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

MeshEdge::MeshEdge(HalfEdgeEdge *e1, HalfEdgeEdge *e2) : Primitive(nullptr) {
    positive_edge = e1;
    negtive_edge = e2;
    int u = e1->vertex->vertex_id;
    int v = e2->vertex->vertex_id;
    if (u < v)
        edge_id = static_cast<uint64_t>(u) << 32 | static_cast<uint64_t>(v);
    else
        edge_id = static_cast<uint64_t>(v) << 32 | static_cast<uint64_t>(u);
    centroid.setZero();
    centroid += e1->vertex->position;
    centroid += e2->vertex->position;
    centroid /= 2.0;
    transform.setOrigin(centroid);
    name = "edge_" + std::to_string(u) + "_" + std::to_string(v);
}

void MeshEdge::primitiveTranslate(const Eigen::Vector3f &offset) {
    Primitive::primitiveTranslate(offset);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        v->position += offset;
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void MeshEdge::primitiveScale(const Eigen::Vector3f &sc) {
    Primitive::primitiveScale(sc);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.scaleOnPosition(sc, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void MeshEdge::primitiveRotate(float angle, const Eigen::Vector3f &axis) {
    Primitive::primitiveRotate(angle, axis);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.rotateOnPosition(angle, axis, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void MeshEdge::primitiveTransform(const Eigen::Matrix4f &trans) {
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.transformOnPosition(trans, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
    Primitive::primitiveTransform(trans);
}

std::vector<HalfEdgeVertex *> MeshEdge::getVertices() { return positive_edge->getVertices(); }

HalfEdgeFace::HalfEdgeFace(int index, HalfEdgeEdge *e) : Primitive(nullptr) {
    face_id = index;
    edge = e;
    name = "face_" + std::to_string(index);
}

void HalfEdgeFace::updateTransform() {
    if (face_id != -1) {
        centroid.setZero();
        std::vector<HalfEdgeVertex *> vertices = getVertices();
        for (auto &v : vertices) {
            centroid += v->position;
        }
        centroid /= vertices.size();
        transform.setOrigin(centroid);
    }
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

void HalfEdgeFace::primitiveTranslate(const Eigen::Vector3f &offset) {
    Primitive::primitiveTranslate(offset);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        v->position += offset;
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void HalfEdgeFace::primitiveScale(const Eigen::Vector3f &sc) {
    Primitive::primitiveScale(sc);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.scaleOnPosition(sc, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void HalfEdgeFace::primitiveRotate(float angle, const Eigen::Vector3f &axis) {
    Primitive::primitiveRotate(angle, axis);
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.rotateOnPosition(angle, axis, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
}

void HalfEdgeFace::primitiveTransform(const Eigen::Matrix4f &trans) {
    std::vector<HalfEdgeVertex *> vertices = getVertices();
    for (auto &v : vertices) {
        transform.transformOnPosition(trans, v->position);
        v->centroid = v->position;
        v->local_position = transform.mapFromWorldToLocalPoint(v->position);
    }
    Primitive::primitiveTransform(trans);
}

void HalfEdgeFace::rayIntersection(const Ray3f &ray, Intersection &intersection) {
    MeshFaceIntersection mesh_inter;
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
            mesh_inter.face_id = i;
            break;
        }
    }
    static_cast<MeshFaceIntersection &>(intersection) = mesh_inter;
}

} // namespace Vernon
