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

void HalfEdgeVertex::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    Primitive::createWidget(widget, layout, row, locker);
    if (reflection::TypeInfo<HalfEdgeVertex>::isMember("position")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        QLabel *label = createLabel(widget, "Position");
        layout->addWidget(label, row, 0, 1, 1);
        createWidgets(widget, "position", *this, widgets);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(position(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            ++i;
        }
    }
    ++row;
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

void MeshEdge::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    Primitive::createWidget(widget, layout, row, locker);
    QLabel *label = createLabel(widget, "Boundry: " + std::to_string(isBoundary()));
    layout->addWidget(label, row, 0, 1, 1);
    ++row;
}

std::vector<HalfEdgeVertex *> MeshEdge::getVertices() { return positive_edge->getVertices(); }

HalfEdgeFace::HalfEdgeFace(int index, HalfEdgeEdge *e) : Primitive(nullptr) {
    face_id = index;
    edge = e;
    name = "face_" + std::to_string(index);
}

void HalfEdgeFace::setParent(Primitive *parent_) {
    Primitive::setParent(parent_);
    transform.setOrigin(centroid);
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

void HalfEdgeFace::createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker) {
    Primitive::createWidget(widget, layout, row, locker);
    if (reflection::TypeInfo<HalfEdgeFace>::isMember("normal")) {
        std::vector<std::pair<VernonWidgetType, QWidget *>> widgets;
        QLabel *label = createLabel(widget, "Normal");
        layout->addWidget(label, row, 0, 1, 1);
        createWidgets(widget, "normal", *this, widgets);
        int i = 1;
        for (auto &w : widgets) {
            if (w.first == Vernon_DoubleSpinBox) {
                static_cast<VernonDoubleSpinBox *>(w.second)->setValue(normal(i - 1));
                layout->addWidget(w.second, row, i, 1, 1);
            }
            ++i;
        }
    }
    ++row;
}

void HalfEdgeFace::rayIntersection(const Ray3f &ray, Intersection &intersection) {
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
        std::cout << "face_id=" << face_id << "relation=" << face_rel << std::endl;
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

} // namespace Vernon
