#ifndef HALF_EDGE_H
#define HALF_EDGE_H

#include "geometry/primitive.h"
#include "skin.h"
#include <eigen3/Eigen/Eigen>

namespace Vernon {

struct HalfEdgeVertex;
struct HalfEdgeFace;

struct HalfEdgeEdge {
    HalfEdgeEdge(HalfEdgeVertex *vert);
    std::vector<HalfEdgeVertex *> getVertices();
    HalfEdgeVertex *vertex;
    HalfEdgeEdge *pair;
    HalfEdgeEdge *next;
    HalfEdgeEdge *prev;
    HalfEdgeFace *face;
    bool isBoundary;
};

struct MeshEdge : public Primitive {
    MeshEdge(HalfEdgeEdge *e1, HalfEdgeEdge *e2);
    void primitiveTranslate(const Eigen::Vector3f &offset) override;
    void primitiveScale(const Eigen::Vector3f &sc) override;
    void primitiveRotate(float angle, const Eigen::Vector3f &axis) override;
    void primitiveTransform(const Eigen::Matrix4f &trans) override;
    void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
    std::vector<HalfEdgeVertex *> getVertices();
    static inline uint64_t getEdgeId(int u, int v) {
        if (u < v)
            return static_cast<uint64_t>(u) << 32 | static_cast<uint64_t>(v);
        else
            return static_cast<uint64_t>(v) << 32 | static_cast<uint64_t>(u);
    }
    static inline std::pair<int, int> getEdgeEndPoint(uint64_t edge_id) {
        return std::pair<int, int>(edge_id >> 32, edge_id & 0x00000000ffffffffULL);
    }
    inline bool isBoundary() { return positive_edge->isBoundary || negtive_edge->isBoundary; }
    HalfEdgeEdge *positive_edge;
    HalfEdgeEdge *negtive_edge;
    uint64_t edge_id;
};

struct HalfEdgeFace : public Primitive {
    HalfEdgeFace(int index, HalfEdgeEdge *e);
    void setParent(Primitive *parent_) override;
    void primitiveTranslate(const Eigen::Vector3f &offset) override;
    void primitiveScale(const Eigen::Vector3f &sc) override;
    void primitiveRotate(float angle, const Eigen::Vector3f &axis) override;
    void primitiveTransform(const Eigen::Matrix4f &trans) override;
    void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
    std::vector<HalfEdgeVertex *> getVertices();
    std::vector<HalfEdgeEdge *> getEdges();
    HalfEdgeEdge *edge;
    Eigen::Vector3f normal;
    int face_id;
    std::vector<std::vector<int>> triangle_index;

protected:
    void rayIntersection(const Ray3f &ray, Intersection &intersection) override;
    void regionSelection(ViewField &region, SurfaceRelation &relation,
                         std::function<bool(SurfaceRelationType)> filter) override;
};

CLASS_REFLECTION(HalfEdgeFace)
INHERIT(BASE_CLASS(Primitive))
FIELD_BEGIN(HalfEdgeFace, "HalfEdgeFace")
FIELD(normal, HalfEdgeFace, PROPERTY("Hint", "Face normal"), PROPERTY("Vectorf", 3))
FIELD_END
CLASS_REFLECTION_END

struct HalfEdgeVertex : public Primitive {
    HalfEdgeVertex(int index, const Eigen::Vector3f &pos) : Primitive(nullptr) {
        position = pos;
        local_position = pos;
        vertex_id = index;
        edge = NULL;
        isBoundary = false;
        tex.setZero();
        normal.setZero();
        color.setZero();
        centroid = position;
        transform.setOrigin(pos);
        name = "vertex_" + std::to_string(index);
    }
    void setParent(Primitive *parent_) override;
    void primitiveTranslate(const Eigen::Vector3f &offset) override;
    void primitiveScale(const Eigen::Vector3f &sc) override;
    void primitiveRotate(float angle, const Eigen::Vector3f &axis) override;
    void primitiveTransform(const Eigen::Matrix4f &trans) override;
    void createWidget(QWidget *widget, QGridLayout *layout, int &row, VernonLocker *locker = nullptr) override;
    void updatePosition(const Eigen::Vector3f &scale_factor);
    Eigen::Vector3f local_position;
    Eigen::Vector3f position;
    Eigen::Vector3f normal;
    Eigen::Vector3f dir;
    Eigen::Vector2f tex;
    std::vector<Eigen::VectorXf> tex_coords;
    Eigen::Vector3f color;
    Skin skin;
    HalfEdgeEdge *edge;
    int vertex_id;
    float curvate;
    bool isBoundary;
};

CLASS_REFLECTION(HalfEdgeVertex)
INHERIT(BASE_CLASS(Primitive))
FIELD_BEGIN(HalfEdgeVertex, "HalfEdgeVertex")
FIELD(position, HalfEdgeVertex, PROPERTY("Hint", "Vertex Position"), PROPERTY("Vectorf", 3))
FIELD_END
CLASS_REFLECTION_END

} // namespace Vernon

#endif
