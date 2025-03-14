#ifndef HALF_EDGE_H
#define HALF_EDGE_H

#include "geometry/primitive.h"
#include "skin.h"
#include <Eigen/Eigen>

namespace vernon {
namespace geometry {

struct HalfEdgeVertex;
struct HalfEdgeFace;

struct HalfEdgeEdge {
    HalfEdgeEdge(HalfEdgeVertex *vert);
    std::vector<HalfEdgeVertex *> getVertices() const;
    HalfEdgeVertex *vertex;
    HalfEdgeEdge *pair;
    HalfEdgeEdge *next;
    HalfEdgeEdge *prev;
    HalfEdgeFace *face;
    bool isBoundary;
};

struct MeshEdge : public Primitive {
    MeshEdge(HalfEdgeEdge *e1, HalfEdgeEdge *e2);
    std::vector<HalfEdgeVertex *> getVertices() const;
    static uint64_t getEdgeId(int u, int v) {
        if (u < v)
            return static_cast<uint64_t>(u) << 32 | static_cast<uint64_t>(v);
        else
            return static_cast<uint64_t>(v) << 32 | static_cast<uint64_t>(u);
    }
    static std::pair<int, int> getEdgeEndPoint(uint64_t edge_id) {
        return std::pair<int, int>(edge_id >> 32, edge_id & 0x00000000ffffffffULL);
    }
    bool isBoundary() { return positive_edge->isBoundary || negtive_edge->isBoundary; }
    HalfEdgeEdge *positive_edge;
    HalfEdgeEdge *negtive_edge;
    uint64_t edge_id;

protected:
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override;
};

class PolygonMesh;

struct HalfEdgeFace : public Primitive {
    HalfEdgeFace(int index, HalfEdgeEdge *e);
    std::vector<HalfEdgeVertex *> getVertices() const;
    std::vector<HalfEdgeEdge *> getEdges() const;
    std::vector<std::vector<int>> triangle_index;
    HalfEdgeEdge *edge;
    Eigen::Vector3f normal;
    Eigen::Vector3f center;
    int face_id;
    void rayIntersection(const Ray3f &ray, RayIntersectionf &intersection) const override;
    void regionSelection(Frustum3f &region, ShapeRelationResult &relation,
                         std::function<bool(ShapeRelation)> filter) const override;

protected:
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override;
};

struct HalfEdgeVertex : public Primitive {
    HalfEdgeVertex(int index, const Eigen::Vector3f &pos, PolygonMesh *parent_ = nullptr);
    Eigen::Vector3f position;
    Eigen::Vector3f normal;
    Eigen::Vector3f curvate_direction;
    Eigen::Vector2f tex;
    std::vector<Eigen::VectorXd> tex_coords;
    Skin skin;
    HalfEdgeEdge *edge;
    PolygonMesh *parent;
    int vertex_id;
    float curvate;
    bool isBoundary;

protected:
    void translateInRefFrameImpl(const Eigen::Vector3f &offset, const utils::Frame3f &ref_frame) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor, const utils::Frame3f &ref_frame) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation, const utils::Frame3f &ref_frame) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans, const utils::Frame3f &ref_frame) override;
};

/// intersection detail in vertex, edge and face
struct VertexRayIntersection : public PrimitiveRayIntersection {
    VertexRayIntersection() : PrimitiveRayIntersection(), vertex_id(-1) {}
    VertexRayIntersection(bool hit_, float step) : PrimitiveRayIntersection(hit_, step), vertex_id(-1) {}
    int vertex_id;
};

struct EdgeRayIntersection : public PrimitiveRayIntersection {
    EdgeRayIntersection() : PrimitiveRayIntersection(), edge_id(0) {}
    EdgeRayIntersection(bool hit_, float step) : PrimitiveRayIntersection(hit_, step), edge_id(0) {}
    uint64_t edge_id;
};

struct FaceRayIntersection : public PrimitiveRayIntersection {
    FaceRayIntersection() : PrimitiveRayIntersection(), face_id(-1) {}
    FaceRayIntersection(bool hit_, float step) : PrimitiveRayIntersection(hit_, step), face_id(-1) {}
    int face_id;
};

/// relation detail in vertex, edge and face
struct FaceRelationResult : public PrimitiveRelationResult {
    FaceRelationResult() : PrimitiveRelationResult() {}
    std::vector<int> face_id;
};

struct EdgeRelationResult : public PrimitiveRelationResult {
    EdgeRelationResult() : PrimitiveRelationResult() {}
    std::vector<uint64_t> edge_id;
};

struct VertexRelationResult : public PrimitiveRelationResult {
    VertexRelationResult() : PrimitiveRelationResult() {}
    std::vector<int> vertex_id;
};

} // namespace geometry

CLASS_REFLECTION(geometry::HalfEdgeFace)
INHERIT(BASE_CLASS(geometry::Primitive))
FIELD_BEGIN(geometry::HalfEdgeFace)
FIELD(normal, geometry::HalfEdgeFace, PROPERTY("Hint", "Face normal"), PROPERTY("Vectorf", 3))
FIELD_END CLASS_REFLECTION_END

CLASS_REFLECTION(geometry::HalfEdgeVertex) INHERIT(BASE_CLASS(geometry::Primitive))
    FIELD_BEGIN(geometry::HalfEdgeVertex) FIELD(position, geometry::HalfEdgeVertex, PROPERTY("Hint", "Vertex Position"),
                                                PROPERTY("Vectorf", 3)) FIELD_END CLASS_REFLECTION_END

} // namespace vernon

#endif
