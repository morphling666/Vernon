#ifndef HALF_EDGE_H
#define HALF_EDGE_H

#include "geometry/primitive.h"
#include "skin.h"
#include <eigen3/Eigen/Eigen>

namespace Vernon {
namespace Geometry {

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
    std::vector<HalfEdgeVertex *> getVertices();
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
    void translateInRefFrameImpl(const Eigen::Vector3f &offset,
                                 const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor,
                             const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation,
                              const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans,
                                            const Utils::Framef &ref_frame = Utils::Framef{}) override;
};

class PolygonMesh;

struct HalfEdgeFace : public Primitive {
    HalfEdgeFace(int index, HalfEdgeEdge *e);
    std::vector<HalfEdgeVertex *> getVertices();
    std::vector<HalfEdgeEdge *> getEdges();
    std::vector<std::vector<int>> triangle_index;
    HalfEdgeEdge *edge;
    Eigen::Vector3f normal;
    int face_id;
    void rayIntersection(const Geometry::Ray3f &ray, Geometry::Intersection &intersection) override;
    void regionSelection(ViewField &region, SurfaceRelation &relation,
                         std::function<bool(SurfaceRelationType)> filter) override;

protected:
    void translateInRefFrameImpl(const Eigen::Vector3f &offset,
                                 const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor,
                             const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation,
                              const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans,
                                            const Utils::Framef &ref_frame = Utils::Framef{}) override;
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
    void translateInRefFrameImpl(const Eigen::Vector3f &offset,
                                 const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void scaleInRefFrameImpl(const Eigen::Vector3f &scale_factor,
                             const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void rotateInRefFrameImpl(const Eigen::Matrix3f &rotation,
                              const Utils::Framef &ref_frame = Utils::Framef{}) override;
    void homogeneousTransformInRefFrameImpl(const Eigen::Matrix4f &trans,
                                            const Utils::Framef &ref_frame = Utils::Framef{}) override;
};

} // namespace Geometry

CLASS_REFLECTION(Geometry::HalfEdgeFace)
INHERIT(BASE_CLASS(Geometry::Primitive))
FIELD_BEGIN(Geometry::HalfEdgeFace)
FIELD(normal, Geometry::HalfEdgeFace, PROPERTY("Hint", "Face normal"), PROPERTY("Vectorf", 3))
FIELD_END CLASS_REFLECTION_END

    CLASS_REFLECTION(Geometry::HalfEdgeVertex) INHERIT(BASE_CLASS(Geometry::Primitive))
        FIELD_BEGIN(Geometry::HalfEdgeVertex)
            FIELD(position, Geometry::HalfEdgeVertex, PROPERTY("Hint", "Vertex Position"),
                  PROPERTY("Vectorf", 3)) FIELD_END CLASS_REFLECTION_END

} // namespace Vernon

#endif
