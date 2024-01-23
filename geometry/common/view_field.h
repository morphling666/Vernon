#ifndef VIEW_FIELD_H
#define VIEW_FIELD_H

#include "boundbox.h"
#include "implicit_surface.h"
#include <iostream>

namespace Vernon {
namespace Geometry {

enum SurfaceRelationType { ABOVE, INTERSECT, BELOW };

enum RelationType {
    BASIC_RELATION,
    OBJECT_RELATION,
    CURVE_RELATION,
    MESHFACE_RELATION,
    MESHEDGE_RELATION,
    MESHVERTEX_RELATION,
};

struct SurfaceRelation {
    SurfaceRelation() : type(BASIC_RELATION) {}
    std::vector<SurfaceRelationType> relation;
    RelationType type;
};

class PlaneSurface : public ImplicitSurface {
public:
    PlaneSurface() : normal(Eigen::Vector3f(0.0, 1.0, 0.0)), distance(0.0f) {}
    PlaneSurface(const Eigen::Vector3f &point, const Eigen::Vector3f &norm) {
        normal = norm.normalized();
        distance = normal.dot(point);
    }
    float compute(const Eigen::Vector3f &v) override { return normal.dot(v) - distance; }
    template <typename T> SurfaceRelationType checkCollision(const BoundBox3<T> &box) {
        const Eigen::Vector3<T> &center = box.center();
        Eigen::Vector3<T> extents = box.maxVertex() - box.center();
        const float r = extents.x() * std::abs(normal.x()) + extents.y() * std::abs(normal.y()) +
                        extents.z() * std::abs(normal.z());
        float dist = compute(center);
        if (std::abs(dist) <= r)
            return INTERSECT;
        else if (dist > r)
            return ABOVE;
        return BELOW;
    }
    SurfaceRelationType checkCollision(const Eigen::Vector3f &position) {
        float dist = compute(position);
        if (dist < 0)
            return BELOW;
        else if (dist > 0)
            return ABOVE;
        return INTERSECT;
    }
    friend std::ostream &operator<<(std::ostream &o, const PlaneSurface &surface) {
        o << "normal=" << surface.normal << std::endl;
        o << "distance=" << surface.distance << std::endl;
        return o;
    }
    ~PlaneSurface() {}
    // distance to origin
    Eigen::Vector3f normal;
    float distance;
};

struct ViewField {
    template <typename T> SurfaceRelationType checkCollision(const BoundBox3<T> &box) {
        if (near_plane.checkCollision(box) == ABOVE || far_plane.checkCollision(box) == ABOVE ||
            left_plane.checkCollision(box) == ABOVE || right_plane.checkCollision(box) == ABOVE ||
            top_plane.checkCollision(box) == ABOVE || bottom_plane.checkCollision(box) == ABOVE)
            return ABOVE;
        else if (near_plane.checkCollision(box) == BELOW && far_plane.checkCollision(box) == BELOW &&
                 left_plane.checkCollision(box) == BELOW && right_plane.checkCollision(box) == BELOW &&
                 top_plane.checkCollision(box) == BELOW && bottom_plane.checkCollision(box) == BELOW)
            return BELOW;
        else
            return INTERSECT;
    }
    SurfaceRelationType checkCollision(const Eigen::Vector3f &position) {
        if (near_plane.checkCollision(position) == ABOVE || far_plane.checkCollision(position) == ABOVE ||
            left_plane.checkCollision(position) == ABOVE || right_plane.checkCollision(position) == ABOVE ||
            top_plane.checkCollision(position) == ABOVE || bottom_plane.checkCollision(position) == ABOVE)
            return ABOVE;
        else if (near_plane.checkCollision(position) == BELOW && far_plane.checkCollision(position) == BELOW &&
                 left_plane.checkCollision(position) == BELOW && right_plane.checkCollision(position) == BELOW &&
                 top_plane.checkCollision(position) == BELOW && bottom_plane.checkCollision(position) == BELOW)
            return BELOW;
        else
            return INTERSECT;
    }
    PlaneSurface left_plane;
    PlaneSurface right_plane;
    PlaneSurface bottom_plane;
    PlaneSurface top_plane;
    PlaneSurface near_plane;
    PlaneSurface far_plane;
};

using RegionSelectFunction =
    std::function<void(ViewField &, SurfaceRelation &, std::function<bool(SurfaceRelationType)>)>;

} // namespace Geometry
} // namespace Vernon

#endif
