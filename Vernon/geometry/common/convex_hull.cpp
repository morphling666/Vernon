#include "convex_hull.h"

namespace vernon {
namespace geometry {

RayIntersectionf ConvexHull::intersection(const Ray3f &ray) {
    RayIntersectionf inter;
    // mesh->rayIntersection(ray, inter);
    return inter;
}

ConvexHull::ConvexHull(const ConvexHull &convex_hull) { *this = convex_hull; }

ConvexHull &ConvexHull::operator=(const ConvexHull &convex_hull) {
    mesh_ = convex_hull.mesh_;
    return *this;
}

} // namespace geometry
} // namespace vernon