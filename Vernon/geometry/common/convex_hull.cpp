#include "convex_hull.h"

namespace Vernon {
namespace Geometry {

RayIntersectionf ConvexHull::intersection(const Ray3f &ray) {
    RayIntersectionf inter;
    mesh->rayIntersection(ray, inter);
    return inter;
}

} // namespace Geometry
} // namespace Vernon