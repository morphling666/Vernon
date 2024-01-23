#include "convex_hull.h"

namespace Vernon {
namespace Geometry {

Intersection ConvexHull::intersection(const Ray3f &ray) {
    Intersection inter;
    mesh->ray_intersection(ray, inter);
    return inter;
}

} // namespace Geometry
} // namespace Vernon