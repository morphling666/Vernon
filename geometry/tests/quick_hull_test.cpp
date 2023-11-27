#include "geometry/algorithm/quick_hull.h"

int main() {
    Vernon::Geometry::PolygonMesh mesh("../../models/bunny.obj");
    Vernon::Geometry::QuickHull quick_hull(&mesh);
    Vernon::Geometry::PolygonMesh *convex = quick_hull.generate();
    delete convex;
    return 0;
}