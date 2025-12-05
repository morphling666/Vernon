#include "geometry/algorithm/quick_hull.h"
#include "geometry/surface_mesh/box_mesh.h"
#include <gtest/gtest.h>
using namespace vernon;

TEST(QuickHullTest, AlgorithmValidate) {
    geometry::NonDeformableMesh mesh;
    geometry::BoxMeshCreator creator;
    creator.build(&mesh);
    // Test quick hull algorithm
    geometry::QuickHull quick_hull(mesh);
    geometry::NonDeformableMesh convex;
    quick_hull >> convex;
    // box convex still be box
    EXPECT_EQ(convex.vertexIndice().size(), 8);
}