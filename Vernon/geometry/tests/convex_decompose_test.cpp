#include "geometry/algorithm/convex_decompose.h"
#include "geometry/surface_mesh/box_mesh.h"
#include "geometry/surface_mesh/sphere_mesh.h"
#include <gtest/gtest.h>
using namespace vernon::geometry;

TEST(ConvexDecomposeTest, SurfaceMeshDecompose) {
    // ConvexDecomposition
    ConvexDecomposition::Parameters params;
    ConvexDecomposition algo(params);
    // 1. Test box mesh
    BoxMeshCreator box_creator;
    NonDeformableMesh box_mesh;
    box_creator.build(&box_mesh);
    algo.decompose(box_mesh);
    // 2. Test sphere mesh
    SphereMeshCreator sphere_creator(2.0);
    NonDeformableMesh sphere_mesh;
    sphere_creator.build(&sphere_mesh);
    algo.decompose(sphere_mesh);
}