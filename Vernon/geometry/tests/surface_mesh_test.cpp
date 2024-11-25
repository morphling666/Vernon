#include "arch/ui_system/application.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include <gtest/gtest.h>

using namespace Vernon::Geometry;

class SurfaceMeshTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.
    // ObjectLoaderTest() {}
    SurfaceMeshTest() : app("Test", 1024, 1024) {}
    Vernon::Application app;
};

TEST_F(SurfaceMeshTest, BuildMesh) {
    SurfaceMesh mesh;
    std::vector<FaceVertexAttr> attrs{
        FaceVertexAttr{0}, FaceVertexAttr{1}, FaceVertexAttr{2}, FaceVertexAttr{3},
        FaceVertexAttr{4}, FaceVertexAttr{5}, FaceVertexAttr{6}, FaceVertexAttr{7},
    };
    std::vector<Eigen::Vector3f> vertices{
        // bottom face vertex
        Eigen::Vector3f(-1, -1, -1),
        Eigen::Vector3f(1, -1, -1),
        Eigen::Vector3f(1, -1, 1),
        Eigen::Vector3f(-1, -1, 1),
        // top face vertex
        Eigen::Vector3f(-1, 1, -1),
        Eigen::Vector3f(-1, 1, 1),
        Eigen::Vector3f(1, 1, 1),
        Eigen::Vector3f(1, 1, -1),
    };
    // add vertex
    for (int i = 0; i < vertices.size(); ++i) {
        mesh.addVertex(i, vertices[i]);
    }

    // bottom face
    mesh.addFace({attrs[0], attrs[1], attrs[2], attrs[3]});
    // top face
    mesh.addFace({attrs[4], attrs[5], attrs[6], attrs[7]});
    // left face
    mesh.addFace({attrs[0], attrs[3], attrs[5], attrs[4]});
    // right face
    mesh.addFace({attrs[2], attrs[1], attrs[7], attrs[6]});
    // front face
    mesh.addFace({attrs[3], attrs[2], attrs[6], attrs[5]});
    // back face
    mesh.addFace({attrs[1], attrs[0], attrs[4], attrs[7]});
    // test base param
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.edgeNum(), 12);
    EXPECT_EQ(mesh.faceNum(), 6);

    EXPECT_EQ(mesh.center(), Eigen::Vector3f(0, 0, 0));

    // for (int i = 0; i < vertices.size(); ++i) {
    //     EXPECT_EQ(mesh.vertexAttr(i).position().value(), vertices[i]);
    // }
}