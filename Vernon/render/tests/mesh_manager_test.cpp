// #include "geometry/surface_mesh/surface_mesh.h"
#include "render/pass/render_group.h"
#include "tests/common.h"
using namespace vernon;
using namespace vernon::geometry;

class MeshManagerTest : public vernon::AppTestEnvironment {};

void meshCheck(const SurfaceMesh &mesh, const std::vector<Eigen::Vector3f> &vertices) {
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.edgeNum(), 12);
    EXPECT_EQ(mesh.faceNum(), 6);

    EXPECT_EQ(mesh.center(), Eigen::Vector3f(0, 0, 0));

    EXPECT_EQ(mesh.model(), Eigen::Matrix4f::Identity());

    for (int i = 0; i < vertices.size(); ++i) {
        EXPECT_EQ(mesh.vertex(i), vertices[i]);
    }
    // check attr
    VertexAttrTag position_tag{VertexAttrTag::Position};
    VertexAttrTag normal_tag{VertexAttrTag::Normal};
    for (const auto &face : mesh.faces()) {
        for (const auto &vid : face.second.vertexIndice()) {
            VertexAttr attr = mesh.faceVertexAttr(face.first, vid);
            const auto &normal = attr.getAttr(normal_tag);
            const auto &position = attr.getAttr(position_tag);
            EXPECT_EQ(normal, face.second.normal);
            EXPECT_EQ(position, vertices[vid]);
        }
    }
}

TEST_F(MeshManagerTest, MeshManagerAttrCheck) {
    SurfaceMesh mesh;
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
    mesh.addFace({0, 1, 2, 3});
    // top face
    mesh.addFace({4, 5, 6, 7});
    // left face
    mesh.addFace({0, 3, 5, 4});
    // right face
    mesh.addFace({2, 1, 7, 6});
    // front face
    mesh.addFace({3, 2, 6, 5});
    // back face
    mesh.addFace({1, 0, 4, 7});

    render::MeshManager manager;
    manager.addSurfaceMesh(&mesh);
    // generate normal attr
    mesh.inferNormalFromPosition(true);
    // base mesh check
    meshCheck(mesh, vertices);
    // test mesh copy
    SurfaceMesh copy_mesh = mesh;
    meshCheck(copy_mesh, vertices);

    // test mesh move
    SurfaceMesh move_mesh = std::move(copy_mesh);
    meshCheck(move_mesh, vertices);
}