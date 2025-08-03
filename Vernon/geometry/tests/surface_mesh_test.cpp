#include "geometry/surface_mesh/surface_mesh.h"
#include "tests/common.h"

using namespace vernon::geometry;

// class SurfaceMeshTest : public vernon::AppTestEnvironment {};
class SurfaceMeshTest : public testing::Test {};

void meshCheck(const SurfaceMesh &mesh, const std::vector<Eigen::Vector3f> &vertices, bool cooked = false) {
    const auto *desc = mesh.getDescriptor();
    if (!cooked) {
        EXPECT_EQ(desc->vertexNum(), 8);
        EXPECT_EQ(desc->edgeNum(), 12);
        EXPECT_EQ(desc->faceNum(), 6);
    } else {
        EXPECT_EQ(desc, nullptr);
    }

    EXPECT_EQ(mesh.center(), Eigen::Vector3f(0, 0, 0));

    for (int i = 0; i < vertices.size(); ++i) {
        EXPECT_EQ(mesh.vertex(i), vertices[i]);
    }
    // check attr
    VertexAttrTag position_tag{VertexAttrTag::Position};
    // check flatten normal
    VertexAttrTag normal_tag{VertexAttrTag::Normal, 1};
    for (const auto &fid : mesh.faceIndice()) {
        auto const &index_face = mesh.indexFace(fid);
        for (const auto &vid : index_face.vertexIndice()) {
            VertexAttr attr = mesh.faceVertexAttr(fid, vid);
            const auto &normal = attr.getAttr(normal_tag);
            const auto &position = attr.getAttr(position_tag);
            EXPECT_EQ(normal, index_face.normal());
            EXPECT_EQ(position, vertices[vid]);
        }
    }
}

TEST_F(SurfaceMeshTest, BuildMesh) {
    // SurfaceMesh mesh;
    NonDeformableMesh mesh;
    auto *desc = mesh.getDescriptor();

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
        desc->addVertex(i, vertices[i]);
    }

    // bottom face
    desc->addFace({0, 1, 2, 3});
    // top face
    desc->addFace({4, 5, 6, 7});
    // left face
    desc->addFace({0, 3, 5, 4});
    // right face
    desc->addFace({2, 1, 7, 6});
    // front face
    desc->addFace({3, 2, 6, 5});
    // back face
    desc->addFace({1, 0, 4, 7});
    // commit descriptor
    mesh.commitDescriptor();
    // base mesh check
    meshCheck(mesh, vertices);
    // test mesh copy
    NonDeformableMesh copy_mesh = mesh;
    meshCheck(copy_mesh, vertices);

    // test mesh move
    NonDeformableMesh move_mesh = std::move(copy_mesh);
    meshCheck(move_mesh, vertices);

    mesh.build();
    // test mesh copy after mesh cooked
    NonDeformableMesh copy_cooked_mesh = mesh;
    meshCheck(copy_cooked_mesh, vertices, true);

    // test mesh move
    NonDeformableMesh move_cooked_mesh = std::move(copy_cooked_mesh);
    meshCheck(move_cooked_mesh, vertices, true);
}
