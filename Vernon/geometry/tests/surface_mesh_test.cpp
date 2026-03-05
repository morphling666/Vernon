#include "geometry/surface_mesh/surface_mesh.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::geometry;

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
            const auto &normal = attr.getAttr<f32>(normal_tag);
            const auto &position = attr.getAttr<f32>(position_tag);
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

TEST(VertexAttrBufferTest, ReadWrite) {
    VertexAttrBuffer pos_buf(VertexAttrTag::Position);
    pos_buf.append<f32>(Eigen::Vector3f(1, 2, 3));
    pos_buf.append<f32>(Eigen::Vector3f(4, 5, 1));
    pos_buf.append<f32>(Eigen::Vector3f(7, 6, 9));
    EXPECT_EQ(pos_buf.getAttr<f32>(0), Eigen::Vector3f(1, 2, 3));
    EXPECT_EQ(pos_buf.getAttr<f32>(1), Eigen::Vector3f(4, 5, 1));
    EXPECT_EQ(pos_buf.getAttr<f32>(2), Eigen::Vector3f(7, 6, 9));
    EXPECT_EQ(pos_buf.size(), 3);
    EXPECT_EQ(pos_buf.elemNum(), 3);

    pos_buf.setAttr<f32>(0, Eigen::Vector3f(3, 4, 3));
    EXPECT_EQ(pos_buf.getAttr<f32>(0), Eigen::Vector3f(3, 4, 3));
    pos_buf.pop_back();
    EXPECT_EQ(pos_buf.size(), 2);

    VertexAttrBuffer joint_buf(VertexAttrTag::JointIndex);
    joint_buf.append<i32>(Eigen::Vector4i(1, 2, 3, 4));
    joint_buf.append<i32>(Eigen::Vector4i(4, 5, 1, 5));
    joint_buf.append<i32>(Eigen::Vector4i(7, 6, 9, 7));

    EXPECT_EQ(joint_buf.getAttr<i32>(0), Eigen::Vector4i(1, 2, 3, 4));
    EXPECT_EQ(joint_buf.getAttr<i32>(1), Eigen::Vector4i(4, 5, 1, 5));
    EXPECT_EQ(joint_buf.getAttr<i32>(2), Eigen::Vector4i(7, 6, 9, 7));
    EXPECT_EQ(joint_buf.size(), 3);
    EXPECT_EQ(joint_buf.elemNum(), 4);
    joint_buf.swap(2, 1);
    EXPECT_EQ(joint_buf.getAttr<i32>(1), Eigen::Vector4i(7, 6, 9, 7));
    EXPECT_EQ(joint_buf.getAttr<i32>(2), Eigen::Vector4i(4, 5, 1, 5));

    joint_buf.clear();
    EXPECT_EQ(joint_buf.size(), 0);

    VertexAttr attrs;
    attrs.setAttr<f32>(VertexAttrTag(VertexAttrTag::Position), Eigen::Vector3f(1, 2, 3));
    attrs.setAttr<i32>(VertexAttrTag(VertexAttrTag::JointIndex), Eigen::Vector4i(4, 2, 1, 3));

    EXPECT_EQ(attrs.getAttr<f32>(VertexAttrTag(VertexAttrTag::Position)), Eigen::Vector3f(1, 2, 3));
    EXPECT_EQ(attrs.getAttr<i32>(VertexAttrTag(VertexAttrTag::JointIndex)), Eigen::Vector4i(4, 2, 1, 3));
}
