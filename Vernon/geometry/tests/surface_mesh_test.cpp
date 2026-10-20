#include "geometry/surface_mesh/surface_mesh.h"
#include "tests/common.h"

using namespace vernon;
using namespace vernon::geometry;

class SurfaceMeshTest : public testing::Test {};

void meshCheck(const SurfaceMesh &mesh, const std::vector<Eigen::Vector3f> &vertices, bool cooked = false) {
    const auto *desc = mesh.immutableDescriptor();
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

TEST_F(SurfaceMeshTest, FacesWithoutAreaKeepNormalsFinite) {
    NonDeformableMesh mesh;
    auto *desc = mesh.getDescriptor();
    const std::vector<Eigen::Vector3f> vertices{
        Eigen::Vector3f(0, 0, 0),
        Eigen::Vector3f(1, 0, 0),
        Eigen::Vector3f(0, 1, 0),
        // Collinear with vertex 0, so face {0, 3, 4} has no area.
        Eigen::Vector3f(1, 1, 1),
        Eigen::Vector3f(2, 2, 2),
    };
    for (int i = 0; i < vertices.size(); ++i) {
        desc->addVertex(i, vertices[i]);
    }
    const FaceId lit = desc->addFace({0, 1, 2});
    desc->addFace({0, 3, 4});
    mesh.commitDescriptor();

    const VertexAttrTag smooth_tag{VertexAttrTag::Normal};
    const VertexAttrTag flat_tag{VertexAttrTag::Normal, 1};
    for (const auto &fid : mesh.faceIndice()) {
        for (const auto &vid : mesh.indexFace(fid).vertexIndice()) {
            const VertexAttr attr = mesh.faceVertexAttr(fid, vid);
            EXPECT_TRUE(attr.getAttr<f32>(smooth_tag).allFinite()) << "vertex " << vid;
            EXPECT_TRUE(attr.getAttr<f32>(flat_tag).allFinite()) << "vertex " << vid;
        }
    }
    // The face without area does not tilt the normal of the vertex it shares.
    EXPECT_TRUE(mesh.faceVertexAttr(lit, 0).getAttr<f32>(smooth_tag).isApprox(Eigen::Vector3f::UnitZ()));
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

// --- contractPair tests ---

namespace {

EditableMesh createDiamondMesh() {
    EditableMesh mesh;
    mesh.addVertex(0, Eigen::Vector3f(0, 0, 0));
    mesh.addVertex(1, Eigen::Vector3f(2, 0, 0));
    mesh.addVertex(2, Eigen::Vector3f(1, 1, 0));
    mesh.addVertex(3, Eigen::Vector3f(3, 0.5f, 0));
    mesh.addVertex(4, Eigen::Vector3f(1, -1, 0));
    mesh.addFace(0, {0, 1, 2});
    mesh.addFace(1, {1, 3, 2});
    mesh.addFace(2, {0, 4, 1});
    mesh.addFace(3, {1, 4, 3});
    mesh.build();
    return mesh;
}

} // namespace

TEST(ContractPairTest, ContractPairDiamond) {
    EditableMesh mesh = createDiamondMesh();

    auto *desc = mesh.getDescriptor();
    ASSERT_NE(desc, nullptr);
    EXPECT_EQ(desc->vertexNum(), 5);
    EXPECT_EQ(desc->faceNum(), 4);

    Eigen::Vector3f new_pos(1, 0, 0);
    desc->contractPair(0, 1, new_pos);

    EXPECT_EQ(desc->vertexNum(), 4);
    EXPECT_EQ(desc->faceNum(), 2);

    EXPECT_EQ(mesh.vertex(0), new_pos);
    const auto &topo = mesh.getDescriptor()->topo();
    EXPECT_EQ(topo.vertex(0)->disk_link.size(), 3);
    EXPECT_EQ(topo.vertex(1), nullptr);
    EXPECT_EQ(topo.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(topo.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(topo.vertex(4)->disk_link.size(), 2);
}

TEST(ContractPairTest, ContractPairUpdatesPosition) {
    EditableMesh mesh = createDiamondMesh();

    Eigen::Vector3f new_pos(0.7f, 0.3f, 0.1f);
    mesh.getDescriptor()->contractPair(0, 1, new_pos);

    EXPECT_TRUE(mesh.vertex(0).isApprox(new_pos));
}

TEST(ContractPairTest, ContractPairSurvivingFaceConsistency) {
    EditableMesh mesh = createDiamondMesh();

    mesh.getDescriptor()->contractPair(0, 1, Eigen::Vector3f(1, 0, 0));

    for (FaceId fid : mesh.faceIndice()) {
        const IndexFace &face = mesh.indexFace(fid);
        EXPECT_FALSE(face.triangles.empty());
        for (const auto &tri : face.triangles) {
            EXPECT_TRUE(mesh.vertexIndice().count(tri.a));
            EXPECT_TRUE(mesh.vertexIndice().count(tri.b));
            EXPECT_TRUE(mesh.vertexIndice().count(tri.c));
        }
    }
}

TEST(ContractPairTest, ContractPairVertexAndFaceCountCorrect) {
    EditableMesh mesh = createDiamondMesh();
    auto *desc = mesh.getDescriptor();

    size_t orig_vertices = desc->vertexNum();
    size_t orig_faces = desc->faceNum();

    desc->contractPair(0, 1, Eigen::Vector3f(1, 0, 0));

    EXPECT_EQ(desc->vertexNum(), orig_vertices - 1);
    EXPECT_EQ(desc->faceNum(), 2);
}
