#include "render/pass/render_group.h"
#include "tests/common.h"
using namespace vernon;
using namespace vernon::geometry;

class MeshManagerTest : public vernon::AppTestEnvironment {};

void meshCheck(const SurfaceMesh &mesh, const std::vector<Eigen::Vector3f> &vertices) {
    const auto *desc = mesh.getDescriptor();

    EXPECT_EQ(desc->vertexNum(), 8);
    EXPECT_EQ(desc->edgeNum(), 12);
    EXPECT_EQ(desc->faceNum(), 6);

    EXPECT_EQ(mesh.center(), Eigen::Vector3f(0, 0, 0));

    for (int i = 0; i < vertices.size(); ++i) {
        EXPECT_EQ(mesh.vertex(i), vertices[i]);
    }
    // check attr
    VertexAttrTag position_tag{VertexAttrTag::Position};
    // check flatten normal
    VertexAttrTag normal_tag{VertexAttrTag::Normal, 1};
    for (const auto &fid : mesh.faceIndice()) {
        const auto &face = mesh.indexFace(fid);
        for (const auto &vid : face.vertexIndice()) {
            VertexAttr attr = mesh.faceVertexAttr(fid, vid);
            Eigen::Vector3f normal = attr.getAttr<f32>(normal_tag);
            Eigen::Vector3f position = attr.getAttr<f32>(position_tag);
            EXPECT_EQ(normal, face.normal());
            EXPECT_EQ(position, vertices[vid]);
        }
    }
}

TEST_F(MeshManagerTest, MeshManagerAttrCheck) {
    NonDeformableMeshComponent comp;
    auto mesh = std::make_shared<NonDeformableMesh>();
    comp.setMesh(mesh);
    auto *desc = mesh->getDescriptor();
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

    render::SurfaceMeshInstanceRenderer renderer;
    renderer.addSurfaceMeshComponent(&comp);
    // generate normal attr
    mesh->commitDescriptor();
    // base mesh check
    meshCheck(*mesh, vertices);
    // test mesh copy
    NonDeformableMesh copy_mesh = *mesh;
    meshCheck(copy_mesh, vertices);

    // test mesh move
    NonDeformableMesh move_mesh = std::move(copy_mesh);
    meshCheck(move_mesh, vertices);
}