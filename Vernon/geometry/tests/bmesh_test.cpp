#include "geometry/surface_mesh/mesh_topo.h"
#include <gtest/gtest.h>

using namespace Vernon::Geometry;

///     1   6
///    /|  /|
///  2/_|0/_|5
///  | /|  /
/// 3|/_|4/
TEST(BMeshTest, BuildMesh) {
    BMesh mesh;
    int vertex_num = 7;
    for (int i = 0; i < vertex_num; ++i)
        mesh.addVertex(i);
    FaceId face_id = 0;
    mesh.addFace(face_id++, {0, 1, 2});
    mesh.addFace(face_id++, {0, 3, 4});
    mesh.addFace(face_id++, {0, 5, 6});
    mesh.addFace(face_id++, {0, 2, 3});
    mesh.addFace(face_id++, {0, 4, 5});

    // for (auto &node: mesh.vertex(0)->disk_link.nodes()) {
    //     std::cout << "1. v0 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(1)->disk_link.nodes()) {
    //     std::cout << "1. v1 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(2)->disk_link.nodes()) {
    //     std::cout << "1. v2 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(3)->disk_link.nodes()) {
    //     std::cout << "1. v3 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(4)->disk_link.nodes()) {
    //     std::cout << "1. v4 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(5)->disk_link.nodes()) {
    //     std::cout << "1. v5 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(6)->disk_link.nodes()) {
    //     std::cout << "1. v6 disk node:" << node.first->vertex_id << std::endl;
    // }
    // expect
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 6);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    // radial partial edge of face 0
    EXPECT_EQ(mesh.partialEdge(0, 1, 0)->radialSize(), 1);
    EXPECT_EQ(mesh.partialEdge(1, 2, 0)->radialSize(), 1);
    EXPECT_EQ(mesh.partialEdge(2, 0, 0)->radialSize(), 2);
    // face partial edge of face 0
    EXPECT_EQ(mesh.partialEdge(0, 1, 0)->faceSize(), 3);
    EXPECT_EQ(mesh.partialEdge(1, 2, 0)->faceSize(), 3);
    EXPECT_EQ(mesh.partialEdge(2, 0, 0)->faceSize(), 3);

    // for (auto &loop: mesh.face(0)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "1. f0 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(1)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "1. f1 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(2)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "1. f2 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(3)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "1. f3 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(4)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "1. f4 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // delete edge test
    mesh.removeFace(2);
    // for (auto &loop: mesh.face(0)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "2. f0 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(1)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "2. f1 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(3)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "2. f3 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(4)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "2. f4 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &node: mesh.vertex(0)->disk_link.nodes()) {
    //     std::cout << "2. v0 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(1)->disk_link.nodes()) {
    //     std::cout << "2. v1 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(2)->disk_link.nodes()) {
    //     std::cout << "2. v2 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(3)->disk_link.nodes()) {
    //     std::cout << "2. v3 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(4)->disk_link.nodes()) {
    //     std::cout << "2. v4 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(5)->disk_link.nodes()) {
    //     std::cout << "2. v5 disk node:" << node.first->vertex_id << std::endl;
    // }
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh.vertex(6) == nullptr);
    EXPECT_TRUE(mesh.isManifold());

    mesh.removeFace(3);
    // for (auto &loop: mesh.face(0)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "3. f0 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(1)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "3. f1 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &loop: mesh.face(4)->loops) {
    //     for (auto &pe: loop->faceCircle()) {
    //         std::cout << "3. f4 circle node:" << pe->v->vertex_id << std::endl;
    //     }
    // }
    // for (auto &node: mesh.vertex(0)->disk_link.nodes()) {
    //     std::cout << "3. v0 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(1)->disk_link.nodes()) {
    //     std::cout << "3. v1 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(2)->disk_link.nodes()) {
    //     std::cout << "3. v2 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(3)->disk_link.nodes()) {
    //     std::cout << "4. v3 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(4)->disk_link.nodes()) {
    //     std::cout << "3. v4 disk node:" << node.first->vertex_id << std::endl;
    // }
    // for (auto &node: mesh.vertex(5)->disk_link.nodes()) {
    //     std::cout << "3. v5 disk node:" << node.first->vertex_id << std::endl;
    // }
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_FALSE(mesh.isManifold());

    mesh.removeFace(1);
    for (auto &node : mesh.vertex(0)->disk_link.nodes()) {
        std::cout << "4. v0 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(1)->disk_link.nodes()) {
        std::cout << "4. v1 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(2)->disk_link.nodes()) {
        std::cout << "4. v2 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(4)->disk_link.nodes()) {
        std::cout << "4. v4 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(5)->disk_link.nodes()) {
        std::cout << "4. v5 disk node:" << node.first->vertex_id << std::endl;
    }
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 4);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh.vertex(3) == nullptr);
    EXPECT_FALSE(mesh.isManifold());

    mesh.removeFace(4);
    for (auto &node : mesh.vertex(0)->disk_link.nodes()) {
        std::cout << "5. v0 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(1)->disk_link.nodes()) {
        std::cout << "5. v1 disk node:" << node.first->vertex_id << std::endl;
    }
    for (auto &node : mesh.vertex(2)->disk_link.nodes()) {
        std::cout << "5. v2 disk node:" << node.first->vertex_id << std::endl;
    }
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_TRUE(mesh.vertex(4) == nullptr);
    EXPECT_TRUE(mesh.vertex(5) == nullptr);
    EXPECT_TRUE(mesh.isManifold());

    mesh.removeFace(0);
    EXPECT_TRUE(mesh.vertex(0) == nullptr);
    EXPECT_TRUE(mesh.vertex(1) == nullptr);
    EXPECT_TRUE(mesh.vertex(2) == nullptr);
    EXPECT_TRUE(mesh.isManifold());
}

TEST(BMeshTest, MeshCopy) {
    BMesh mesh;
    int vertex_num = 7;
    for (int i = 0; i < vertex_num; ++i)
        mesh.addVertex(i);
    FaceId face_id = 0;
    mesh.addFace(face_id++, {0, 1, 2});
    mesh.addFace(face_id++, {0, 3, 4});
    mesh.addFace(face_id++, {0, 5, 6});
    mesh.addFace(face_id++, {0, 2, 3});
    mesh.addFace(face_id++, {0, 4, 5});

    BMesh mesh_copy(mesh);

    EXPECT_TRUE(mesh_copy.isManifold());
    EXPECT_EQ(mesh_copy.vertex(0)->disk_link.size(), 6);
    EXPECT_EQ(mesh_copy.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_copy.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh_copy.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh_copy.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_copy.vertex(5)->disk_link.size(), 3);
    EXPECT_EQ(mesh_copy.vertex(6)->disk_link.size(), 2);
}

TEST(BMeshTest, MeshMove) {
    BMesh mesh;
    int vertex_num = 7;
    for (int i = 0; i < vertex_num; ++i)
        mesh.addVertex(i);
    FaceId face_id = 0;
    mesh.addFace(face_id++, {0, 1, 2});
    mesh.addFace(face_id++, {0, 3, 4});
    mesh.addFace(face_id++, {0, 5, 6});
    mesh.addFace(face_id++, {0, 2, 3});
    mesh.addFace(face_id++, {0, 4, 5});

    BMesh mesh_move(std::move(mesh));

    EXPECT_TRUE(mesh_move.isManifold());
    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 6);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(6)->disk_link.size(), 2);

    // delete edge test
    mesh_move.removeFace(2);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(6) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());

    mesh_move.removeFace(3);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_FALSE(mesh_move.isManifold());

    mesh_move.removeFace(1);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 4);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(3) == nullptr);
    EXPECT_FALSE(mesh_move.isManifold());

    mesh_move.removeFace(4);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(4) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(5) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());

    mesh_move.removeFace(0);
    EXPECT_TRUE(mesh_move.vertex(0) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(1) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(2) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());
}

TEST(BMeshTest, RemoveEdge) {
    ////  6_______1_______0
    ///   |  9 __2|__3    |
    ///  7|__8|      |4__5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    BMesh mesh;
    int vertex_num = 17;
    for (int i = 0; i < vertex_num; ++i)
        mesh.addVertex(i);
    FaceId face_id = 0;
    mesh.addFace(face_id++, {0, 1, 2, 3, 4, 5});
    mesh.addFace(face_id++, {1, 6, 7, 8, 9, 2});
    mesh.addFace(face_id++, {8, 7, 10, 11, 12, 13, 14});
    mesh.addFace(face_id++, {5, 4, 15, 13, 12, 11, 16});
    mesh.addFace(face_id++, {3, 2, 9, 8, 14, 13, 15, 4});

    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 17);
    EXPECT_EQ(mesh.edgeNum(), 21);
    EXPECT_EQ(mesh.faceNum(), 5);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.removeEdge(4, 5);
    ////  6_______1_______0
    ///   |  9 __2|__3    |
    ///  7|__8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 17);
    EXPECT_EQ(mesh.edgeNum(), 20);
    EXPECT_EQ(mesh.faceNum(), 4);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.removeEdge(1, 2);
    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|__8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 17);
    EXPECT_EQ(mesh.edgeNum(), 19);
    EXPECT_EQ(mesh.faceNum(), 3);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.removeEdge(7, 8);
    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|  8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 17);
    EXPECT_EQ(mesh.edgeNum(), 18);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.removeEdge(12, 11);
    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|  8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______________|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 17);
    EXPECT_EQ(mesh.edgeNum(), 17);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 1);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.removeEdge(12, 13);
    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|  8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |               |
    /// 10|_______________|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 16);
    EXPECT_EQ(mesh.edgeNum(), 16);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(12), nullptr);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(14)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);
}
