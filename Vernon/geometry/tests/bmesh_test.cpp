#include "geometry/surface_mesh/bmesh.h"
#include <gtest/gtest.h>

using namespace vernon::geometry;

///     1   6
///    /|  /|
///  2/_|0/_|5
///  | /|  /
/// 3|/_|4/
TEST(BMeshTest, BuildMesh) {
    BMesh mesh;
    int vertex_num = 7;
    for (int i = 0; i < vertex_num; ++i) {
        mesh.addVertex(i);
    }
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({0, 3, 4});
    BMeshFace *f2 = mesh.addFace({0, 5, 6});
    BMeshFace *f3 = mesh.addFace({0, 2, 3});
    BMeshFace *f4 = mesh.addFace({0, 4, 5});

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
    EXPECT_EQ(mesh.partialEdge(0, 1, f0)->radialSize(), 1);
    EXPECT_EQ(mesh.partialEdge(1, 2, f0)->radialSize(), 1);
    EXPECT_EQ(mesh.partialEdge(2, 0, f0)->radialSize(), 2);
    // face partial edge of face 0
    EXPECT_EQ(mesh.partialEdge(0, 1, f0)->faceSize(), 3);
    EXPECT_EQ(mesh.partialEdge(1, 2, f0)->faceSize(), 3);
    EXPECT_EQ(mesh.partialEdge(2, 0, f0)->faceSize(), 3);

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
    mesh.removeFace(f2);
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

    mesh.removeFace(f3);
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

    mesh.removeFace(f1);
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

    mesh.removeFace(f4);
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

    mesh.removeFace(f0);
    EXPECT_TRUE(mesh.vertex(0) == nullptr);
    EXPECT_TRUE(mesh.vertex(1) == nullptr);
    EXPECT_TRUE(mesh.vertex(2) == nullptr);
    EXPECT_TRUE(mesh.isManifold());
}

TEST(BMeshTest, MeshCopy) {
    BMesh mesh;
    int vertex_num = 7;
    for (int i = 0; i < vertex_num; ++i) {
        mesh.addVertex(i);
    }

    mesh.addFace({0, 1, 2});
    mesh.addFace({0, 3, 4});
    mesh.addFace({0, 5, 6});
    mesh.addFace({0, 2, 3});
    mesh.addFace({0, 4, 5});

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
    for (int i = 0; i < vertex_num; ++i) {
        mesh.addVertex(i);
    }

    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({0, 3, 4});
    BMeshFace *f2 = mesh.addFace({0, 5, 6});
    BMeshFace *f3 = mesh.addFace({0, 2, 3});
    BMeshFace *f4 = mesh.addFace({0, 4, 5});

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
    mesh_move.removeFace(f2);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(6) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());

    mesh_move.removeFace(f3);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 5);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 3);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_FALSE(mesh_move.isManifold());

    mesh_move.removeFace(f1);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 4);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(5)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(3) == nullptr);
    EXPECT_FALSE(mesh_move.isManifold());

    mesh_move.removeFace(f4);

    EXPECT_EQ(mesh_move.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh_move.vertex(2)->disk_link.size(), 2);
    EXPECT_TRUE(mesh_move.vertex(4) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(5) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());

    mesh_move.removeFace(f0);
    EXPECT_TRUE(mesh_move.vertex(0) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(1) == nullptr);
    EXPECT_TRUE(mesh_move.vertex(2) == nullptr);
    EXPECT_TRUE(mesh_move.isManifold());
}

TEST(BMeshTest, DissolveEdgeCommon) {
    ////  6_______1_______0
    ///   |  9 __2|__3    |
    ///  7|__8|      |4__5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    BMesh mesh;
    int vertex_num = 17;
    for (int i = 0; i < vertex_num; ++i) {
        mesh.addVertex(i);
    }
    BMeshFace *f0 = mesh.addFace({0, 1, 2, 3, 4, 5});
    BMeshFace *f1 = mesh.addFace({1, 6, 7, 8, 9, 2});
    BMeshFace *f2 = mesh.addFace({8, 7, 10, 11, 12, 13, 14});
    BMeshFace *f3 = mesh.addFace({5, 4, 15, 13, 12, 11, 16});
    BMeshFace *f4 = mesh.addFace({3, 2, 9, 8, 14, 13, 15, 4});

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

    mesh.dissolveEdge(4, 5);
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

    mesh.dissolveEdge(1, 2);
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

    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|__8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    /// reject: Produce non-simple loop if dissolve edge
    EXPECT_TRUE(mesh.dissolveEdge(7, 8) == nullptr);

    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|__8|      |4  5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    /// reject: Produce non-simple loop if dissolve edge
    EXPECT_TRUE(mesh.dissolveEdge(12, 11) == nullptr);

    mesh.dissolveEdge(13, 14);
    ////  6_______1_______0
    ///   |  9 ___2__3    |
    ///  7|__8|      |4  5|
    ///   |      13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 16);
    EXPECT_EQ(mesh.edgeNum(), 17);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(8)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(9)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(12)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(13)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(14), nullptr);
    EXPECT_EQ(mesh.vertex(15)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    mesh.dissolveEdge(2, 3);
    ////  6_______1_______0
    ///   |               |
    ///  7|              5|
    ///   |               |
    ///   |               |
    /// 10|_______________|
    ///          11      16
    EXPECT_TRUE(mesh.isManifold());
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.edgeNum(), 8);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2), nullptr);
    EXPECT_EQ(mesh.vertex(3), nullptr);
    EXPECT_EQ(mesh.vertex(4), nullptr);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(6)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(7)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(8), nullptr);
    EXPECT_EQ(mesh.vertex(9), nullptr);
    EXPECT_EQ(mesh.vertex(10)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(11)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(12), nullptr);
    EXPECT_EQ(mesh.vertex(13), nullptr);
    EXPECT_EQ(mesh.vertex(14), nullptr);
    EXPECT_EQ(mesh.vertex(15), nullptr);
    EXPECT_EQ(mesh.vertex(16)->disk_link.size(), 2);

    // reject: cannot dissolve boundary edge
    EXPECT_EQ(mesh.dissolveEdge(0, 1), nullptr);
}

// --- mergeVertices tests ---

TEST(BMeshTest, MergeAdjacentVerticesDiamond) {
    //     2
    //    /|\       .
    //   / | \      .
    //  0--1--3
    //   \ | /      .
    //    \|/       .
    //     4
    BMesh mesh;
    for (int i = 0; i < 5; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({1, 3, 2});
    BMeshFace *f2 = mesh.addFace({0, 4, 1});
    BMeshFace *f3 = mesh.addFace({1, 4, 3});

    EXPECT_EQ(mesh.vertexNum(), 5);
    EXPECT_EQ(mesh.faceNum(), 4);
    EXPECT_EQ(mesh.edgeNum(), 8);

    mesh.mergeVertices(0, 1);
    //     2
    //    / \       .
    //   /   \      .
    //  0-----3
    //   \   /      .
    //    \ /       .
    //     4
    EXPECT_EQ(mesh.vertexNum(), 4);
    EXPECT_EQ(mesh.edgeNum(), 5);
    EXPECT_EQ(mesh.faceNum(), 2);

    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(1), nullptr);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3)->disk_link.size(), 3);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
}

TEST(BMeshTest, MergeNonAdjacentVertices) {
    BMesh mesh;
    for (int i = 0; i < 6; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({3, 4, 5});

    EXPECT_EQ(mesh.vertexNum(), 6);
    EXPECT_EQ(mesh.faceNum(), 2);

    mesh.mergeVertices(0, 3);
    //     2
    //    / \       .
    //   /   \      .
    //  0-----1
    //  |\          .
    //  | \         .
    //  4--5
    EXPECT_EQ(mesh.vertexNum(), 5);
    EXPECT_EQ(mesh.edgeNum(), 6);
    EXPECT_EQ(mesh.faceNum(), 2);

    EXPECT_EQ(mesh.vertex(0)->disk_link.size(), 4);
    EXPECT_EQ(mesh.vertex(1)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(2)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(3), nullptr);
    EXPECT_EQ(mesh.vertex(4)->disk_link.size(), 2);
    EXPECT_EQ(mesh.vertex(5)->disk_link.size(), 2);
}

TEST(BMeshTest, MergeVerticesSameVertexNoOp) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});

    mesh.mergeVertices(0, 0);

    EXPECT_EQ(mesh.vertexNum(), 3);
    EXPECT_EQ(mesh.edgeNum(), 3);
    EXPECT_EQ(mesh.faceNum(), 1);
}

TEST(BMeshTest, MergeVerticesNonExistentNoOp) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});

    mesh.mergeVertices(0, 999);

    EXPECT_EQ(mesh.vertexNum(), 3);
    EXPECT_EQ(mesh.edgeNum(), 3);
    EXPECT_EQ(mesh.faceNum(), 1);
}

TEST(BMeshTest, MergeVerticesNoStaleReferences) {
    //     2
    //    /|\       .
    //   / | \      .
    //  0--1--3
    //   \ | /      .
    //    \|/       .
    //     4
    BMesh mesh;
    for (int i = 0; i < 5; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({1, 3, 2});
    BMeshFace *f2 = mesh.addFace({0, 4, 1});
    BMeshFace *f3 = mesh.addFace({1, 4, 3});

    mesh.mergeVertices(0, 1);
    //     2
    //    / \       .
    //   /   \      .
    //  0-----3
    //   \   /      .
    //    \ /       .
    //     4
    EXPECT_EQ(mesh.vertex(1), nullptr);

    for (const auto &[edge, _] : mesh.edges()) {
        EXPECT_NE(edge.u, 1);
        EXPECT_NE(edge.v, 1);
    }
}

TEST(BMeshTest, MergeVerticesDiskLinkConsistency) {
    BMesh mesh;
    for (int i = 0; i < 5; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({1, 3, 2});
    BMeshFace *f2 = mesh.addFace({0, 4, 1});
    BMeshFace *f3 = mesh.addFace({1, 4, 3});

    mesh.mergeVertices(0, 1);

    const BMeshVertex *v0 = mesh.vertex(0);
    ASSERT_NE(v0, nullptr);

    for (const auto &[node, _] : v0->disk_link.nodes()) {
        EXPECT_NE(node->vertex_id, 1);
    }

    bool has2 = false, has3 = false, has4 = false;
    for (const auto &[node, _] : v0->disk_link.nodes()) {
        if (node->vertex_id == 2)
            has2 = true;
        if (node->vertex_id == 3)
            has3 = true;
        if (node->vertex_id == 4)
            has4 = true;
    }
    EXPECT_TRUE(has2);
    EXPECT_TRUE(has3);
    EXPECT_TRUE(has4);
}

// ===================== joinFaces tests =====================

/// Join two adjacent triangles into a quad
///  0---1
///  |  /|
///  | / |
///  |/  |
///  2---3
TEST(BMeshTest, JoinFacesTwoTriangles) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({1, 3, 2});

    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.edgeNum(), 5);

    BMeshFace *joined = mesh.joinFaces({f0, f1});

    ASSERT_NE(joined, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_EQ(mesh.edgeNum(), 4);
    EXPECT_EQ(mesh.vertexNum(), 4);

    auto loop = joined->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 4);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Join three faces of a fan around vertex 0
///  3---2--1
///   \ | /
///    \|/
///     0
TEST(BMeshTest, JoinFacesThreeFan) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({0, 2, 3});

    EXPECT_EQ(mesh.faceNum(), 2);
    BMeshFace *joined = mesh.joinFaces({f0, f1});

    ASSERT_NE(joined, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    auto loop = joined->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 4);

    EXPECT_EQ(mesh.edge(0, 2), nullptr);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Join four quads of a 2x2 grid, removing the center vertex and internal edges
///  0---1---2
///  |   |   |
///  3---4---5
///  |   |   |
///  6---7---8
TEST(BMeshTest, JoinFacesFourQuadsGrid) {
    BMesh mesh;
    for (int i = 0; i < 9; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 4, 3});
    BMeshFace *f1 = mesh.addFace({1, 2, 5, 4});
    BMeshFace *f2 = mesh.addFace({3, 4, 7, 6});
    BMeshFace *f3 = mesh.addFace({4, 5, 8, 7});

    EXPECT_EQ(mesh.faceNum(), 4);
    EXPECT_EQ(mesh.vertexNum(), 9);

    BMeshFace *joined = mesh.joinFaces({f0, f1, f2, f3});

    ASSERT_NE(joined, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.vertex(4), nullptr);

    auto loop = joined->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 8);

    EXPECT_EQ(mesh.edge(1, 4), nullptr);
    EXPECT_EQ(mesh.edge(3, 4), nullptr);
    EXPECT_EQ(mesh.edge(4, 5), nullptr);
    EXPECT_EQ(mesh.edge(4, 7), nullptr);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Joining a single face returns itself unchanged
TEST(BMeshTest, JoinFacesSingleFaceNoOp) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});

    BMeshFace *result = mesh.joinFaces({f0});

    EXPECT_EQ(result, f0);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Joining non-adjacent faces should be rejected (returns nullptr)
TEST(BMeshTest, JoinFacesNonAdjacentRejects) {
    BMesh mesh;
    for (int i = 0; i < 6; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 2});
    BMeshFace *f1 = mesh.addFace({3, 4, 5});

    BMeshFace *result = mesh.joinFaces({f0, f1});

    EXPECT_EQ(result, nullptr);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Joining faces that would create a hole should be rejected
///  0---1---2
///  |   |   |
///  3---4---5
///  |       |
///  6-------7
/// Join top-left and top-right but NOT bottom
TEST(BMeshTest, JoinFacesNonUniformedQuads) {
    BMesh mesh;
    for (int i = 0; i < 8; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 4, 3});
    BMeshFace *f1 = mesh.addFace({1, 2, 5, 4});
    BMeshFace *f2 = mesh.addFace({3, 4, 5, 7, 6});

    BMeshFace *result = mesh.joinFaces({f0, f1});

    EXPECT_TRUE(result != nullptr);
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.edgeNum(), 9);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Joining with nullptr input returns nullptr
TEST(BMeshTest, JoinFacesNullRejects) {
    BMesh mesh;
    BMeshFace *result = mesh.joinFaces({nullptr});
    EXPECT_EQ(result, nullptr);
}

/// Joining empty vector returns nullptr
TEST(BMeshTest, JoinFacesEmptyRejects) {
    BMesh mesh;
    BMeshFace *result = mesh.joinFaces({});
    EXPECT_EQ(result, nullptr);
}

// ===================== killEdge tests =====================

/// killEdge on interior edge removes both adjacent faces
///  0---1
///  |  /|
///  | / |
///  |/  |
///  2---3
TEST(BMeshTest, KillEdgeInterior) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({1, 3, 2});

    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_NE(mesh.edge(1, 2), nullptr);

    mesh.killEdge(1, 2);

    EXPECT_EQ(mesh.faceNum(), 0);
    EXPECT_EQ(mesh.edge(1, 2), nullptr);
    // face edges should be kept
    EXPECT_NE(mesh.edge(0, 1), nullptr);
    EXPECT_NE(mesh.edge(1, 3), nullptr);
    EXPECT_NE(mesh.edge(2, 3), nullptr);
    EXPECT_NE(mesh.edge(0, 2), nullptr);

    EXPECT_TRUE(mesh.validate().empty());
}

/// killEdge on boundary edge removes only its single face
TEST(BMeshTest, KillEdgeBoundary) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});

    EXPECT_EQ(mesh.faceNum(), 1);

    mesh.killEdge(0, 1);

    EXPECT_EQ(mesh.faceNum(), 0);
    EXPECT_EQ(mesh.edge(0, 1), nullptr);
    // face edges should be kept
    EXPECT_NE(mesh.edge(1, 2), nullptr);
    EXPECT_NE(mesh.edge(0, 2), nullptr);
    EXPECT_TRUE(mesh.validate().empty());
}

/// killEdge on non-existent edge is a no-op
TEST(BMeshTest, KillEdgeNonExistent) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});

    mesh.killEdge(0, 99);

    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_TRUE(mesh.validate().empty());
}

/// killEdge cascades: killing a shared edge removes all faces around it,
/// orphaned vertices are cleaned up
///     0
///    / \       .
///   /   \      .
///  1-- --2
///   \   /
///    \ /
///     3
TEST(BMeshTest, KillEdgeCascade) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({2, 1, 3});

    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.edgeNum(), 5);

    mesh.killEdge(1, 2);

    EXPECT_EQ(mesh.faceNum(), 0);
    EXPECT_EQ(mesh.edge(1, 2), nullptr);
    EXPECT_TRUE(mesh.validate().empty());
}

// ===================== dissolveEdge edge-case tests =====================

/// dissolveEdge on boundary edge (radial size 1) should be rejected
TEST(BMeshTest, DissolveEdgeBoundaryRejects) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});

    BMeshFace *result = mesh.dissolveEdge(0, 1);

    EXPECT_EQ(result, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_TRUE(mesh.validate().empty());
}

/// dissolveEdge on non-existent edge should be rejected
TEST(BMeshTest, DissolveEdgeNonExistentRejects) {
    BMesh mesh;
    for (int i = 0; i < 3; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});

    BMeshFace *result = mesh.dissolveEdge(0, 99);

    EXPECT_EQ(result, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
}

/// dissolveEdge on manifold edge produces correct merged face
///  0---1---2
///  |   |   |
///  3---4---5
TEST(BMeshTest, DissolveEdgeManifoldQuads) {
    BMesh mesh;
    for (int i = 0; i < 6; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 4, 3});
    BMeshFace *f1 = mesh.addFace({1, 2, 5, 4});

    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_EQ(mesh.edgeNum(), 7);

    BMeshFace *result = mesh.dissolveEdge(1, 4);

    ASSERT_NE(result, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    EXPECT_EQ(mesh.edgeNum(), 6);
    EXPECT_EQ(mesh.vertexNum(), 6);

    auto loop = result->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 6);
    EXPECT_TRUE(mesh.validate().empty());
}

/// dissolveEdge that produces a valence-2 internal vertex still works
///  1---0
///  | / |
///  2---3
TEST(BMeshTest, DissolveEdgeTrianglesIntoQuad) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({0, 2, 3});

    BMeshFace *result = mesh.dissolveEdge(0, 2);

    ASSERT_NE(result, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);
    auto loop = result->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 4);
    EXPECT_TRUE(mesh.validate().empty());
}

// ===================== mergeVertices on grid topology =====================

/// Contract edge on a 2x2 quad grid
///  0---1---2
///  |   |   |
///  3---4---5
///  |   |   |
///  6---7---8
/// merge 4 into 1 (contract edge 1-4)
TEST(BMeshTest, MergeVerticesGridContraction) {
    BMesh mesh;
    for (int i = 0; i < 9; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 4, 3});
    mesh.addFace({1, 2, 5, 4});
    mesh.addFace({3, 4, 7, 6});
    mesh.addFace({4, 5, 8, 7});

    EXPECT_EQ(mesh.vertexNum(), 9);
    EXPECT_EQ(mesh.faceNum(), 4);

    mesh.mergeVertices(1, 4);

    EXPECT_EQ(mesh.vertex(4), nullptr);
    EXPECT_NE(mesh.vertex(1), nullptr);
    EXPECT_EQ(mesh.vertexNum(), 8);
    EXPECT_EQ(mesh.edgeNum(), 11);
    EXPECT_EQ(mesh.faceNum(), 4);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Splice two disjoint triangles by merging a vertex from each
TEST(BMeshTest, MergeVerticesSpliceDisjoint) {
    BMesh mesh;
    for (int i = 0; i < 6; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({3, 4, 5});

    EXPECT_EQ(mesh.vertexNum(), 6);
    EXPECT_EQ(mesh.faceNum(), 2);

    mesh.mergeVertices(0, 3);

    EXPECT_EQ(mesh.vertexNum(), 5);
    EXPECT_EQ(mesh.vertex(3), nullptr);
    EXPECT_NE(mesh.vertex(0), nullptr);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Contract an edge where both endpoints share multiple faces (bowtie-like)
///     2
///    / \       .
///   0---1
///    \ /
///     3
TEST(BMeshTest, MergeVerticesBowtie) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({0, 3, 1});

    EXPECT_EQ(mesh.faceNum(), 2);

    mesh.mergeVertices(0, 1);

    EXPECT_EQ(mesh.vertex(1), nullptr);
    EXPECT_NE(mesh.vertex(0), nullptr);
    EXPECT_TRUE(mesh.validate().empty());
}

/// Merge vertices on a closed tetrahedron
///     0
///    /|\       .
///   / | \      .
///  1--+--2
///   \ | /
///    \|/
///     3
TEST(BMeshTest, MergeVerticesTetrahedron) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({0, 2, 3});
    mesh.addFace({0, 3, 1});
    mesh.addFace({1, 3, 2});

    EXPECT_EQ(mesh.vertexNum(), 4);
    EXPECT_EQ(mesh.faceNum(), 4);
    EXPECT_EQ(mesh.edgeNum(), 6);

    mesh.mergeVertices(0, 1);

    EXPECT_EQ(mesh.vertex(1), nullptr);
    EXPECT_NE(mesh.vertex(0), nullptr);
    EXPECT_EQ(mesh.vertexNum(), 3);
    EXPECT_EQ(mesh.edgeNum(), 3);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_TRUE(mesh.validate().empty());
}

// ===================== validate tests =====================

/// A freshly built valid mesh passes validation
TEST(BMeshTest, ValidatePasses) {
    BMesh mesh;
    for (int i = 0; i < 4; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 2});
    mesh.addFace({0, 2, 3});

    EXPECT_TRUE(mesh.validate().empty());
}

/// Validation passes after a sequence of edits
TEST(BMeshTest, ValidateAfterEdits) {
    BMesh mesh;
    for (int i = 0; i < 6; ++i)
        mesh.addVertex(i);
    mesh.addFace({0, 1, 4, 3});
    mesh.addFace({1, 2, 5, 4});

    EXPECT_TRUE(mesh.validate().empty());

    mesh.dissolveEdge(1, 4);
    EXPECT_TRUE(mesh.validate().empty());

    mesh.addFace({0, 3, 5, 2});
    EXPECT_TRUE(mesh.validate().empty());
}

/// Empty mesh passes validation
TEST(BMeshTest, ValidateEmptyMesh) {
    BMesh mesh;
    EXPECT_TRUE(mesh.validate().empty());
}

// ===================== joinFaces + dissolveEdge combined =====================

/// dissolveEdge followed by joinFaces on the remaining structure
///  0---1---2---3
///  |   |   |   |
///  4---5---6---7
TEST(BMeshTest, DissolveEdgeThenJoinFaces) {
    BMesh mesh;
    for (int i = 0; i < 8; ++i)
        mesh.addVertex(i);
    BMeshFace *f0 = mesh.addFace({0, 1, 5, 4});
    BMeshFace *f1 = mesh.addFace({1, 2, 6, 5});
    BMeshFace *f2 = mesh.addFace({2, 3, 7, 6});

    EXPECT_EQ(mesh.faceNum(), 3);

    BMeshFace *merged01 = mesh.dissolveEdge(1, 5);
    ASSERT_NE(merged01, nullptr);
    EXPECT_EQ(mesh.faceNum(), 2);
    EXPECT_TRUE(mesh.validate().empty());

    BMeshFace *merged_all = mesh.joinFaces({merged01, f2});
    ASSERT_NE(merged_all, nullptr);
    EXPECT_EQ(mesh.faceNum(), 1);

    auto loop = merged_all->getBoundaryLoop();
    EXPECT_EQ(loop.size(), 8);
    EXPECT_TRUE(mesh.validate().empty());
}
