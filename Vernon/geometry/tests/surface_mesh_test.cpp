#include "geometry/surface_mesh/polygon_triangulation.h"
#include "geometry/surface_mesh/surface_mesh.h"
#include "mesh_fixtures.h"
#include "surface_mesh_ops.h"
#include <gtest/gtest.h>

#include <Eigen/Geometry>
#include <algorithm>
#include <random>

using namespace vernon;
using namespace vernon::geometry;

namespace {

// Point i of `meshWithPoints` lies at (i, 0, 0), and removals move points between slots, so tests name points by
// that label.
SurfaceMesh meshWithPoints(u32 count) {
    SurfaceMesh mesh;
    for (u32 i = 0; i < count; ++i) {
        mesh.addPoint(Eigen::Vector3f(static_cast<f32>(i), 0, 0));
    }
    return mesh;
}

u32 label(const SurfaceMesh &mesh, PointIndex point) { return static_cast<u32>(mesh.positions()[point.value].x()); }

Option<PointIndex> findPoint(const SurfaceMesh &mesh, u32 point_label) {
    for (const PointIndex point : mesh.points()) {
        if (label(mesh, point) == point_label) {
            return point;
        }
    }
    return none;
}

PointIndex P(const SurfaceMesh &mesh, u32 point_label) { return findPoint(mesh, point_label).expect("point exists"); }

bool hasPoint(const SurfaceMesh &mesh, u32 point_label) { return findPoint(mesh, point_label).has_value(); }

FaceIndex addFace(SurfaceMesh &mesh, const std::vector<u32> &labels) {
    std::vector<PointIndex> ccw;
    for (u32 point_label : labels) {
        ccw.push_back(P(mesh, point_label));
    }
    return mesh.addFace(ccw).expect("test faces are simple polygons");
}

RadialEdgeAdjacency adjacency(SurfaceMesh &mesh) { return mesh.buildRadialEdgeAdjacency(); }

Option<EdgeIndex> findEdge(SurfaceMesh &mesh, u32 a, u32 b) {
    auto first = findPoint(mesh, a);
    auto second = findPoint(mesh, b);
    if (!first || !second) {
        return none;
    }
    return adjacency(mesh).findEdge(first.unwrap(), second.unwrap());
}

EdgeIndex edge(SurfaceMesh &mesh, u32 a, u32 b) { return findEdge(mesh, a, b).expect("edge exists"); }

bool hasEdge(SurfaceMesh &mesh, u32 a, u32 b) { return findEdge(mesh, a, b).has_value(); }

usize valence(SurfaceMesh &mesh, u32 point_label) {
    return adjacency(mesh).pointEdges(P(mesh, point_label)).collect().size();
}

/// the labels of the face's points in ccw order, starting from the smallest
std::vector<u32> faceLabels(const SurfaceMesh &mesh, FaceIndex face) {
    std::vector<u32> labels;
    for (const PointIndex point : mesh.facePoints(face)) {
        labels.push_back(label(mesh, point));
    }
    std::rotate(labels.begin(), std::min_element(labels.begin(), labels.end()), labels.end());
    return labels;
}

Option<FaceIndex> findFace(const SurfaceMesh &mesh, std::vector<u32> labels) {
    std::rotate(labels.begin(), std::min_element(labels.begin(), labels.end()), labels.end());
    for (const FaceIndex face : mesh.faces()) {
        if (faceLabels(mesh, face) == labels) {
            return face;
        }
    }
    return none;
}

FaceIndex F(const SurfaceMesh &mesh, std::vector<u32> labels) {
    return findFace(mesh, std::move(labels)).expect("face exists");
}

bool isManifold(SurfaceMesh &mesh) { return adjacency(mesh).isManifold(); }

void expectValid(const SurfaceMesh &mesh) {
    auto valid = mesh.validate();
    EXPECT_TRUE(valid) << valid.unwrap_err();
}

void expectValences(SurfaceMesh &mesh, const std::vector<std::pair<u32, usize>> &valences) {
    for (const auto &[point, expected] : valences) {
        ASSERT_TRUE(hasPoint(mesh, point)) << "point " << point;
        EXPECT_EQ(valence(mesh, point), expected) << "point " << point;
    }
}

///     1   6
///    /|  /|
///  2/_|0/_|5
///  | /|  /
/// 3|/_|4/
struct Fan {
    SurfaceMesh mesh = meshWithPoints(7);

    Fan() {
        for (const std::vector<u32> &face :
             std::vector<std::vector<u32>>{{0, 1, 2}, {0, 3, 4}, {0, 5, 6}, {0, 2, 3}, {0, 4, 5}}) {
            addFace(mesh, face);
        }
    }
};

void expectFanRemovals(SurfaceMesh &mesh) {
    mesh.removeFace(F(mesh, {0, 5, 6})).expect("existing face");
    expectValences(mesh, {{0, 5}, {1, 2}, {2, 3}, {3, 3}, {4, 3}, {5, 2}});
    EXPECT_FALSE(hasPoint(mesh, 6));
    EXPECT_TRUE(isManifold(mesh));

    mesh.removeFace(F(mesh, {0, 2, 3})).expect("existing face");
    expectValences(mesh, {{0, 5}, {1, 2}, {2, 2}, {3, 2}, {4, 3}, {5, 2}});
    EXPECT_FALSE(isManifold(mesh));

    mesh.removeFace(F(mesh, {0, 3, 4})).expect("existing face");
    expectValences(mesh, {{0, 4}, {1, 2}, {2, 2}, {4, 2}, {5, 2}});
    EXPECT_FALSE(hasPoint(mesh, 3));
    EXPECT_FALSE(isManifold(mesh));

    mesh.removeFace(F(mesh, {0, 4, 5})).expect("existing face");
    expectValences(mesh, {{0, 2}, {1, 2}, {2, 2}});
    EXPECT_FALSE(hasPoint(mesh, 4));
    EXPECT_FALSE(hasPoint(mesh, 5));
    EXPECT_TRUE(isManifold(mesh));

    mesh.removeFace(F(mesh, {0, 1, 2})).expect("existing face");
    EXPECT_EQ(mesh.pointCount(), 0);
    EXPECT_EQ(mesh.edgeCount(), 0);
    EXPECT_TRUE(isManifold(mesh));
    expectValid(mesh);
}

} // namespace

TEST(SurfaceMeshTest, BuildMesh) {
    Fan fan;
    SurfaceMesh &mesh = fan.mesh;

    EXPECT_TRUE(isManifold(mesh));
    expectValences(mesh, {{0, 6}, {1, 2}, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 2}});
    EXPECT_EQ(adjacency(mesh).edgeFaceCount(edge(mesh, 0, 1)), 1);
    EXPECT_EQ(adjacency(mesh).edgeFaceCount(edge(mesh, 1, 2)), 1);
    EXPECT_EQ(adjacency(mesh).edgeFaceCount(edge(mesh, 2, 0)), 2);
    EXPECT_EQ(mesh.faceSize(FaceIndex(0)), 3);
    EXPECT_EQ(mesh.facePoints(FaceIndex(0)).collect(), (std::vector<PointIndex>{P(mesh, 0), P(mesh, 1), P(mesh, 2)}));
    expectValid(mesh);

    expectFanRemovals(mesh);
}

TEST(SurfaceMeshTest, FromPolygonsMatchesLocalEdits) {
    Fan fan;
    const SurfaceMesh polygons =
        SurfaceMesh::fromPolygons(fan.mesh.positions(), std::vector<u32>(5, 3),
                                  {PointIndex(0), PointIndex(1), PointIndex(2), PointIndex(0), PointIndex(3),
                                   PointIndex(4), PointIndex(0), PointIndex(5), PointIndex(6), PointIndex(0),
                                   PointIndex(2), PointIndex(3), PointIndex(0), PointIndex(4), PointIndex(5)})
            .expect("simple polygons");

    expectValid(polygons);
    EXPECT_FALSE(polygons.hasRadialEdgeAdjacency());
    EXPECT_EQ(polygons.cornerPoints(), fan.mesh.cornerPoints());
    EXPECT_EQ(polygons.edgeCount(), fan.mesh.edgeCount());
    for (const FaceIndex face : polygons.faces()) {
        EXPECT_EQ(polygons.facePoints(face).collect(), fan.mesh.facePoints(face).collect());
    }
}

TEST(SurfaceMeshTest, FromPolygonsRejectsInvalidPolygons) {
    const std::vector<Eigen::Vector3f> positions(3, Eigen::Vector3f::Zero());
    const std::vector<PointIndex> triangle{PointIndex(0), PointIndex(1), PointIndex(2)};

    EXPECT_FALSE(SurfaceMesh::fromPolygons(positions, {4}, triangle));
    EXPECT_FALSE(SurfaceMesh::fromPolygons(positions, {2, 1}, triangle));
    EXPECT_FALSE(SurfaceMesh::fromPolygons(positions, {3}, {PointIndex(0), PointIndex(1), PointIndex(1)}));
    EXPECT_FALSE(SurfaceMesh::fromPolygons(positions, {3}, {PointIndex(0), PointIndex(1), PointIndex(3)}));
}

TEST(SurfaceMeshTest, FaceTrianglesTileAConcaveFace) {
    // Three cells of a 2 x 2 grid joined into an L whose reflex corner is the grid's center.
    SurfaceMesh mesh = fixtures::grid(2);
    std::vector<FaceIndex> faces;
    for (u32 face = 0; face < 6; ++face) {
        faces.emplace_back(face);
    }
    const FaceIndex l_shape = mesh.joinFaces(faces).unwrap().face;
    expectValid(mesh);
    const std::vector<CornerIndex> corners = mesh.faceCorners(l_shape).collect();

    const std::vector<std::array<CornerIndex, 3>> triangles = mesh.faceTriangles(l_shape);

    std::vector<std::array<u32, 3>> local;
    f32 area = 0.0F;
    for (const std::array<CornerIndex, 3> &triangle : triangles) {
        std::array<u32, 3> indices{};
        for (usize corner = 0; corner < 3; ++corner) {
            indices[corner] =
                static_cast<u32>(std::find(corners.begin(), corners.end(), triangle[corner]) - corners.begin());
        }
        local.push_back(indices);
        const Eigen::Vector3f &a = mesh.positions()[mesh.cornerPoint(triangle[0]).value];
        const Eigen::Vector3f &b = mesh.positions()[mesh.cornerPoint(triangle[1]).value];
        const Eigen::Vector3f &c = mesh.positions()[mesh.cornerPoint(triangle[2]).value];
        const f32 signed_area = 0.5F * (b - a).cross(c - a).z();
        EXPECT_GT(signed_area, 0.0F);
        area += signed_area;
    }
    EXPECT_TRUE(isPolygonTriangulation(corners.size(), local));
    EXPECT_FLOAT_EQ(area, 0.75F);
}

TEST(SurfaceMeshTest, MeshCopy) {
    Fan fan;
    SurfaceMesh copy(fan.mesh);

    EXPECT_TRUE(isManifold(copy));
    expectValences(copy, {{0, 6}, {1, 2}, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 2}});
    expectFanRemovals(copy);
    // The copy shares columns with the source until it writes them, and the writes stay its own.
    expectValences(fan.mesh, {{0, 6}, {1, 2}, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 2}});
    expectValid(fan.mesh);
}

TEST(SurfaceMeshTest, MeshMove) {
    Fan fan;
    SurfaceMesh moved(std::move(fan.mesh));

    EXPECT_TRUE(isManifold(moved));
    expectValences(moved, {{0, 6}, {1, 2}, {2, 3}, {3, 3}, {4, 3}, {5, 3}, {6, 2}});
    expectFanRemovals(moved);
}

TEST(SurfaceMeshTest, RemovalsMoveTheLastElementIntoTheFreedSlot) {
    ///  0---1
    ///  |  /|
    ///  | / |
    ///  |/  |
    ///  2---3
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {1, 3, 2});
    const Attribute<u32> face_tag{"face_tag", AttributeDomain::Face};
    ASSERT_TRUE(mesh.attributes().add(face_tag));
    ASSERT_TRUE(mesh.attributes().set(face_tag, 1, 7U));
    std::vector<u32> outside_tags{10, 11};

    const ElementMoves moves = mesh.removePoint(P(mesh, 0)).expect("existing point");

    // Point 3 moved into point 0's slot and face 1 into face 0's.
    ASSERT_EQ(moves.points.size(), 1U);
    EXPECT_EQ(moves.points[0].removed, PointIndex(0));
    EXPECT_EQ(moves.points[0].moved_from, PointIndex(3));
    EXPECT_EQ(moves.follow(PointIndex(3)), PointIndex(0));
    EXPECT_FALSE(moves.follow(PointIndex(0)).valid());
    EXPECT_EQ(mesh.positions()[0], Eigen::Vector3f(3, 0, 0));
    ASSERT_EQ(mesh.faceCount(), 1U);
    EXPECT_EQ(moves.follow(FaceIndex(1)), FaceIndex(0));
    EXPECT_EQ(mesh.attributes().get(face_tag).unwrap().get()[0], 7U);
    EXPECT_EQ(faceLabels(mesh, FaceIndex(0)), (std::vector<u32>{1, 3, 2}));
    applyMoves(outside_tags, moves.faces);
    EXPECT_EQ(outside_tags, (std::vector<u32>{11}));
    EXPECT_EQ(mesh.edgeCount(), 3U);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, DissolveEdgeCommon) {
    ////  6_______1_______0
    ///   |  9 __2|__3    |
    ///  7|__8|      |4__5|
    ///   | 14|__13__|15  |
    ///   |     12|       |
    /// 10|_______|_______|
    ///          11      16
    SurfaceMesh mesh = meshWithPoints(17);
    addFace(mesh, {0, 1, 2, 3, 4, 5});
    addFace(mesh, {1, 6, 7, 8, 9, 2});
    addFace(mesh, {8, 7, 10, 11, 12, 13, 14});
    addFace(mesh, {5, 4, 15, 13, 12, 11, 16});
    addFace(mesh, {3, 2, 9, 8, 14, 13, 15, 4});

    EXPECT_TRUE(isManifold(mesh));
    EXPECT_EQ(mesh.pointCount(), 17);
    EXPECT_EQ(mesh.edgeCount(), 21);
    EXPECT_EQ(mesh.faceCount(), 5);
    expectValences(mesh, {{0, 2},
                          {1, 3},
                          {2, 3},
                          {3, 2},
                          {4, 3},
                          {5, 3},
                          {6, 2},
                          {7, 3},
                          {8, 3},
                          {9, 2},
                          {10, 2},
                          {11, 3},
                          {12, 2},
                          {13, 3},
                          {14, 2},
                          {15, 2},
                          {16, 2}});

    ASSERT_TRUE(mesh.dissolveEdge(edge(mesh, 4, 5)));
    EXPECT_TRUE(isManifold(mesh));
    EXPECT_EQ(mesh.pointCount(), 17);
    EXPECT_EQ(mesh.edgeCount(), 20);
    EXPECT_EQ(mesh.faceCount(), 4);
    expectValences(mesh, {{0, 2},
                          {1, 3},
                          {2, 3},
                          {3, 2},
                          {4, 2},
                          {5, 2},
                          {6, 2},
                          {7, 3},
                          {8, 3},
                          {9, 2},
                          {10, 2},
                          {11, 3},
                          {12, 2},
                          {13, 3},
                          {14, 2},
                          {15, 2},
                          {16, 2}});

    ASSERT_TRUE(mesh.dissolveEdge(edge(mesh, 1, 2)));
    EXPECT_TRUE(isManifold(mesh));
    EXPECT_EQ(mesh.pointCount(), 17);
    EXPECT_EQ(mesh.edgeCount(), 19);
    EXPECT_EQ(mesh.faceCount(), 3);
    expectValences(mesh, {{0, 2},
                          {1, 2},
                          {2, 2},
                          {3, 2},
                          {4, 2},
                          {5, 2},
                          {6, 2},
                          {7, 3},
                          {8, 3},
                          {9, 2},
                          {10, 2},
                          {11, 3},
                          {12, 2},
                          {13, 3},
                          {14, 2},
                          {15, 2},
                          {16, 2}});

    // Rejected: the joined boundary would not be a simple loop.
    EXPECT_FALSE(mesh.dissolveEdge(edge(mesh, 7, 8)));
    EXPECT_FALSE(mesh.dissolveEdge(edge(mesh, 12, 11)));
    EXPECT_EQ(mesh.faceCount(), 3);
    expectValid(mesh);

    ASSERT_TRUE(mesh.dissolveEdge(edge(mesh, 13, 14)));
    EXPECT_TRUE(isManifold(mesh));
    EXPECT_EQ(mesh.pointCount(), 16);
    EXPECT_EQ(mesh.edgeCount(), 17);
    EXPECT_EQ(mesh.faceCount(), 2);
    EXPECT_FALSE(hasPoint(mesh, 14));
    expectValences(mesh, {{0, 2},
                          {1, 2},
                          {2, 2},
                          {3, 2},
                          {4, 2},
                          {5, 2},
                          {6, 2},
                          {7, 3},
                          {8, 2},
                          {9, 2},
                          {10, 2},
                          {11, 3},
                          {12, 2},
                          {13, 2},
                          {15, 2},
                          {16, 2}});

    ASSERT_TRUE(mesh.dissolveEdge(edge(mesh, 2, 3)));
    EXPECT_TRUE(isManifold(mesh));
    EXPECT_EQ(mesh.pointCount(), 8);
    EXPECT_EQ(mesh.edgeCount(), 8);
    EXPECT_EQ(mesh.faceCount(), 1);
    for (u32 removed : {2, 3, 4, 8, 9, 12, 13, 14, 15}) {
        EXPECT_FALSE(hasPoint(mesh, removed)) << "point " << removed;
    }
    expectValences(mesh, {{0, 2}, {1, 2}, {5, 2}, {6, 2}, {7, 2}, {10, 2}, {11, 2}, {16, 2}});

    // Rejected: a boundary edge has a single face.
    EXPECT_FALSE(mesh.dissolveEdge(edge(mesh, 0, 1)));
    expectValid(mesh);
}

// ===================== mergePoints =====================

TEST(SurfaceMeshTest, MergeAdjacentPointsDiamond) {
    //     2
    //    /|\       .
    //   / | \      .
    //  0--1--3
    //   \ | /      .
    //    \|/       .
    //     4
    SurfaceMesh mesh = meshWithPoints(5);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {1, 3, 2});
    addFace(mesh, {0, 4, 1});
    addFace(mesh, {1, 4, 3});
    EXPECT_EQ(mesh.edgeCount(), 8);

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 1)));

    EXPECT_EQ(mesh.pointCount(), 4);
    EXPECT_EQ(mesh.edgeCount(), 5);
    EXPECT_EQ(mesh.faceCount(), 2);
    EXPECT_FALSE(hasPoint(mesh, 1));
    expectValences(mesh, {{0, 3}, {2, 2}, {3, 3}, {4, 2}});
    std::vector<u32> neighbors;
    for (const PointIndex neighbor : adjacency(mesh).pointNeighbors(P(mesh, 0))) {
        neighbors.push_back(label(mesh, neighbor));
    }
    std::sort(neighbors.begin(), neighbors.end());
    EXPECT_EQ(neighbors, (std::vector<u32>{2, 3, 4}));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergeNonAdjacentPointsSplices) {
    SurfaceMesh mesh = meshWithPoints(6);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {3, 4, 5});

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 3)));
    //     2
    //    / \       .
    //   /   \      .
    //  0-----1
    //  |\          .
    //  | \         .
    //  4--5
    EXPECT_EQ(mesh.pointCount(), 5);
    EXPECT_EQ(mesh.edgeCount(), 6);
    EXPECT_EQ(mesh.faceCount(), 2);
    EXPECT_FALSE(hasPoint(mesh, 3));
    expectValences(mesh, {{0, 4}, {1, 2}, {2, 2}, {4, 2}, {5, 2}});
    EXPECT_FALSE(adjacency(mesh).isManifold(P(mesh, 0)));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsRejectsSameOrMissingPoint) {
    SurfaceMesh mesh = meshWithPoints(3);
    addFace(mesh, {0, 1, 2});

    EXPECT_FALSE(mesh.mergePoints(PointIndex(0), PointIndex(0)));
    EXPECT_FALSE(mesh.mergePoints(PointIndex(0), PointIndex(999)));

    EXPECT_EQ(mesh.pointCount(), 3);
    EXPECT_EQ(mesh.edgeCount(), 3);
    EXPECT_EQ(mesh.faceCount(), 1);
}

TEST(SurfaceMeshTest, MergePointsGridContraction) {
    ///  0---1---2
    ///  |   |   |
    ///  3---4---5
    ///  |   |   |
    ///  6---7---8
    SurfaceMesh mesh = meshWithPoints(9);
    addFace(mesh, {0, 1, 4, 3});
    addFace(mesh, {1, 2, 5, 4});
    addFace(mesh, {3, 4, 7, 6});
    addFace(mesh, {4, 5, 8, 7});

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 1), P(mesh, 4)));

    EXPECT_FALSE(hasPoint(mesh, 4));
    EXPECT_EQ(mesh.pointCount(), 8);
    EXPECT_EQ(mesh.edgeCount(), 11);
    EXPECT_EQ(mesh.faceCount(), 4);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsBowtieDropsDegenerateFaces) {
    ///     2
    ///    / \       .
    ///   0---1
    ///    \ /
    ///     3
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {0, 3, 1});

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 1)));

    EXPECT_FALSE(hasPoint(mesh, 1));
    EXPECT_EQ(mesh.faceCount(), 0);
    // The faces' other edges stay as wire edges.
    EXPECT_TRUE(hasEdge(mesh, 0, 2));
    EXPECT_TRUE(hasEdge(mesh, 0, 3));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsTetrahedron) {
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {0, 2, 3});
    addFace(mesh, {0, 3, 1});
    addFace(mesh, {1, 3, 2});
    EXPECT_EQ(mesh.edgeCount(), 6);

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 1)));

    EXPECT_FALSE(hasPoint(mesh, 1));
    EXPECT_EQ(mesh.pointCount(), 3);
    EXPECT_EQ(mesh.edgeCount(), 3);
    EXPECT_EQ(mesh.faceCount(), 2);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsMovesEdgesWithTheirAttributes) {
    SurfaceMesh mesh = meshWithPoints(7);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {3, 4, 5});
    const EdgeIndex wire = mesh.addEdge(P(mesh, 3), P(mesh, 6)).expect("existing points");
    const Attribute<f32> crease{"crease", AttributeDomain::Edge};
    ASSERT_TRUE(mesh.attributes().add(crease));
    ASSERT_TRUE(mesh.attributes().set(crease, edge(mesh, 3, 4).value, 0.5F));
    ASSERT_TRUE(mesh.attributes().set(crease, wire.value, 0.75F));

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 3)));

    EXPECT_FALSE(hasPoint(mesh, 3));
    EXPECT_EQ(mesh.edgeCount(), 7);
    const auto &moved = mesh.attributes().get(crease).unwrap().get();
    EXPECT_EQ(moved[edge(mesh, 0, 4).value], 0.5F);
    EXPECT_EQ(moved[edge(mesh, 0, 6).value], 0.75F);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsKeepsAttributesOfExistingEdges) {
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    const EdgeIndex wire = mesh.addEdge(P(mesh, 3), P(mesh, 2)).expect("existing points");
    const Attribute<f32> crease{"crease", AttributeDomain::Edge};
    ASSERT_TRUE(mesh.attributes().add(crease));
    ASSERT_TRUE(mesh.attributes().set(crease, wire.value, 0.75F));

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 3)));

    EXPECT_EQ(mesh.edgeCount(), 3);
    EXPECT_EQ(mesh.attributes().get(crease).unwrap().get()[edge(mesh, 0, 2).value], 0.0F);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, MergePointsCarriesCornerAttributes) {
    SurfaceMesh mesh = meshWithPoints(5);
    addFace(mesh, {0, 1, 2});
    const FaceIndex kept = addFace(mesh, {1, 3, 2});
    const Attribute<Eigen::Vector2f> uv{"uv", AttributeDomain::Corner};
    ASSERT_TRUE(mesh.attributes().add(uv));
    auto &uvs = mesh.attributes().writable(uv).unwrap().get();
    for (const CornerIndex corner : mesh.corners()) {
        uvs[corner.value] = Eigen::Vector2f(static_cast<f32>(adjacency(mesh).cornerFace(corner).value),
                                            static_cast<f32>(label(mesh, mesh.cornerPoint(corner))));
    }
    ASSERT_TRUE(mesh.attributes().add(attributes::material_slot));
    ASSERT_TRUE(mesh.attributes().set(attributes::material_slot, kept.value, 7U));

    ASSERT_TRUE(mesh.mergePoints(P(mesh, 0), P(mesh, 1)));

    ASSERT_EQ(mesh.faceCount(), 1);
    const FaceIndex rebuilt(0);
    EXPECT_EQ(faceLabels(mesh, rebuilt), (std::vector<u32>{0, 3, 2}));
    EXPECT_EQ(mesh.attributes().get(attributes::material_slot).unwrap().get()[rebuilt.value], 7U);
    const auto &merged_uv = mesh.attributes().get(uv).unwrap().get();
    for (const CornerIndex corner : mesh.faceCorners(rebuilt)) {
        const u32 point = label(mesh, mesh.cornerPoint(corner));
        // The corner at the merged point is face 1's corner at point 1.
        EXPECT_EQ(merged_uv[corner.value], Eigen::Vector2f(1, static_cast<f32>(point == 0 ? 1 : point)));
    }
}

// ===================== joinFaces =====================

TEST(SurfaceMeshTest, JoinFacesTwoTriangles) {
    ///  0---1
    ///  |  /|
    ///  | / |
    ///  |/  |
    ///  2---3
    SurfaceMesh mesh = meshWithPoints(4);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});
    const FaceIndex f1 = addFace(mesh, {1, 3, 2});
    EXPECT_EQ(mesh.edgeCount(), 5);

    auto joined = mesh.joinFaces({f0, f1});

    ASSERT_TRUE(joined);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.edgeCount(), 4);
    EXPECT_EQ(mesh.pointCount(), 4);
    EXPECT_EQ(mesh.faceSize(joined.unwrap().face), 4);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesFan) {
    ///  3---2--1
    ///   \ | /
    ///    \|/
    ///     0
    SurfaceMesh mesh = meshWithPoints(4);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});
    const FaceIndex f1 = addFace(mesh, {0, 2, 3});

    auto joined = mesh.joinFaces({f0, f1});

    ASSERT_TRUE(joined);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.faceSize(joined.unwrap().face), 4);
    EXPECT_FALSE(hasEdge(mesh, 0, 2));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesFourQuadsGrid) {
    ///  0---1---2
    ///  |   |   |
    ///  3---4---5
    ///  |   |   |
    ///  6---7---8
    SurfaceMesh mesh = meshWithPoints(9);
    const FaceIndex f0 = addFace(mesh, {0, 1, 4, 3});
    const FaceIndex f1 = addFace(mesh, {1, 2, 5, 4});
    const FaceIndex f2 = addFace(mesh, {3, 4, 7, 6});
    const FaceIndex f3 = addFace(mesh, {4, 5, 8, 7});

    auto joined = mesh.joinFaces({f0, f1, f2, f3});

    ASSERT_TRUE(joined);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.pointCount(), 8);
    EXPECT_FALSE(hasPoint(mesh, 4));
    EXPECT_EQ(mesh.faceSize(joined.unwrap().face), 8);
    EXPECT_EQ(faceLabels(mesh, joined.unwrap().face), (std::vector<u32>{0, 1, 2, 5, 8, 7, 6, 3}));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesSingleFaceIsUnchanged) {
    SurfaceMesh mesh = meshWithPoints(3);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});

    auto joined = mesh.joinFaces({f0});

    ASSERT_TRUE(joined);
    EXPECT_EQ(joined.unwrap().face, f0);
    EXPECT_EQ(mesh.faceCount(), 1);
}

TEST(SurfaceMeshTest, JoinFacesRejectsNonAdjacentFaces) {
    SurfaceMesh mesh = meshWithPoints(6);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});
    const FaceIndex f1 = addFace(mesh, {3, 4, 5});

    EXPECT_FALSE(mesh.joinFaces({f0, f1}));
    EXPECT_EQ(mesh.faceCount(), 2);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesRejectsFacesMeetingAtAPoint) {
    SurfaceMesh mesh = meshWithPoints(5);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});
    const FaceIndex f1 = addFace(mesh, {0, 3, 4});

    EXPECT_FALSE(mesh.joinFaces({f0, f1}));
    EXPECT_EQ(mesh.faceCount(), 2);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesRejectsRingWithHole) {
    ///   0---1---2---3
    ///   |   |   |   |
    ///   4---5---6---7
    ///   |   |   |   |
    ///   8---9--10--11
    ///   |   |   |   |
    ///  12--13--14--15
    /// The eight quads around the center one are bounded by two loops.
    SurfaceMesh mesh = meshWithPoints(16);
    std::vector<FaceIndex> ring;
    for (u32 row = 0; row < 3; ++row) {
        for (u32 col = 0; col < 3; ++col) {
            const u32 corner = row * 4 + col;
            const FaceIndex face = addFace(mesh, {corner, corner + 1, corner + 5, corner + 4});
            if (row != 1 || col != 1) {
                ring.push_back(face);
            }
        }
    }

    EXPECT_FALSE(mesh.joinFaces(ring));
    EXPECT_EQ(mesh.faceCount(), 9);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesNonUniformQuads) {
    ///  0---1---2
    ///  |   |   |
    ///  3---4---5
    ///  |       |
    ///  6-------7
    SurfaceMesh mesh = meshWithPoints(8);
    const FaceIndex f0 = addFace(mesh, {0, 1, 4, 3});
    const FaceIndex f1 = addFace(mesh, {1, 2, 5, 4});
    addFace(mesh, {3, 4, 5, 7, 6});

    ASSERT_TRUE(mesh.joinFaces({f0, f1}));
    EXPECT_EQ(mesh.pointCount(), 8);
    EXPECT_EQ(mesh.edgeCount(), 9);
    EXPECT_EQ(mesh.faceCount(), 2);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, JoinFacesRejectsInvalidInput) {
    SurfaceMesh mesh = meshWithPoints(3);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});

    EXPECT_FALSE(mesh.joinFaces({}));
    EXPECT_FALSE(mesh.joinFaces({FaceIndex{}}));
    EXPECT_FALSE(mesh.joinFaces({FaceIndex(1)}));
    EXPECT_FALSE(mesh.joinFaces({f0, f0}));
    EXPECT_EQ(mesh.faceCount(), 1);
}

TEST(SurfaceMeshTest, JoinFacesCarriesCornerAndFaceAttributes) {
    SurfaceMesh mesh = meshWithPoints(4);
    const FaceIndex f0 = addFace(mesh, {0, 1, 2});
    const FaceIndex f1 = addFace(mesh, {1, 3, 2});
    const Attribute<u32> source_corner{"source_corner", AttributeDomain::Corner};
    ASSERT_TRUE(mesh.attributes().add(source_corner));
    ASSERT_TRUE(mesh.attributes().add(attributes::material_slot));
    auto &sources = mesh.attributes().writable(source_corner).unwrap().get();
    for (const CornerIndex corner : mesh.corners()) {
        sources[corner.value] = 100 + corner.value;
    }
    ASSERT_TRUE(mesh.attributes().set(attributes::material_slot, {f0.value, f1.value}, {3U, 4U}));
    std::vector<u32> boundary_corners;
    for (const CornerIndex corner : mesh.corners()) {
        if (adjacency(mesh).edgeFaceCount(mesh.cornerEdge(corner)) == 1) {
            boundary_corners.push_back(100 + corner.value);
        }
    }

    const FaceIndex joined = mesh.joinFaces({f0, f1}).expect("adjacent triangles").face;

    EXPECT_EQ(mesh.attributes().get(attributes::material_slot).unwrap().get()[joined.value], 3U);
    std::vector<u32> carried;
    for (const CornerIndex corner : mesh.faceCorners(joined)) {
        carried.push_back(mesh.attributes().get(source_corner).unwrap().get()[corner.value]);
    }
    std::sort(carried.begin(), carried.end());
    std::sort(boundary_corners.begin(), boundary_corners.end());
    EXPECT_EQ(carried, boundary_corners);
}

// ===================== removeEdge / removePoint =====================

TEST(SurfaceMeshTest, RemoveEdgeInterior) {
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {1, 3, 2});

    ASSERT_TRUE(mesh.removeEdge(edge(mesh, 1, 2)));

    EXPECT_EQ(mesh.faceCount(), 0);
    EXPECT_FALSE(hasEdge(mesh, 1, 2));
    // The faces' other edges and every point stay.
    EXPECT_TRUE(hasEdge(mesh, 0, 1));
    EXPECT_TRUE(hasEdge(mesh, 1, 3));
    EXPECT_TRUE(hasEdge(mesh, 2, 3));
    EXPECT_TRUE(hasEdge(mesh, 0, 2));
    EXPECT_EQ(mesh.pointCount(), 4);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RemoveEdgeBoundary) {
    SurfaceMesh mesh = meshWithPoints(3);
    addFace(mesh, {0, 1, 2});

    ASSERT_TRUE(mesh.removeEdge(edge(mesh, 0, 1)));

    EXPECT_EQ(mesh.faceCount(), 0);
    EXPECT_FALSE(hasEdge(mesh, 0, 1));
    EXPECT_TRUE(hasEdge(mesh, 1, 2));
    EXPECT_TRUE(hasEdge(mesh, 0, 2));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RemoveEdgeRejectsMissingEdge) {
    SurfaceMesh mesh = meshWithPoints(3);
    addFace(mesh, {0, 1, 2});

    EXPECT_FALSE(mesh.removeEdge(EdgeIndex(99)));
    EXPECT_EQ(mesh.faceCount(), 1);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RemovePointRemovesItsStar) {
    Fan fan;
    SurfaceMesh &mesh = fan.mesh;

    ASSERT_TRUE(mesh.removePoint(P(mesh, 0)));

    EXPECT_EQ(mesh.faceCount(), 0);
    EXPECT_FALSE(hasPoint(mesh, 0));
    EXPECT_EQ(mesh.pointCount(), 6);
    // Only the rim edges, which do not touch point 0, are left.
    EXPECT_EQ(mesh.edgeCount(), 5);
    expectValid(mesh);
}

// ===================== dissolveEdge =====================

TEST(SurfaceMeshTest, DissolveEdgeRejectsBoundaryAndMissingEdges) {
    SurfaceMesh mesh = meshWithPoints(3);
    addFace(mesh, {0, 1, 2});

    EXPECT_FALSE(mesh.dissolveEdge(edge(mesh, 0, 1)));
    EXPECT_FALSE(mesh.dissolveEdge(EdgeIndex(99)));
    EXPECT_EQ(mesh.faceCount(), 1);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, DissolveEdgeManifoldQuads) {
    ///  0---1---2
    ///  |   |   |
    ///  3---4---5
    SurfaceMesh mesh = meshWithPoints(6);
    addFace(mesh, {0, 1, 4, 3});
    addFace(mesh, {1, 2, 5, 4});
    EXPECT_EQ(mesh.edgeCount(), 7);

    auto result = mesh.dissolveEdge(edge(mesh, 1, 4));

    ASSERT_TRUE(result);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.edgeCount(), 6);
    EXPECT_EQ(mesh.pointCount(), 6);
    EXPECT_EQ(mesh.faceSize(result.unwrap().face), 6);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, DissolveEdgeTrianglesIntoQuad) {
    SurfaceMesh mesh = meshWithPoints(4);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {0, 2, 3});

    auto result = mesh.dissolveEdge(edge(mesh, 0, 2));

    ASSERT_TRUE(result);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.faceSize(result.unwrap().face), 4);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, NonManifoldEdgeIsRepresentedButNotDissolved) {
    SurfaceMesh mesh = meshWithPoints(5);
    addFace(mesh, {0, 1, 2});
    addFace(mesh, {1, 0, 3});
    addFace(mesh, {1, 0, 4});

    EXPECT_EQ(adjacency(mesh).edgeFaceCount(edge(mesh, 0, 1)), 3);
    EXPECT_FALSE(adjacency(mesh).isManifold(P(mesh, 0)));
    EXPECT_FALSE(mesh.dissolveEdge(edge(mesh, 0, 1)));
    expectValid(mesh);
}

TEST(SurfaceMeshTest, DissolveEdgeThenJoinFaces) {
    ///  0---1---2---3
    ///  |   |   |   |
    ///  4---5---6---7
    SurfaceMesh mesh = meshWithPoints(8);
    addFace(mesh, {0, 1, 5, 4});
    addFace(mesh, {1, 2, 6, 5});
    addFace(mesh, {2, 3, 7, 6});

    auto merged = mesh.dissolveEdge(edge(mesh, 1, 5));
    ASSERT_TRUE(merged);
    EXPECT_EQ(mesh.faceCount(), 2);
    expectValid(mesh);

    auto merged_all = mesh.joinFaces({merged.unwrap().face, F(mesh, {2, 3, 7, 6})});
    ASSERT_TRUE(merged_all);
    EXPECT_EQ(mesh.faceCount(), 1);
    EXPECT_EQ(mesh.faceSize(merged_all.unwrap().face), 8);
    expectValid(mesh);
}

// ===================== addFace / validate =====================

TEST(SurfaceMeshTest, AddFaceRejectsInvalidPolygons) {
    SurfaceMesh mesh = meshWithPoints(3);

    EXPECT_FALSE(mesh.addFace({PointIndex(0), PointIndex(1)}));
    EXPECT_FALSE(mesh.addFace({PointIndex(0), PointIndex(1), PointIndex(1)}));
    EXPECT_FALSE(mesh.addFace({PointIndex(0), PointIndex(1), PointIndex(7)}));
    EXPECT_EQ(mesh.faceCount(), 0);
    EXPECT_EQ(mesh.edgeCount(), 0);
}

TEST(SurfaceMeshTest, ValidateAfterEdits) {
    SurfaceMesh empty;
    expectValid(empty);

    SurfaceMesh mesh = meshWithPoints(6);
    addFace(mesh, {0, 1, 4, 3});
    addFace(mesh, {1, 2, 5, 4});
    expectValid(mesh);

    ASSERT_TRUE(mesh.dissolveEdge(edge(mesh, 1, 4)));
    expectValid(mesh);

    addFace(mesh, {0, 3, 5, 2});
    expectValid(mesh);
}

// ===================== bulk edits =====================

TEST(SurfaceMeshTest, RemoveFacesRenumbersInOrder) {
    Fan fan;
    SurfaceMesh &mesh = fan.mesh;
    const Attribute<i32> tag{"tag", AttributeDomain::Point};
    ASSERT_TRUE(mesh.attributes().add(tag, -1));
    auto &tags = mesh.attributes().writable(tag).unwrap().get();
    for (const PointIndex point : mesh.points()) {
        tags[point.value] = static_cast<i32>(point.value);
    }
    std::vector<u8> remove(mesh.faceCount(), 0);
    remove[2] = 1;
    remove[3] = 1;

    const ElementRemap remap = mesh.removeFaces(remove).expect("a full mask");

    EXPECT_EQ(mesh.pointCount(), 6);
    EXPECT_EQ(mesh.faceCount(), 3);
    EXPECT_FALSE(remap.points[6].valid());
    EXPECT_FALSE(remap.faces[2].valid());
    EXPECT_EQ(remap.faces[4], FaceIndex(2));
    const auto &renumbered = mesh.attributes().get(tag).unwrap().get();
    for (u32 point = 0; point < 6; ++point) {
        EXPECT_EQ(remap.points[point], PointIndex(point));
        EXPECT_EQ(renumbered[point], static_cast<i32>(point));
    }
    EXPECT_EQ(faceLabels(mesh, FaceIndex(2)), (std::vector<u32>{0, 4, 5}));
    expectValences(mesh, {{0, 5}, {2, 2}});
    EXPECT_TRUE(mesh.hasRadialEdgeAdjacency());
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RemapPointsMergesPointsAndDropsDegenerateFaces) {
    ///  0---1
    ///  |  /|
    ///  | / |
    ///  |/  |
    ///  2---3
    fixtures::Polygons polygons;
    polygons.positions = {{0, 0, 0}, {1, 0, 0}, {2, 0, 0}, {3, 0, 0}};
    polygons.addFace({0, 1, 2});
    polygons.addFace({1, 3, 2});
    SurfaceMesh mesh = std::move(polygons).build();

    const ElementRemap remap =
        mesh.remapPoints({PointIndex(0), PointIndex(0), PointIndex(2), PointIndex(3)}).expect("idempotent target");

    EXPECT_EQ(mesh.pointCount(), 3);
    EXPECT_EQ(remap.points[1], PointIndex(0));
    EXPECT_EQ(remap.points[3], PointIndex(2));
    ASSERT_EQ(mesh.faceCount(), 1);
    EXPECT_FALSE(remap.faces[0].valid());
    EXPECT_EQ(faceLabels(mesh, FaceIndex(0)), (std::vector<u32>{0, 3, 2}));
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RemapPointsRejectsATargetThatMovesOn) {
    SurfaceMesh mesh = meshWithPoints(3);

    EXPECT_FALSE(mesh.remapPoints({PointIndex(1), PointIndex(2), PointIndex(2)}));
    EXPECT_FALSE(mesh.remapPoints({PointIndex(0), PointIndex(1)}));
    EXPECT_EQ(mesh.pointCount(), 3);
}

// ===================== attributes =====================

TEST(SurfaceMeshTest, AttributeRegistry) {
    SurfaceMesh mesh = meshWithPoints(2);
    MeshAttributes &attributes = mesh.attributes();

    EXPECT_TRUE(attributes.has(attributes::position.name));
    EXPECT_FALSE(attributes.remove(attributes::position.name));
    ASSERT_TRUE(attributes.add<Eigen::Vector4f>("color", AttributeDomain::Point, Eigen::Vector4f::Ones()));
    EXPECT_FALSE(attributes.add<f32>("color", AttributeDomain::Face));
    EXPECT_FALSE(attributes.add<f32>(".corner_point", AttributeDomain::Corner));
    EXPECT_EQ(attributes.domain("color").unwrap(), AttributeDomain::Point);
    EXPECT_FALSE(attributes.get<f32>("color"));
    EXPECT_FALSE(attributes.get<f32>("missing"));
    EXPECT_FALSE(attributes.has(".corner_point"));
    for (const AttributeKey &key : attributes.keys()) {
        EXPECT_NE(key.name.front(), '.') << key.name;
    }

    mesh.addPoint();
    const auto &color = attributes.get<Eigen::Vector4f>("color").unwrap().get();
    ASSERT_EQ(color.size(), 3);
    for (const auto &value : color) {
        EXPECT_EQ(value, Eigen::Vector4f::Ones());
    }
    expectValid(mesh);

    EXPECT_TRUE(attributes.remove("color"));
    EXPECT_FALSE(attributes.has("color"));
    EXPECT_FALSE(attributes.remove("color"));
}

TEST(SurfaceMeshTest, AdjacencyIsBuiltByLocalEditsAndReleasedOnRequest) {
    SurfaceMesh mesh = fixtures::grid(1);
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    EXPECT_FALSE(mesh.radialEdgeAdjacency());
    EXPECT_EQ(mesh.attributes().adjacencyBytes(), 0U);

    mesh.addPoint();

    EXPECT_TRUE(mesh.hasRadialEdgeAdjacency());
    EXPECT_GT(mesh.attributes().adjacencyBytes(), 0U);
    expectValid(mesh);
    mesh.releaseRadialEdgeAdjacency();
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    EXPECT_EQ(mesh.attributes().adjacencyBytes(), 0U);
    expectValid(mesh);
}

TEST(SurfaceMeshTest, RandomOperationSequencesKeepInvariants) {
    std::mt19937 random(20261020);
    std::uniform_int_distribution<int> byte(0, 255);
    for (int run = 0; run < 300; ++run) {
        std::vector<u8> data(512);
        for (u8 &value : data) {
            value = static_cast<u8>(byte(random));
        }
        auto result = surface_mesh_ops::run(data.data(), data.size());
        ASSERT_TRUE(result) << "run " << run << ": " << result.unwrap_err();
    }
}

TEST(SurfaceMeshTest, OperationSequencesOnAModelKeepInvariants) {
    // The fuzz driver starts from loose points; a real model exercises long disk and radial cycles.
    SurfaceMesh mesh = fixtures::loadTestObj("bunny_head/Bunny_head.obj");
    auto removed = mesh.record([](SurfaceMesh &edited) -> Result<Unit, std::string> {
        for (u32 i = 0; i < 50 && edited.pointCount() > 0; ++i) {
            if (auto moves = edited.removePoint(PointIndex((i * 7919U) % edited.pointCount())); !moves) {
                return Err(std::move(moves).unwrap_err());
            }
        }
        return edited.validate();
    });
    ASSERT_TRUE(removed) << removed.unwrap_err();
    const SurfaceMesh original = fixtures::loadTestObj("bunny_head/Bunny_head.obj");

    ASSERT_TRUE(removed.unwrap().undo(mesh));

    // The removals built the adjacency, so undoing them releases it again.
    EXPECT_FALSE(mesh.hasRadialEdgeAdjacency());
    EXPECT_EQ(mesh.cornerPoints(), original.cornerPoints());
    EXPECT_EQ(mesh.edgePoints(), original.edgePoints());
    EXPECT_EQ(mesh.positions(), original.positions());
    expectValid(mesh);
}
