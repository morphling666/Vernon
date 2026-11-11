#include "geometry/algorithm/quick_hull.h"
#include "geometry/tests/placed_shapes.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;
using namespace vernon::geometry::testing;

namespace {

constexpr float k_tolerance = 1e-5f;

void expectNear(const Eigen::Vector3f &actual, const Eigen::Vector3f &expected, float tolerance = k_tolerance) {
    EXPECT_LT((actual - expected).norm(), tolerance) << actual.transpose() << " vs " << expected.transpose();
}

/// \brief the point conventions of every manifold, and every point as deep as `distance`
void expectFlat(const ContactManifoldf &manifold, float distance, const Eigen::Vector3f &normal) {
    expectNear(manifold.normal, normal);
    ASSERT_FALSE(manifold.points.empty());
    EXPECT_LE(manifold.points.size(), ContactManifoldf::max_points);
    for (const ContactPointf &point : manifold.points) {
        EXPECT_NEAR(point.distance, distance, k_tolerance);
        expectNear(point.witness_b, point.witness_a - (point.distance * manifold.normal));
    }
}

std::vector<Eigen::Vector3f> witnessesB(const ContactManifoldf &manifold) {
    std::vector<Eigen::Vector3f> points;
    for (const ContactPointf &point : manifold.points) {
        points.push_back(point.witness_b);
    }
    return points;
}

/// \brief whether every expected point is among the points, in any order
void expectPoints(const std::vector<Eigen::Vector3f> &points, const std::vector<Eigen::Vector3f> &expected) {
    ASSERT_EQ(points.size(), expected.size());
    for (const Eigen::Vector3f &want : expected) {
        EXPECT_TRUE(std::any_of(points.begin(), points.end(),
                                [&](const Eigen::Vector3f &point) { return (point - want).norm() < 1e-4f; }))
            << "missing " << want.transpose();
    }
}

/// \brief the top face of this floor is z = 0
Placed<Box3f> floorBox() { return boxAt(Eigen::Vector3f(4, 4, 2), Eigen::Vector3f(0, 0, -1)); }

Placed<PlaneSurface3f> groundPlane() {
    return {PlaneSurface3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitZ()), at(Eigen::Vector3f::Zero())};
}

std::vector<PointIndex> pointIndices(const std::vector<u32> &ids) {
    std::vector<PointIndex> points;
    for (const u32 id : ids) {
        points.emplace_back(id);
    }
    return points;
}

/// \brief two unit quads side by side over x in [-1, 1], y in [-1, 1], sharing the edge x = 0
TriangleMeshf flatFloor() {
    const std::vector<Eigen::Vector3f> positions{{-1, -1, 0}, {0, -1, 0}, {1, -1, 0}, {-1, 1, 0}, {0, 1, 0}, {1, 1, 0}};
    return TriangleMeshf(
        SurfaceMesh::fromPolygons(positions, {4, 4}, pointIndices({0, 1, 4, 3, 1, 2, 5, 4})).expect("quads"));
}

/// \brief corner i of the cube of side 2 sits at x = bit 0, y = bit 1, z = bit 2, faces wound outward
TriangleMeshf cubeMesh() {
    std::vector<Eigen::Vector3f> positions;
    for (u32 corner = 0; corner < 8; ++corner) {
        positions.emplace_back((corner & 1) != 0 ? 1.0F : -1.0F, (corner & 2) != 0 ? 1.0F : -1.0F,
                               (corner & 4) != 0 ? 1.0F : -1.0F);
    }
    const std::vector<u32> faces{0, 2, 3, 1, 4, 5, 7, 6, 0, 1, 5, 4, 2, 6, 7, 3, 0, 4, 6, 2, 1, 3, 7, 5};
    return TriangleMeshf(
        SurfaceMesh::fromPolygons(positions, std::vector<u32>(6, 4), pointIndices(faces)).expect("cube"));
}

Heightmapf grid(const std::function<float(float, float)> &height, int count, float cell) {
    Eigen::MatrixXf heights(count, count);
    const float half = static_cast<float>(count - 1) * cell / 2;
    for (int row = 0; row < count; ++row) {
        for (int col = 0; col < count; ++col) {
            heights(row, col) =
                height((static_cast<float>(col) * cell) - half, (static_cast<float>(row) * cell) - half);
        }
    }
    return Heightmapf(heights, Eigen::Vector2f::Constant(cell));
}

} // namespace

TEST(ContactsTest, BoxRestingOnABoxTouchesAtItsFourCorners) {
    const std::vector<ContactManifoldf> found =
        contacts(floorBox(), boxAt(Eigen::Vector3f::Ones(), Eigen::Vector3f(0.2f, 0.1f, 0.49f)));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(found[0]),
                 {{-0.3f, -0.4f, -0.01f}, {0.7f, -0.4f, -0.01f}, {-0.3f, 0.6f, -0.01f}, {0.7f, 0.6f, -0.01f}});
    for (const ContactPointf &point : found[0].points) {
        ASSERT_TRUE(point.feature_a);
        EXPECT_EQ(*point.feature_a, (Feature{FeatureKind::Face, 5}));
        ASSERT_TRUE(point.feature_b);
        EXPECT_EQ(point.feature_b->kind, FeatureKind::Vertex);
        EXPECT_EQ(point.feature_b->id & 0b100U, 0U);
    }
}

TEST(ContactsTest, TurnedSquaresOverlapInAnOctagonReducedToFourPoints) {
    const Placed<Box3f> lower = boxAt(Eigen::Vector3f(1, 1, 1), Eigen::Vector3f(0, 0, -0.5f));
    const Placed<Box3f> upper =
        boxAt(Eigen::Vector3f(1, 1, 1), Eigen::Vector3f(0, 0, 0.49f),
              Eigen::AngleAxisf(static_cast<f32>(EIGEN_PI) / 4, Eigen::Vector3f::UnitZ()).toRotationMatrix());
    const std::vector<ContactManifoldf> found = contacts(lower, upper);
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    ASSERT_EQ(found[0].points.size(), 4U);
    for (const ContactPointf &point : found[0].points) {
        EXPECT_LE(point.witness_a.head<2>().cwiseAbs().maxCoeff(), 0.5f + k_tolerance);
        EXPECT_LE(point.witness_a.head<2>().cwiseAbs().sum(), std::sqrt(0.5f) + k_tolerance);
        ASSERT_TRUE(point.feature_a);
        ASSERT_TRUE(point.feature_b);
        // every octagon corner is where an edge of one square crosses an edge of the other
        EXPECT_EQ(point.feature_a->kind, FeatureKind::Edge);
        EXPECT_EQ(point.feature_b->kind, FeatureKind::Edge);
    }
}

TEST(ContactsTest, BoxOnItsEdgeTouchesAtTheEdgeEnds) {
    const float drop = std::sqrt(0.5f) - 0.01f;
    const std::vector<ContactManifoldf> found =
        contacts(floorBox(),
                 boxAt(Eigen::Vector3f::Ones(), Eigen::Vector3f(0, 0, drop),
                       Eigen::AngleAxisf(static_cast<f32>(EIGEN_PI) / 4, Eigen::Vector3f::UnitX()).toRotationMatrix()));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(found[0]), {{-0.5f, 0, -0.01f}, {0.5f, 0, -0.01f}});
}

TEST(ContactsTest, CornerDownIsOnePoint) {
    const Eigen::Matrix3f orient =
        Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::Ones().normalized(), -Eigen::Vector3f::UnitZ())
            .toRotationMatrix();
    const std::vector<ContactManifoldf> found = contacts(
        floorBox(), boxAt(Eigen::Vector3f::Constant(2), Eigen::Vector3f(0.3f, 0.2f, std::sqrt(3.0f) - 0.25f), orient));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.25f, Eigen::Vector3f(0, 0, -1));
    ASSERT_EQ(found[0].points.size(), 1U);
    EXPECT_EQ(*found[0].points[0].feature_b, (Feature{FeatureKind::Vertex, 0b111}));
}

TEST(ContactsTest, CapsuleLyingOnABoxTouchesAtBothEnds) {
    const std::vector<ContactManifoldf> found = contacts(
        floorBox(), capsuleBetween(Eigen::Vector3f(-0.5f, 0.2f, 0.29f), Eigen::Vector3f(0.5f, 0.2f, 0.29f), 0.3f));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(found[0]), {{-0.5f, 0.2f, -0.01f}, {0.5f, 0.2f, -0.01f}});
    for (const ContactPointf &point : found[0].points) {
        EXPECT_EQ(*point.feature_a, (Feature{FeatureKind::Face, 5}));
        EXPECT_FALSE(point.feature_b);
    }
}

TEST(ContactsTest, CrossingCapsulesTouchAtOnePointAndParallelOnesAlongTheirOverlap) {
    const Placed<Capsule3f> lower = capsuleBetween(Eigen::Vector3f(-0.4f, 0, 0), Eigen::Vector3f(0.4f, 0, 0), 0.1f);
    const std::vector<ContactManifoldf> crossing =
        contacts(lower, capsuleBetween(Eigen::Vector3f(0, -0.4f, 0.18f), Eigen::Vector3f(0, 0.4f, 0.18f), 0.1f));
    ASSERT_EQ(crossing.size(), 1U);
    expectFlat(crossing[0], -0.02f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(crossing[0]), {{0, 0, 0.08f}});

    const std::vector<ContactManifoldf> parallel =
        contacts(lower, capsuleBetween(Eigen::Vector3f(0.2f, 0, 0.18f), Eigen::Vector3f(1, 0, 0.18f), 0.1f));
    ASSERT_EQ(parallel.size(), 1U);
    expectFlat(parallel[0], -0.02f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(parallel[0]), {{0.2f, 0, 0.08f}, {0.4f, 0, 0.08f}});
}

TEST(ContactsTest, DeepPenetrationIsTheLeastDepthOverAllDirections) {
    // EPA's expansion of this pair leaves a stale facet along the cylinder's axis, nearer than the true polytope.
    Eigen::Matrix3d ra;
    ra << 0.1406528248794739, -0.43623939167329906, -0.8887699229867841, -0.9731549490010589, 0.1042594467747592,
        -0.20518141483323624, 0.1821708760701651, 0.8937701946869406, -0.4098641372468411;
    Eigen::Matrix3d rb;
    rb << -0.8180657882008217, -0.5721585408331968, 0.05833498373185153, 0.5631024058619286, -0.776203694242402,
        0.28359038339999393, -0.11697883008423367, 0.26484416020761115, 0.9571695378124239;
    const Eigen::Vector3d ca(-0.00657203057766757, 0.02188705962785933, -0.0486461143017833);
    const Eigen::Vector3d cb(-0.07735868077985367, 0.12138848719348061, 0.08473982852901024);
    const Placed<Cylinderd, double> a{Cylinderd(2 * 0.14804204171752078, 0.2795157856065851),
                                      poseAt<double, 3>(ca, ra)};
    const Placed<Capsule3d, double> b{Capsule3d(2 * 0.05623345301235542, 0.07187730170738223),
                                      poseAt<double, 3>(cb, rb)};
    const CollisionResult<double, 3> found = geometry::collide(a.shape, a.pose, b.shape, b.pose);
    // the signed distance, the largest gap between the shapes over all directions, found by direct search
    EXPECT_NEAR(found.distance, -0.215236, 1e-6);
    // the witness on the cylinder lies on its surface
    const Eigen::Vector3d local = ra.transpose() * (found.witness_a - ca);
    EXPECT_NEAR(std::max(local.head<2>().norm() - 0.2795157856065851, std::abs(local.z()) - 0.14804204171752078), 0,
                1e-6);
    EXPECT_NEAR((found.witness_b - (found.witness_a - (found.distance * found.normal))).norm(), 0, 1e-6);
}

TEST(ContactsTest, SphereTouchesAtOnePointAndApartPairsWithinReachToo) {
    const std::vector<ContactManifoldf> found = contacts(floorBox(), sphereAt(0.5f, Eigen::Vector3f(0.3f, 0, 0.45f)));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.05f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(found[0]), {{0.3f, 0, -0.05f}});

    EXPECT_TRUE(contacts(floorBox(), sphereAt(0.5f, Eigen::Vector3f(0, 0, 0.6f))).empty());
    const std::vector<ContactManifoldf> near = contacts(floorBox(), sphereAt(0.5f, Eigen::Vector3f(0, 0, 0.6f)), 0.2f);
    ASSERT_EQ(near.size(), 1U);
    expectFlat(near[0], 0.1f, Eigen::Vector3f(0, 0, -1));
}

TEST(ContactsTest, PlaneHoldsTheFaceTurnedToIt) {
    const std::vector<ContactManifoldf> box =
        contacts(groundPlane(), boxAt(Eigen::Vector3f::Ones(), Eigen::Vector3f(5, 6, 0.48f)));
    ASSERT_EQ(box.size(), 1U);
    expectFlat(box[0], -0.02f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(box[0]),
                 {{4.5f, 5.5f, -0.02f}, {5.5f, 5.5f, -0.02f}, {4.5f, 6.5f, -0.02f}, {5.5f, 6.5f, -0.02f}});
    for (const ContactPointf &point : box[0].points) {
        EXPECT_FALSE(point.feature_a);
        ASSERT_TRUE(point.feature_b);
        EXPECT_EQ(point.feature_b->kind, FeatureKind::Vertex);
    }

    // a cylinder on its cap touches around the rim, kept to four points; on its side, along a line
    const std::vector<ContactManifoldf> standing =
        contacts(groundPlane(), Placed<Cylinderf>{Cylinderf(1, 0.5f), at(Eigen::Vector3f(0, 0, 0.49f))});
    ASSERT_EQ(standing.size(), 1U);
    expectFlat(standing[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    EXPECT_EQ(standing[0].points.size(), 4U);
    for (const ContactPointf &point : standing[0].points) {
        EXPECT_NEAR(point.witness_b.head<2>().norm(), 0.5f, k_tolerance);
    }
    const std::vector<ContactManifoldf> lying = contacts(
        groundPlane(),
        Placed<Cylinderf>{
            Cylinderf(1, 0.5f),
            at(Eigen::Vector3f(0, 0, 0.49f),
               Eigen::AngleAxisf(static_cast<f32>(EIGEN_PI) / 2, Eigen::Vector3f::UnitY()).toRotationMatrix())});
    ASSERT_EQ(lying.size(), 1U);
    expectFlat(lying[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(lying[0]), {{-0.5f, 0, -0.01f}, {0.5f, 0, -0.01f}});
}

TEST(ContactsTest, HullRestsOnItsFace) {
    std::vector<Eigen::Vector3d> corners;
    for (u32 corner = 0; corner < 8; ++corner) {
        corners.emplace_back((corner & 1) != 0 ? 0.5 : -0.5, (corner & 2) != 0 ? 0.5 : -0.5,
                             (corner & 4) != 0 ? 0.5 : -0.5);
    }
    const ConvexHullf hull(QuickHull(corners).generate());
    const std::vector<ContactManifoldf> found =
        contacts(floorBox(), Placed<ConvexHullf>{hull, at(Eigen::Vector3f(0, 0, 0.49f))});
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.01f, Eigen::Vector3f(0, 0, -1));
    EXPECT_EQ(found[0].points.size(), 4U);
}

TEST(ContactsTest, WorldPosesFarFromTheOriginKeepTheDepth) {
    const Eigen::Vector3d far(6371000.0, -1234567.0, 2345678.0);
    const std::vector<ContactManifoldd> found =
        geometry::contacts(Box3f(Eigen::Vector3f(4, 4, 2)), poseAt<double, 3>(far + Eigen::Vector3d(0, 0, -1)),
                           Box3f(Eigen::Vector3f::Ones()), poseAt<double, 3>(far + Eigen::Vector3d(0, 0, 0.499)));
    ASSERT_EQ(found.size(), 1U);
    ASSERT_EQ(found[0].points.size(), 4U);
    for (const ContactPointd &point : found[0].points) {
        EXPECT_NEAR(point.distance, -0.001, 1e-6);
        EXPECT_NEAR(point.witness_b.z() - far.z(), -0.001, 1e-6);
    }
}

TEST(ContactsTest, TriangleMeshKeepsTheMeshNumberingAndItsEdgesActivity) {
    const TriangleMeshf cube = cubeMesh();
    ASSERT_TRUE(cube.validate().is_ok());
    ASSERT_EQ(cube.triangleCount(), 12U);
    for (u32 index = 0; index < cube.triangleCount(); ++index) {
        const MeshTriangle<float> triangle = cube.triangle(index);
        EXPECT_EQ(triangle.face.kind, FeatureKind::Face);
        for (int edge = 0; edge < 3; ++edge) {
            // the cube's edges turn by a right angle; a quad's diagonal is flat
            EXPECT_EQ(triangle.edgeActive(edge), triangle.edge_features[edge].kind == FeatureKind::Edge);
            EXPECT_EQ(triangle.vertex_features[edge].kind, FeatureKind::Vertex);
        }
    }
    const TriangleMeshf floor = flatFloor();
    ASSERT_TRUE(floor.validate().is_ok());
    for (u32 index = 0; index < floor.triangleCount(); ++index) {
        const MeshTriangle<float> triangle = floor.triangle(index);
        for (int edge = 0; edge < 3; ++edge) {
            const Eigen::Vector3f &a = triangle.corners[edge];
            const Eigen::Vector3f &b = triangle.corners[(edge + 1) % 3];
            const bool border = (std::abs(a.x()) == 1 && a.x() == b.x()) || (std::abs(a.y()) == 1 && a.y() == b.y());
            EXPECT_EQ(triangle.edgeActive(edge), border) << a.transpose() << " to " << b.transpose();
        }
    }
}

TEST(ContactsTest, BoxAcrossCoplanarTrianglesGetsOneFlatManifold) {
    // the box overhangs the seam x = 0 by 0.05 but sinks 0.15: against the left triangles alone the shallowest way
    // out is sideways across the seam, which an inactive edge must not give
    const Placed<TriangleMeshf> floor{flatFloor(), at(Eigen::Vector3f::Zero())};
    const std::vector<ContactManifoldf> found =
        contacts(floor, boxAt(Eigen::Vector3f::Ones(), Eigen::Vector3f(0.45f, 0, 0.35f)));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.15f, Eigen::Vector3f(0, 0, -1));
    EXPECT_EQ(found[0].points.size(), 4U);
    for (const ContactPointf &point : found[0].points) {
        ASSERT_TRUE(point.feature_a);
        EXPECT_NE(point.feature_a->kind, FeatureKind::Vertex);
    }

    const std::vector<ContactManifoldf> flipped =
        contacts(boxAt(Eigen::Vector3f::Ones(), Eigen::Vector3f(0.45f, 0, 0.35f)), floor);
    ASSERT_EQ(flipped.size(), 1U);
    expectFlat(flipped[0], -0.15f, Eigen::Vector3f(0, 0, 1));
}

TEST(ContactsTest, SphereOverASeamTouchesOnce) {
    const Placed<TriangleMeshf> floor{flatFloor(), at(Eigen::Vector3f::Zero())};
    const std::vector<ContactManifoldf> found = contacts(floor, sphereAt(0.25f, Eigen::Vector3f(0, 0.3f, 0.2f)));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.05f, Eigen::Vector3f(0, 0, -1));
    expectPoints(witnessesB(found[0]), {{0, 0.3f, -0.05f}});
}

TEST(ContactsTest, HeightmapNumbersItsGridAndSamplesItsSurface) {
    const Heightmapf flat = grid([](float, float) { return 0.0f; }, 3, 1);
    EXPECT_EQ(flat.aabb().minVertex(), Eigen::Vector3f(-1, -1, 0));
    const MeshTriangle<float> lower = flat.triangle(0, 0, 0);
    expectNear(lower.corners[0], Eigen::Vector3f(-1, -1, 0));
    expectNear(lower.corners[1], Eigen::Vector3f(0, -1, 0));
    expectNear(lower.corners[2], Eigen::Vector3f(-1, 0, 0));
    expectNear(lower.normal(), Eigen::Vector3f(0, 0, 1));
    EXPECT_EQ(lower.face, (Feature{FeatureKind::Face, 0}));
    EXPECT_EQ(lower.vertex_features[1], (Feature{FeatureKind::Vertex, 1}));
    EXPECT_EQ(lower.edge_features[0], (Feature{FeatureKind::Edge, 0}));
    EXPECT_EQ(lower.edge_features[1], (Feature{FeatureKind::Edge, 2}));
    EXPECT_EQ(lower.edge_features[2], (Feature{FeatureKind::Edge, 1}));
    // grid borders are active, flat insides are not
    EXPECT_EQ(lower.active_edges, 0b101);
    EXPECT_EQ(flat.triangle(0, 0, 1).active_edges, 0);
    EXPECT_EQ(flat.triangle(1, 1, 1).active_edges, 0b101);
    EXPECT_EQ(flat.triangle(1, 1, 1).face, (Feature{FeatureKind::Face, 7}));

    const Heightmapf ridge = grid([](float x, float) { return -std::abs(x); }, 3, 1);
    EXPECT_TRUE(ridge.triangle(0, 0, 1).edgeActive(2));
    EXPECT_TRUE(ridge.triangle(0, 1, 0).edgeActive(2));
    const Heightmapf valley = grid([](float x, float) { return std::abs(x); }, 3, 1);
    EXPECT_FALSE(valley.triangle(0, 0, 1).edgeActive(2));
    EXPECT_FALSE(valley.triangle(0, 1, 0).edgeActive(2));

    const Heightmapf slope = grid([](float x, float) { return 0.5f * x; }, 5, 0.5f);
    ASSERT_TRUE(slope.sampleHeight(0.3f, 0.2f));
    EXPECT_NEAR(*slope.sampleHeight(0.3f, 0.2f), 0.15f, k_tolerance);
    expectNear(*slope.sampleNormal(0.3f, 0.2f), Eigen::Vector3f(-0.5f, 0, 1).normalized());
    EXPECT_FALSE(slope.sampleHeight(1.1f, 0));
}

TEST(ContactsTest, SphereOnAHeightmapSlopeIsPushedAlongItsNormal) {
    const Placed<Heightmapf> slope{grid([](float x, float) { return 0.5f * x; }, 5, 0.5f), at(Eigen::Vector3f::Zero())};
    const Eigen::Vector3f up = Eigen::Vector3f(-0.5f, 0, 1).normalized();
    const Eigen::Vector3f surface(0.3f, 0.2f, 0.15f);
    const std::vector<ContactManifoldf> found = contacts(slope, sphereAt(0.25f, surface + (0.2f * up)));
    ASSERT_EQ(found.size(), 1U);
    expectFlat(found[0], -0.05f, -up);
    expectPoints(witnessesB(found[0]), {surface - (0.05f * up)});
}
