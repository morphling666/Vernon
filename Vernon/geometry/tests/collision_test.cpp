#include "geometry/algorithm/quick_hull.h"
#include "geometry/tests/placed_shapes.h"
#include <gtest/gtest.h>

using namespace vernon;
using namespace vernon::geometry;
using namespace vernon::geometry::testing;

namespace {

constexpr float k_tolerance = 1e-5f;

void expectNear(const Eigen::Vector3f &actual, const Eigen::Vector3f &expected) {
    EXPECT_LT((actual - expected).norm(), k_tolerance) << actual.transpose() << " vs " << expected.transpose();
}

void expectResult(const CollisionResult3f &result, float distance, const Eigen::Vector3f &normal,
                  const Eigen::Vector3f &witness_a, const Eigen::Vector3f &witness_b) {
    EXPECT_NEAR(result.distance, distance, k_tolerance);
    EXPECT_EQ(result.collision(), distance <= 0);
    expectNear(result.normal, normal);
    expectNear(result.witness_a, witness_a);
    expectNear(result.witness_b, witness_b);
}

void expectFeature(const Option<Feature> &actual, const Feature &expected) {
    ASSERT_TRUE(actual);
    EXPECT_EQ(static_cast<int>(actual->kind), static_cast<int>(expected.kind));
    EXPECT_EQ(actual->id, expected.id);
}

void expectSame(const Option<Feature> &actual, const Option<Feature> &expected) {
    ASSERT_TRUE(expected);
    expectFeature(actual, *expected);
}

/// \brief the result conventions every pair keeps, whatever its closest points are
void expectConsistent(const CollisionResult3f &result) {
    EXPECT_NEAR(result.normal.norm(), 1.0f, k_tolerance);
    expectNear(result.witness_b, result.witness_a - (result.distance * result.normal));
}

/// \brief a cube of side 2 turned so its corner 0b111 points straight down
Placed<Box3f> cornerDown(const Eigen::Vector3f &lowest_corner) {
    const Eigen::Matrix3f orient =
        Eigen::Quaternionf::FromTwoVectors(Eigen::Vector3f::Ones().normalized(), -Eigen::Vector3f::UnitZ())
            .toRotationMatrix();
    return boxAt(Eigen::Vector3f::Constant(2), lowest_corner + Eigen::Vector3f(0, 0, std::sqrt(3.0f)), orient);
}

ConvexHullf hullOf(const std::vector<Eigen::Vector3d> &points) { return ConvexHullf(QuickHull(points).generate()); }

} // namespace

TEST(CollisionTest, SpheresApartAndOverlapping) {
    const Placed<Sphere3f> a = sphereAt(2, Eigen::Vector3f(-1.4f, -1.5f, -1.8f));
    expectResult(collide(a, sphereAt(2, Eigen::Vector3f(1, -1.5f, -1.8f))), -1.6f, Eigen::Vector3f(-1, 0, 0),
                 Eigen::Vector3f(0.6f, -1.5f, -1.8f), Eigen::Vector3f(-1, -1.5f, -1.8f));
    expectResult(collide(sphereAt(2), sphereAt(2, Eigen::Vector3f(5, 0, 0))), 1, Eigen::Vector3f(-1, 0, 0),
                 Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(3, 0, 0));
    EXPECT_FALSE(collide(a, sphereAt(2, Eigen::Vector3f(1, -1.5f, -1.8f))).feature_a);
}

TEST(CollisionTest, CapsuleAgainstSphereEitherWayRound) {
    const Placed<Capsule3f> capsule = capsuleBetween(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    expectResult(collide(capsule, sphereAt(2, Eigen::Vector3f(-1, 0, 0))), -3, Eigen::Vector3f(1, 0, 0),
                 Eigen::Vector3f(-2, 0, 0), Eigen::Vector3f(1, 0, 0));
    expectResult(collide(capsule, sphereAt(2, Eigen::Vector3f(5.4f, 0.8f, 0))), 1.4f, Eigen::Vector3f(-1, 0, 0),
                 Eigen::Vector3f(2, 0.8f, 0), Eigen::Vector3f(3.4f, 0.8f, 0));

    const Placed<Sphere3f> sphere = sphereAt(2, Eigen::Vector3f(-1.4f, -1.5f, -1.8f));
    expectResult(
        collide(sphere, capsuleBetween(Eigen::Vector3f(-1.2f, -1.5f, -2), Eigen::Vector3f(-1.2f, -1.5f, 0), 2)), -3.8f,
        Eigen::Vector3f(-1, 0, 0), Eigen::Vector3f(0.6f, -1.5f, -1.8f), Eigen::Vector3f(-3.2f, -1.5f, -1.8f));
    expectResult(collide(sphereAt(2), capsuleBetween(Eigen::Vector3f(-7, 0, -2), Eigen::Vector3f(-7, 0, 0), 2)), 3,
                 Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(-2, 0, 0), Eigen::Vector3f(-5, 0, 0));
}

TEST(CollisionTest, ParallelAndCrossingCapsules) {
    const Placed<Capsule3f> capsule = capsuleBetween(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    expectResult(collide(capsule, capsuleBetween(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2)), -3,
                 Eigen::Vector3f(-1, 0, 0), Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(-1, 0, 0));
    expectResult(collide(capsule, capsuleBetween(Eigen::Vector3f(5, 0, 0), Eigen::Vector3f(5, 1, 0), 2)), 1,
                 Eigen::Vector3f(-1, 0, 0), Eigen::Vector3f(2, 0, 0), Eigen::Vector3f(3, 0, 0));

    const Placed<Capsule3f> along_x = capsuleBetween(Eigen::Vector3f(-2, 0, 0), Eigen::Vector3f(2, 0, 0), 1);
    const Placed<Capsule3f> along_y = capsuleBetween(Eigen::Vector3f(0, -2, 1.5f), Eigen::Vector3f(0, 2, 1.5f), 1);
    expectResult(collide(along_x, along_y), -0.5f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0, 0, 1),
                 Eigen::Vector3f(0, 0, 0.5f));
}

TEST(CollisionTest, BoxAgainstSmoothShapesNamesTheBoxFace) {
    const Placed<Box3f> box = boxAt(Eigen::Vector3f(4, 4, 4));

    const CollisionResult3f inside = collide(box, sphereAt(2, Eigen::Vector3f(-1.4f, -1.5f, -1.8f)));
    expectResult(inside, -2.2f, Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(-1.4f, -1.5f, -2),
                 Eigen::Vector3f(-1.4f, -1.5f, 0.2f));
    expectFeature(inside.feature_a, Feature{FeatureKind::Face, 4});
    EXPECT_FALSE(inside.feature_b);

    const CollisionResult3f apart = collide(box, sphereAt(2, Eigen::Vector3f(1.5f, 6, 0)));
    expectResult(apart, 2, Eigen::Vector3f(0, -1, 0), Eigen::Vector3f(1.5f, 2, 0), Eigen::Vector3f(1.5f, 4, 0));
    expectFeature(apart.feature_a, Feature{FeatureKind::Face, 3});

    const CollisionResult3f corner = collide(box, sphereAt(1, Eigen::Vector3f(3, 3, 3)));
    expectResult(corner, std::sqrt(3.0f) - 1, -Eigen::Vector3f::Ones().normalized(), Eigen::Vector3f(2, 2, 2),
                 Eigen::Vector3f::Constant(3 - (1 / std::sqrt(3.0f))));
    expectFeature(corner.feature_a, Feature{FeatureKind::Vertex, 0b111});

    // the capsule lies along a box face, so its witnesses may sit anywhere along the axis
    const CollisionResult3f capsule =
        collide(box, capsuleBetween(Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(1, 1, 0), 2));
    expectConsistent(capsule);
    EXPECT_NEAR(capsule.distance, -3, k_tolerance);
    expectNear(capsule.normal, Eigen::Vector3f(-1, 0, 0));
    EXPECT_NEAR(capsule.witness_a.x(), 2, k_tolerance);
    EXPECT_GE(capsule.witness_a.y(), -k_tolerance);
    EXPECT_LE(capsule.witness_a.y(), 1 + k_tolerance);
    expectFeature(capsule.feature_a, Feature{FeatureKind::Face, 1});
}

TEST(CollisionTest, SmoothShapeAgainstBoxIsTheFlippedContact) {
    const Placed<Box3f> box = boxAt(Eigen::Vector3f(4, 4, 4));
    const Placed<Sphere3f> sphere = sphereAt(2, Eigen::Vector3f(-1.4f, -1.5f, -1.8f));
    const CollisionResult3f forward = collide(box, sphere);
    const CollisionResult3f backward = collide(sphere, box);
    EXPECT_NEAR(backward.distance, forward.distance, k_tolerance);
    expectNear(backward.normal, -forward.normal);
    expectNear(backward.witness_a, forward.witness_b);
    expectNear(backward.witness_b, forward.witness_a);
    expectSame(backward.feature_b, forward.feature_a);

    const Placed<Capsule3f> capsule = capsuleBetween(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(0, 1, 0), 2);
    const CollisionResult3f deep = collide(capsule, boxAt(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1.5f, 0.5f, 0)));
    expectConsistent(deep);
    EXPECT_NEAR(deep.distance, -2.5f, k_tolerance);
    expectNear(deep.normal, Eigen::Vector3f(-1, 0, 0));
    expectFeature(deep.feature_b, Feature{FeatureKind::Face, 0});
}

TEST(CollisionTest, BoxesFacingEachOther) {
    const Placed<Box3f> box = boxAt(Eigen::Vector3f(4, 4, 4));
    const CollisionResult3f apart = collide(box, boxAt(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(5, 0, 0)));
    expectConsistent(apart);
    EXPECT_NEAR(apart.distance, 1, k_tolerance);
    expectNear(apart.normal, Eigen::Vector3f(-1, 0, 0));
    EXPECT_NEAR(apart.witness_a.x(), 2, k_tolerance);

    const CollisionResult3f deep = collide(box, boxAt(Eigen::Vector3f(4, 4, 4), Eigen::Vector3f(1, 0.5f, 0.25f)));
    expectConsistent(deep);
    EXPECT_NEAR(deep.distance, -3, k_tolerance);
    expectNear(deep.normal, Eigen::Vector3f(-1, 0, 0));
    EXPECT_NEAR(deep.witness_a.x(), 2, k_tolerance);
    EXPECT_NEAR(deep.witness_b.x(), -1, k_tolerance);
}

TEST(CollisionTest, CornerAboveAFaceIsAVertexFaceContact) {
    const Placed<Box3f> floor = boxAt(Eigen::Vector3f(2, 2, 2));
    const CollisionResult3f apart = collide(floor, cornerDown(Eigen::Vector3f(0.3f, 0.2f, 1.5f)));
    expectResult(apart, 0.5f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0.3f, 0.2f, 1),
                 Eigen::Vector3f(0.3f, 0.2f, 1.5f));
    expectFeature(apart.feature_a, Feature{FeatureKind::Face, 5});
    expectFeature(apart.feature_b, Feature{FeatureKind::Vertex, 0b111});

    const CollisionResult3f sunk = collide(floor, cornerDown(Eigen::Vector3f(0.3f, 0.2f, 0.75f)));
    expectResult(sunk, -0.25f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0.3f, 0.2f, 1),
                 Eigen::Vector3f(0.3f, 0.2f, 0.75f));
    expectFeature(sunk.feature_a, Feature{FeatureKind::Face, 5});
    expectFeature(sunk.feature_b, Feature{FeatureKind::Vertex, 0b111});
}

TEST(CollisionTest, CrossedRidgesAreAnEdgeEdgeContact) {
    const float rise = std::sqrt(2.0f);
    // turned about y, the edge of corners 0b100 and 0b110 is the top ridge, along y
    const Placed<Box3f> lower =
        boxAt(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f::Zero(),
              Eigen::AngleAxisf(static_cast<f32>(EIGEN_PI) / 4, Eigen::Vector3f::UnitY()).toRotationMatrix());
    // turned about x, the edge of corners 0b000 and 0b001 is the bottom ridge, along x
    const Placed<Box3f> upper =
        boxAt(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(0.3f, 0.2f, rise + 0.5f + rise),
              Eigen::AngleAxisf(static_cast<f32>(EIGEN_PI) / 4, Eigen::Vector3f::UnitX()).toRotationMatrix());
    const CollisionResult3f result = collide(lower, upper);
    expectResult(result, 0.5f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0, 0.2f, rise),
                 Eigen::Vector3f(0, 0.2f, rise + 0.5f));
    expectSame(result.feature_a, lower.shape.feature({0b100, 0b110, 0}, 2));
    expectSame(result.feature_b, upper.shape.feature({0b000, 0b001, 0}, 2));
    ASSERT_TRUE(result.feature_a);
    EXPECT_EQ(result.feature_a->kind, FeatureKind::Edge);
}

TEST(CollisionTest, HullContactsNameMeshPointsAndFaces) {
    const ConvexHullf base = hullOf({{-1, -1, 0}, {2, -1, 0}, {-1, 2, 0}, {0, 0, -1}});
    const Eigen::Vector3d apex(0.2, 0.1, 0.5);
    const ConvexHullf spike = hullOf({apex, {-1, -1, 2}, {2, -1, 2}, {-1, 2, 2}});
    ASSERT_TRUE(base.validate().is_ok());
    ASSERT_TRUE(spike.validate().is_ok());

    const auto expectApexOnTopFace = [&](const CollisionResult3f &result) {
        ASSERT_TRUE(result.feature_a);
        ASSERT_EQ(result.feature_a->kind, FeatureKind::Face);
        for (const PointIndex point : base.mesh().facePoints(FaceIndex(result.feature_a->id))) {
            EXPECT_NEAR(base.positions()[point.value].z(), 0, k_tolerance);
        }
        ASSERT_TRUE(result.feature_b);
        ASSERT_EQ(result.feature_b->kind, FeatureKind::Vertex);
        expectNear(result.witness_b, Eigen::Vector3f(0.2f, 0.1f, result.witness_b.z()));
    };

    const CollisionResult3f apart = collide(Placed<ConvexHullf>{base, at(Eigen::Vector3f::Zero())},
                                            Placed<ConvexHullf>{spike, at(Eigen::Vector3f::Zero())});
    expectResult(apart, 0.5f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0.2f, 0.1f, 0),
                 Eigen::Vector3f(0.2f, 0.1f, 0.5f));
    expectApexOnTopFace(apart);
    expectNear(spike.positions()[apart.feature_b->id], apex.cast<float>());

    const CollisionResult3f deep = collide(Placed<ConvexHullf>{base, at(Eigen::Vector3f::Zero())},
                                           Placed<ConvexHullf>{spike, at(Eigen::Vector3f(0, 0, -0.7f))});
    expectResult(deep, -0.2f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(0.2f, 0.1f, 0),
                 Eigen::Vector3f(0.2f, 0.1f, -0.2f));
    expectApexOnTopFace(deep);
}

TEST(CollisionTest, SphereAgainstHullNamesTheHullFace) {
    const ConvexHullf base = hullOf({{-1, -1, 0}, {2, -1, 0}, {-1, 2, 0}, {0, 0, -1}});
    const CollisionResult3f result = collide(sphereAt(0.5f, Eigen::Vector3f(0.2f, 0.1f, 0.3f)),
                                             Placed<ConvexHullf>{base, at(Eigen::Vector3f::Zero())});
    expectResult(result, -0.2f, Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.2f, 0.1f, -0.2f),
                 Eigen::Vector3f(0.2f, 0.1f, 0));
    EXPECT_FALSE(result.feature_a);
    ASSERT_TRUE(result.feature_b);
    EXPECT_EQ(result.feature_b->kind, FeatureKind::Face);
}

TEST(CollisionTest, PlaneHoldsWhatLiesBelowIt) {
    const Placed<PlaneSurface3f> ground{PlaneSurface3f(Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0, 0, 1)),
                                        at(Eigen::Vector3f(0, 0, -1))};
    const CollisionResult3f sphere = collide(ground, sphereAt(0.5f, Eigen::Vector3f(1, 2, 0.25f)));
    expectResult(sphere, -0.25f, Eigen::Vector3f(0, 0, -1), Eigen::Vector3f(1, 2, 0), Eigen::Vector3f(1, 2, -0.25f));

    const CollisionResult3f corner = collide(cornerDown(Eigen::Vector3f(0.3f, 0.2f, 0.5f)), ground);
    expectResult(corner, 0.5f, Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0.3f, 0.2f, 0.5f),
                 Eigen::Vector3f(0.3f, 0.2f, 0));
    expectFeature(corner.feature_a, Feature{FeatureKind::Vertex, 0b111});
    EXPECT_FALSE(corner.feature_b);
}

TEST(CollisionTest, CylinderAgainstABoxRunsThroughItsSupport) {
    const Placed<Cylinderf> standing{Cylinderf(2, 0.5f), at(Eigen::Vector3f(0.2f, 0.1f, 1.9f))};
    const CollisionResult3f result = collide(boxAt(Eigen::Vector3f(4, 4, 2)), standing);
    expectConsistent(result);
    EXPECT_NEAR(result.distance, -0.1f, k_tolerance);
    expectNear(result.normal, Eigen::Vector3f(0, 0, -1));
    expectFeature(result.feature_a, Feature{FeatureKind::Face, 5});
    EXPECT_FALSE(result.feature_b);
}

TEST(CollisionTest, PosesFarFromTheOriginKeepTheShapesPrecision) {
    const Eigen::Vector3d far(6371000.0, -1234567.0, 2345678.0);
    const auto place = [&](const Eigen::Vector3d &offset) { return poseAt<double, 3>(far + offset); };
    const CollisionResult3d result = geometry::collide(Box3f(Eigen::Vector3f(2, 2, 2)), place(Eigen::Vector3d::Zero()),
                                                       Sphere3f(0.5f), place(Eigen::Vector3d(0.3, 0.2, 1.4)));
    EXPECT_NEAR(result.distance, -0.1, 1e-6);
    EXPECT_LT((result.witness_a - (far + Eigen::Vector3d(0.3, 0.2, 1))).norm(), 1e-6);
}
