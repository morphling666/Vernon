#include "geometry/tests/placed_shapes.h"
#include <gtest/gtest.h>

#include <random>

using namespace vernon;
using namespace vernon::geometry;
using namespace vernon::geometry::testing;

namespace {

constexpr double k_tolerance = 1e-7;
constexpr int k_trials = 400;

template <int DIM> Eigen::Matrix<double, DIM, DIM> randomRotation(std::mt19937 &random) {
    std::normal_distribution<double> normal;
    if constexpr (DIM == 2) {
        return Eigen::Rotation2Dd(normal(random)).toRotationMatrix();
    } else {
        return Eigen::Quaterniond(normal(random), normal(random), normal(random), normal(random))
            .normalized()
            .toRotationMatrix();
    }
}

template <int DIM> using PlacedBox = Placed<Box<double, DIM>, double, DIM>;

template <int DIM> PlacedBox<DIM> randomBox(std::mt19937 &random) {
    std::uniform_real_distribution<double> size(0.3, 2.0);
    std::uniform_real_distribution<double> place(-1.5, 1.5);
    Eigen::Vector<double, DIM> sizes;
    Eigen::Vector<double, DIM> center;
    for (int i = 0; i < DIM; ++i) {
        sizes(i) = size(random);
        center(i) = place(random);
    }
    return {Box<double, DIM>(sizes), poseAt<double, DIM>(center, randomRotation<DIM>(random))};
}

/// \brief half the box's extent along the unit direction
template <int DIM> double reach(const PlacedBox<DIM> &box, const Eigen::Vector<double, DIM> &dir) {
    return (box.pose.linear().transpose() * dir).cwiseAbs().dot(box.shape.size() / 2);
}

/// \brief The largest gap between the boxes' shadows over the candidate separating axes: the face normals of both
/// and, in 3D, the cross products of their edges. Overlapping polytopes need the least push along one of those axes,
/// so a negative gap is exactly minus the penetration depth; a positive one only bounds the distance from below.
template <int DIM> double separatingAxisGap(const PlacedBox<DIM> &a, const PlacedBox<DIM> &b) {
    std::vector<Eigen::Vector<double, DIM>> axes;
    for (int i = 0; i < DIM; ++i) {
        axes.push_back(a.pose.linear().col(i));
        axes.push_back(b.pose.linear().col(i));
    }
    if constexpr (DIM == 3) {
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                const Eigen::Vector3d cross = a.pose.linear().col(i).cross(b.pose.linear().col(j));
                if (cross.norm() > 1e-6) {
                    axes.push_back(cross.normalized());
                }
            }
        }
    }
    double gap = -std::numeric_limits<double>::infinity();
    for (const Eigen::Vector<double, DIM> &axis : axes) {
        gap = std::max(gap, std::abs(axis.dot(b.pose.translation() - a.pose.translation())) - reach(a, axis) -
                                reach(b, axis));
    }
    return gap;
}

template <int DIM> void expectConsistent(const CollisionResult<double, DIM> &result) {
    EXPECT_NEAR(result.normal.norm(), 1, k_tolerance);
    EXPECT_LT((result.witness_b - (result.witness_a - (result.distance * result.normal))).norm(), 1e-6);
}

/// \brief Every random pair is checked against what bounds the answer from both sides: overlapping pairs against the
/// exact separating-axis depth and a push along the normal by that depth leaving them just apart; apart pairs against
/// the witnesses, which lie in the boxes and so bound the distance from above, and the normal's separating plane,
/// which bounds it from below.
template <int DIM> void checkRandomBoxPairs(u32 seed) {
    std::mt19937 random(seed);
    int overlapping = 0;
    for (int trial = 0; trial < k_trials; ++trial) {
        const PlacedBox<DIM> a = randomBox<DIM>(random);
        const PlacedBox<DIM> b = randomBox<DIM>(random);
        const CollisionResult<double, DIM> result = collide(a, b);
        expectConsistent(result);
        EXPECT_TRUE(a.shape.contain(a.pose.inverse().mapPoint(result.witness_a), 1e-6));
        EXPECT_TRUE(b.shape.contain(b.pose.inverse().mapPoint(result.witness_b), 1e-6));
        const double gap = separatingAxisGap(a, b);
        if (gap < 0) {
            ++overlapping;
            EXPECT_NEAR(result.distance, gap, 1e-6) << "trial " << trial;
            const double clearance = 1e-3;
            const PlacedBox<DIM> pushed{
                a.shape, poseAt<double, DIM>(a.pose.translation() + ((clearance - result.distance) * result.normal),
                                             a.pose.linear())};
            EXPECT_NEAR(collide(pushed, b).distance, clearance, 1e-6) << "trial " << trial;
        } else {
            EXPECT_GE(result.distance, gap - k_tolerance) << "trial " << trial;
            const double plane_gap = (result.normal.dot(a.pose.translation()) - reach(a, result.normal)) -
                                     (result.normal.dot(b.pose.translation()) + reach(b, result.normal));
            EXPECT_NEAR(plane_gap, result.distance, 1e-6) << "trial " << trial;
            EXPECT_NEAR((result.witness_a - result.witness_b).norm(), result.distance, 1e-6) << "trial " << trial;
        }
    }
    EXPECT_GT(overlapping, k_trials / 10);
    EXPECT_LT(overlapping, k_trials - (k_trials / 10));
}

} // namespace

TEST(ConvexCollisionTest, RandomBoxPairsMatchTheExactDistanceAndDepth) { checkRandomBoxPairs<3>(7); }

TEST(ConvexCollisionTest, RandomRectanglePairsMatchTheExactDistanceAndDepth) { checkRandomBoxPairs<2>(11); }

TEST(ConvexCollisionTest, RandomSpheresAgainstABoxMatchTheClosestPoint) {
    std::mt19937 random(5);
    std::uniform_real_distribution<double> radius(0.1, 1.0);
    std::uniform_real_distribution<double> place(-2.5, 2.5);
    for (int trial = 0; trial < k_trials; ++trial) {
        const PlacedBox<3> box = randomBox<3>(random);
        const Placed<Sphere3d, double> sphere{
            Sphere3d(radius(random)), poseAt<double, 3>(Eigen::Vector3d(place(random), place(random), place(random)))};
        const CollisionResult3d result = collide(box, sphere);
        expectConsistent(result);

        const Eigen::Vector3d local =
            box.pose.linear().transpose() * (sphere.pose.translation() - box.pose.translation());
        const Eigen::Vector3d half = box.shape.size() / 2;
        const Eigen::Vector3d clamped = local.cwiseMax(-half).cwiseMin(half);
        if ((clamped - local).norm() > 0) {
            const Eigen::Vector3d nearest = box.pose.mapPoint(clamped);
            EXPECT_NEAR(result.distance, (sphere.pose.translation() - nearest).norm() - sphere.shape.radius(), 1e-6)
                << "trial " << trial;
            EXPECT_LT((result.witness_a - nearest).norm(), 1e-6) << "trial " << trial;
        } else {
            EXPECT_NEAR(result.distance, -((half - local.cwiseAbs()).minCoeff() + sphere.shape.radius()), 1e-6)
                << "trial " << trial;
        }
    }
}

TEST(ConvexCollisionTest, BoxesTouchingFaceToFaceAreZeroApartAcrossTheFace) {
    const CollisionResult3d result =
        geometry::collide(Box3d(Eigen::Vector3d::Constant(2)), poseAt<double, 3>(Eigen::Vector3d::Zero()),
                          Box3d(Eigen::Vector3d::Constant(2)), poseAt<double, 3>(Eigen::Vector3d(2, 0.5, 0.25)));
    expectConsistent(result);
    EXPECT_NEAR(result.distance, 0, k_tolerance);
    EXPECT_TRUE(result.collision());
    EXPECT_LT((result.normal - Eigen::Vector3d(-1, 0, 0)).norm(), 1e-6);
}

TEST(ConvexCollisionTest, CoresWhoseDifferenceIsFlatTouchAcrossTheirPlane) {
    const SegmentCore<double, 3> along_x{Eigen::Vector3d(-1, 0, 0), Eigen::Vector3d(1, 0, 0)};
    const SegmentCore<double, 3> along_y{Eigen::Vector3d(0, -1, 0), Eigen::Vector3d(0, 1, 0)};
    const CollisionResult3d result =
        convexCollision<3>(posed<double, 3>(along_x, RelativePose<3>::identity()),
                           posed<double, 3>(along_y, RelativePose<3>::identity()), 0.5, 0.5);
    expectConsistent(result);
    EXPECT_NEAR(result.distance, -1, k_tolerance);
    EXPECT_NEAR(std::abs(result.normal.z()), 1, k_tolerance);
}
