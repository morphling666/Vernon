#include "geometry/common/sparse_sdf.h"
#include "mesh_fixtures.h"

#include <gtest/gtest.h>

#include <cmath>
#include <map>
#include <random>

using namespace vernon;
using namespace vernon::geometry;

namespace {

struct Mesh {
    std::vector<Eigen::Vector3d> vertices;
    std::vector<std::array<u32, 3>> faces;
};

Mesh boxMesh(const Eigen::Vector3d &half) {
    Mesh mesh;
    for (u32 corner = 0; corner < 8; ++corner) {
        mesh.vertices.emplace_back((corner & 1U) != 0 ? half.x() : -half.x(), (corner & 2U) != 0 ? half.y() : -half.y(),
                                   (corner & 4U) != 0 ? half.z() : -half.z());
    }
    mesh.faces = {{0, 2, 1}, {1, 2, 3}, {4, 5, 6}, {5, 7, 6}, {0, 1, 4}, {1, 5, 4},
                  {2, 6, 3}, {3, 6, 7}, {0, 4, 2}, {2, 4, 6}, {1, 3, 5}, {3, 7, 5}};
    return mesh;
}

f64 boxDistance(const Eigen::Vector3d &point, const Eigen::Vector3d &half) {
    const Eigen::Vector3d q = point.cwiseAbs() - half;
    return q.cwiseMax(0.0).norm() + std::min(q.maxCoeff(), 0.0);
}

Mesh sphereMesh(f64 radius, int subdivisions) {
    const f64 t = (1 + std::sqrt(5.0)) / 2;
    Mesh mesh;
    for (const Eigen::Vector3d &v :
         {Eigen::Vector3d(-1, t, 0), Eigen::Vector3d(1, t, 0), Eigen::Vector3d(-1, -t, 0), Eigen::Vector3d(1, -t, 0),
          Eigen::Vector3d(0, -1, t), Eigen::Vector3d(0, 1, t), Eigen::Vector3d(0, -1, -t), Eigen::Vector3d(0, 1, -t),
          Eigen::Vector3d(t, 0, -1), Eigen::Vector3d(t, 0, 1), Eigen::Vector3d(-t, 0, -1), Eigen::Vector3d(-t, 0, 1)}) {
        mesh.vertices.push_back(v.normalized());
    }
    mesh.faces = {{0, 11, 5},  {0, 5, 1},  {0, 1, 7},  {0, 7, 10}, {0, 10, 11}, {1, 5, 9}, {5, 11, 4},
                  {11, 10, 2}, {10, 7, 6}, {7, 1, 8},  {3, 9, 4},  {3, 4, 2},   {3, 2, 6}, {3, 6, 8},
                  {3, 8, 9},   {4, 9, 5},  {2, 4, 11}, {6, 2, 10}, {8, 6, 7},   {9, 8, 1}};
    for (int level = 0; level < subdivisions; ++level) {
        std::map<std::pair<u32, u32>, u32> middle;
        const auto midpoint = [&](u32 i, u32 j) {
            const std::pair<u32, u32> key{std::min(i, j), std::max(i, j)};
            if (const auto found = middle.find(key); found != middle.end()) {
                return found->second;
            }
            mesh.vertices.push_back((mesh.vertices[i] + mesh.vertices[j]).normalized());
            return middle[key] = static_cast<u32>(mesh.vertices.size() - 1);
        };
        std::vector<std::array<u32, 3>> refined;
        for (const auto &[a, b, c] : mesh.faces) {
            const u32 ab = midpoint(a, b);
            const u32 bc = midpoint(b, c);
            const u32 ca = midpoint(c, a);
            refined.insert(refined.end(), {{a, ab, ca}, {b, bc, ab}, {c, ca, bc}, {ab, bc, ca}});
        }
        mesh.faces = std::move(refined);
    }
    for (Eigen::Vector3d &vertex : mesh.vertices) {
        vertex *= radius;
    }
    return mesh;
}

Mesh torusMesh(f64 major, f64 minor, u32 around = 48, u32 tube = 24) {
    Mesh mesh;
    for (u32 i = 0; i < around; ++i) {
        for (u32 j = 0; j < tube; ++j) {
            const f64 u = 2 * EIGEN_PI * i / around;
            const f64 v = 2 * EIGEN_PI * j / tube;
            const f64 ring = major + (minor * std::cos(v));
            mesh.vertices.emplace_back(ring * std::cos(u), ring * std::sin(u), minor * std::sin(v));
        }
    }
    for (u32 i = 0; i < around; ++i) {
        for (u32 j = 0; j < tube; ++j) {
            const u32 a = (i * tube) + j;
            const u32 b = (((i + 1) % around) * tube) + j;
            const u32 c = (((i + 1) % around) * tube) + ((j + 1) % tube);
            const u32 d = (i * tube) + ((j + 1) % tube);
            mesh.faces.push_back({a, b, c});
            mesh.faces.push_back({a, c, d});
        }
    }
    return mesh;
}

SparseSdf cooked(const Mesh &mesh, i32 cells) {
    SparseSdf sdf = SparseSdf::cook(mesh.vertices, mesh.faces, cells).expect("a cooked field");
    const auto valid = sdf.validate();
    EXPECT_TRUE(valid.is_ok()) << valid.unwrap_err();
    return sdf;
}

/// \brief random points of the field's box whose analytic distance lies within the band
template <typename Distance>
std::vector<Eigen::Vector3d> bandPoints(const SparseSdf &sdf, Distance &&distance, usize count, u32 seed) {
    std::mt19937 random(seed);
    std::vector<std::uniform_real_distribution<f64>> axes;
    for (int axis = 0; axis < 3; ++axis) {
        axes.emplace_back(sdf.low()(axis), sdf.high()(axis));
    }
    std::vector<Eigen::Vector3d> points;
    while (points.size() < count) {
        const Eigen::Vector3d point(axes[0](random), axes[1](random), axes[2](random));
        if (std::abs(distance(point)) <= sdf.band()) {
            points.push_back(point);
        }
    }
    return points;
}

} // namespace

TEST(SparseSdfTest, SignedDistancesToABoxMeshAreTheBoxDistance) {
    const Eigen::Vector3d half(0.3, 0.2, 0.1);
    const Mesh box = boxMesh(half);
    std::mt19937 random(1);
    std::uniform_real_distribution<f64> place(-0.6, 0.6);
    for (int i = 0; i < 500; ++i) {
        const Eigen::Vector3d point(place(random), place(random), place(random));
        EXPECT_NEAR(signedDistance(point, box.vertices, box.faces), boxDistance(point, half), 1e-12);
    }
}

TEST(SparseSdfTest, ABoxFieldSamplesItsDistanceAndGradientNearTheSurface) {
    const Eigen::Vector3d half(0.3, 0.2, 0.1);
    const SparseSdf sdf = cooked(boxMesh(half), 32);
    std::vector<f64> errors;
    for (const Eigen::Vector3d &point : bandPoints(sdf, [&](const auto &p) { return boxDistance(p, half); }, 400, 2)) {
        errors.push_back(std::abs(sdf.sample(point).distance - boxDistance(point, half)));
    }
    std::sort(errors.begin(), errors.end());
    EXPECT_LT(errors.back(), 0.5 * sdf.h()) << "trilinear samples miss a distance kink by under half a cell";
    EXPECT_LT(errors[errors.size() / 2], 1e-9) << "away from edges and medial planes, the distance is linear";
    for (int axis = 0; axis < 3; ++axis) {
        for (const f64 side : {-1.0, 1.0}) {
            Eigen::Vector3d at(0.01, -0.015, 0.005);
            at(axis) = side * (half(axis) + 0.01);
            EXPECT_TRUE(sdf.sample(at).gradient.isApprox(side * Eigen::Vector3d::Unit(axis), 1e-6))
                << sdf.sample(at).gradient.transpose();
        }
    }
}

TEST(SparseSdfTest, ASphereFieldMatchesTheSphereToItsFaceting) {
    const SparseSdf sdf = cooked(sphereMesh(0.5, 3), 32);
    for (const Eigen::Vector3d &point :
         bandPoints(sdf, [](const Eigen::Vector3d &p) { return p.norm() - 0.5; }, 400, 3)) {
        const SparseSdf::Sample sample = sdf.sample(point);
        EXPECT_NEAR(sample.distance, point.norm() - 0.5, 5e-3);
        EXPECT_GT(sample.gradient.normalized().dot(point.normalized()), 0.99);
    }
}

TEST(SparseSdfTest, BricksCoverOnlyTheBandAboutTheSurface) {
    const SparseSdf sdf = cooked(sphereMesh(0.5, 2), 32);
    const Eigen::Vector3i bricks = sdf.bricks();
    const Eigen::Vector3i middle = bricks / 2;
    EXPECT_GT(sdf.brickCount(), 0U);
    EXPECT_LT(sdf.brickCount(), static_cast<usize>(bricks.prod()));
    EXPECT_EQ(sdf.index()[middle.x() + (bricks.x() * (middle.y() + (bricks.y() * middle.z())))], -1)
        << "a deep brick is not stored";
    EXPECT_EQ(sdf.index()[0], -1) << "a far brick is not stored";
    EXPECT_NEAR(sdf.sample(Eigen::Vector3d::Zero()).distance, -0.5, SparseSdf::brick * sdf.h())
        << "the center's cone tip is off by a coarse cell";
}

TEST(SparseSdfTest, ATorusFieldIsPositiveInItsHoleAndNegativeInItsTube) {
    const SparseSdf sdf = cooked(torusMesh(0.4, 0.1), 48);
    EXPECT_NEAR(sdf.sample(Eigen::Vector3d::Zero()).distance, 0.3, SparseSdf::brick * sdf.h());
    EXPECT_NEAR(sdf.sample(Eigen::Vector3d(0.4, 0, 0)).distance, -0.1, 0.01);
    EXPECT_LT(sdf.sample(Eigen::Vector3d(0, 0.4, 0.05)).distance, 0);
    EXPECT_GT(sdf.sample(Eigen::Vector3d(0, 0, 0.5)).distance, 0);
}

TEST(SparseSdfTest, APointOutsideTheBoxAddsItsDistanceToTheBox) {
    const Eigen::Vector3d half(0.3, 0.2, 0.1);
    const SparseSdf sdf = cooked(boxMesh(half), 16);
    for (const Eigen::Vector3d &far : {Eigen::Vector3d(3, 0, 0), Eigen::Vector3d(0, -2, 1)}) {
        EXPECT_NEAR(sdf.sample(far).distance, boxDistance(far, half), 0.05 * boxDistance(far, half));
    }
    EXPECT_TRUE(sdf.sample(Eigen::Vector3d(3, 0, 0)).gradient.isApprox(Eigen::Vector3d::UnitX(), 1e-12));
}

TEST(SparseSdfTest, AnUnweldedCapsuleAssetCooksBySign) {
    const SurfaceMesh capsule = fixtures::loadTestObj("capsule/capsule.obj");
    const SparseSdf sdf = SparseSdf::cook(capsule, 16).expect("the capsule's field");
    const auto valid = sdf.validate();
    ASSERT_TRUE(valid.is_ok()) << valid.unwrap_err();
    EXPECT_LT(sdf.sample(Eigen::Vector3d::Zero()).distance, 0);
    EXPECT_LT(sdf.sample(Eigen::Vector3d(0, 0, 1.3)).distance, 0);
    EXPECT_NEAR(sdf.sample(Eigen::Vector3d(0, 0, 1.5)).distance, 0, sdf.h());
    EXPECT_NEAR(sdf.sample(Eigen::Vector3d(0, 0, 1.6)).distance, 0.1, sdf.h());
}

TEST(SparseSdfTest, PartsThatBreakAnInvariantDoNotMakeAField) {
    const SparseSdf sdf = cooked(boxMesh(Eigen::Vector3d(0.3, 0.2, 0.1)), 16);
    const auto rebuilt = [&](std::vector<f64> coarse, std::vector<i32> index, std::vector<f64> samples) {
        return SparseSdf::fromParts(sdf.low(), sdf.h(), sdf.bricks(), sdf.band(), std::move(coarse), std::move(index),
                                    std::move(samples));
    };
    EXPECT_TRUE(rebuilt(sdf.coarse(), sdf.index(), sdf.samples()).is_ok());

    std::vector<i32> twice = sdf.index();
    const auto first = std::find_if(twice.begin(), twice.end(), [](i32 row) { return row >= 0; });
    const auto second = std::find_if(first + 1, twice.end(), [](i32 row) { return row >= 0; });
    *second = *first;
    EXPECT_TRUE(rebuilt(sdf.coarse(), twice, sdf.samples()).is_err()) << "a brick row named twice";

    std::vector<f64> moved = sdf.samples();
    moved[0] += 1e-3;
    EXPECT_TRUE(rebuilt(sdf.coarse(), sdf.index(), moved).is_err()) << "a brick corner off the coarse grid";

    std::vector<f64> short_coarse = sdf.coarse();
    short_coarse.pop_back();
    EXPECT_TRUE(rebuilt(short_coarse, sdf.index(), sdf.samples()).is_err());
}

TEST(SparseSdfTest, AMeshWithoutFacesOrVolumeDoesNotCook) {
    EXPECT_TRUE(SparseSdf::cook(std::vector<Eigen::Vector3d>(3, Eigen::Vector3d::Zero()), {}).is_err());
    EXPECT_TRUE(SparseSdf::cook(std::vector<Eigen::Vector3d>(3, Eigen::Vector3d::Zero()), {{0, 1, 2}}).is_err());
    const Mesh box = boxMesh(Eigen::Vector3d::Ones());
    EXPECT_TRUE(SparseSdf::cook(box.vertices, {{0, 1, 8}}).is_err());
    EXPECT_TRUE(SparseSdf::cook(box.vertices, box.faces, 4).is_err());
}
