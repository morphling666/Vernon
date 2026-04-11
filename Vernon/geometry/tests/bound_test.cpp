#include "geometry/common/bound.hpp"
#include <gtest/gtest.h>
#include <random>

using namespace vernon::geometry;

// Tolerance for float containment checks in invariant tests (rounding can put points just outside).
static constexpr float k_tolerance = 1e-5f;

TEST(BoundTest, AxisAlignedBound) {
    // 1. test ray intersection
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 3));
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    RayIntersectionf aabb_intersection = aabb.rayIntersection(ray);
    EXPECT_EQ(aabb_intersection.is_hit, true);
    EXPECT_FLOAT_EQ(aabb_intersection.t, 2);
    // 2. test in bound
    EXPECT_EQ(aabb.inBound(Eigen::Vector3f(2, 2, 2)), true);
    EXPECT_EQ(aabb.inBound(Eigen::Vector3f(4, 4, 4)), false);
    EXPECT_EQ(aabb.inBound(Eigen::Vector3f(-1, -1, -1)), false);
    // check boundry case
    EXPECT_EQ(aabb.inBound(Eigen::Vector3f(0, 0, 0)), true);
    EXPECT_EQ(aabb.inBound(Eigen::Vector3f(3, 4, 3)), true);
    // 3. test union with point
    aabb.Union(Eigen::Vector3f(2, 2, 2));
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(aabb.minVertex()(i), 0);
        EXPECT_FLOAT_EQ(aabb.maxVertex()(i), Eigen::Vector3f(3, 4, 3)(i));
    }
    // 4. test union with other aabb
    AxisAlignedBound3f other(Eigen::Vector3f(-1, -1, -1), Eigen::Vector3f(4, 4, 4));
    aabb.Union(other);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(aabb.minVertex()(i), -1);
        EXPECT_FLOAT_EQ(aabb.maxVertex()(i), 4);
    }
    // 5. test uninited aabb
    AxisAlignedBound3f uninited;
    EXPECT_EQ(uninited.valid(), false);
    uninited.Union(aabb);
    EXPECT_EQ(uninited.valid(), true);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(uninited.minVertex()(i), -1);
        EXPECT_FLOAT_EQ(uninited.maxVertex()(i), 4);
    }
    // 6. test aabb intersection
    AxisAlignedBound3f intersect_one(Eigen::Vector3f(-2, -2, -2), Eigen::Vector3f(1, 1, 1));
    EXPECT_EQ(aabb.boundIntersection(intersect_one), true);
    AxisAlignedBound3f not_intersect_one(Eigen::Vector3f(-2, -2, -2), Eigen::Vector3f(-1.5, -1.5, -1.5));
    EXPECT_EQ(aabb.boundIntersection(not_intersect_one), false);
    // 7. cloest point to aabb
    Eigen::Vector3f closest_near = aabb.closestPointInVolume(Eigen::Vector3f(-2, -2, -2)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(closest_near(i), -1);
    }
    Eigen::Vector3f closest_center = aabb.closestPointInVolume(Eigen::Vector3f(0, 0, 0)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(closest_center(i), 0);
    }
}

TEST(BoundTest, SphereBound) {
    // 1. test ray intersection
    SphereBound3f sbb(4, Eigen::Vector3f(0, 0, 0));
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    RayIntersectionf sbb_intersection = sbb.rayIntersection(ray);
    EXPECT_EQ(sbb_intersection.is_hit, true);
    EXPECT_FLOAT_EQ(sbb_intersection.t, 1);
    // 2. test in bound
    EXPECT_EQ(sbb.inBound(Eigen::Vector3f(2, 2, 2)), true);
    EXPECT_EQ(sbb.inBound(Eigen::Vector3f(4, 4, 4)), false);
    // check boundry case
    EXPECT_EQ(sbb.inBound(Eigen::Vector3f(0, 0, 4)), true);
    // 3. test union with point
    sbb.Union(Eigen::Vector3f(2, 2, 2));
    EXPECT_FLOAT_EQ(sbb.radius(), 4);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sbb.center()(i), 0);
    }
    sbb.Union(Eigen::Vector3f(0, 0, 6));
    EXPECT_FLOAT_EQ(sbb.radius(), 5);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sbb.center()(i), Eigen::Vector3f(0, 0, 1)(i));
    }
    // 4. test union with other sbb
    SphereBound3f other(2, Eigen::Vector3f(0, 0, 0));
    sbb.Union(other);
    EXPECT_FLOAT_EQ(sbb.radius(), 5);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sbb.center()(i), Eigen::Vector3f(0, 0, 1)(i));
    }
    sbb.Union(SphereBound3f(3, Eigen::Vector3f(0, 0, 5)));
    EXPECT_FLOAT_EQ(sbb.radius(), 6);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(sbb.center()(i), Eigen::Vector3f(0, 0, 2)(i));
    }
    // 5. test uninited aabb
    SphereBound3f uninited;
    EXPECT_EQ(uninited.valid(), false);
    uninited.Union(sbb);
    EXPECT_EQ(uninited.valid(), true);
    EXPECT_FLOAT_EQ(uninited.radius(), 6);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(uninited.center()(i), Eigen::Vector3f(0, 0, 2)(i));
    }
    // 6. test sbb intersection
    SphereBound3f intersect_one(6, Eigen::Vector3f(0, 0, 3));
    EXPECT_EQ(sbb.boundIntersection(intersect_one), true);
    SphereBound3f not_intersect_one(2, Eigen::Vector3f(0, 0, 12));
    EXPECT_EQ(sbb.boundIntersection(not_intersect_one), false);
    // 7. cloest point to sbb
    Eigen::Vector3f closest_near = sbb.closestPointInVolume(Eigen::Vector3f(-2, -2, -2)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(closest_near(i), -2);
    }
    Eigen::Vector3f closest_far = sbb.closestPointInVolume(Eigen::Vector3f(0, 0, 10)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(closest_far(i), Eigen::Vector3f(0, 0, 8)(i));
    }
}

TEST(BoundTest, AxisAlignedSphereBoundMixed) {
    // test boundset
    Bounds3f bounds;
    bounds.emplace<AxisAlignedBound3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 3));
    bounds.emplace<SphereBound3f>(4);
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    // 1. test ray intersection with aabb
    RayIntersectionf aabb_res = bounds.rayIntersection<AxisAlignedBound3f>(ray);
    EXPECT_EQ(aabb_res.is_hit, true);
    EXPECT_FLOAT_EQ(aabb_res.t, 2);
    // 2. test ray intersection with sbb
    RayIntersectionf sbb_res = bounds.rayIntersection<SphereBound3f>(ray);
    EXPECT_EQ(sbb_res.is_hit, true);
    EXPECT_FLOAT_EQ(sbb_res.t, 1);
    // 3. test aabb-sbb, aabb-aabb, sbb-sbb intersection
    AxisAlignedBound3f *aabb = bounds.get<AxisAlignedBound3f>();
    SphereBound3f *sbb = bounds.get<SphereBound3f>();
    EXPECT_EQ(aabb->boundIntersection(*aabb), true);
    EXPECT_EQ(aabb->boundIntersection(*sbb), true);
    EXPECT_EQ(sbb->boundIntersection(*sbb), true);
    EXPECT_EQ(sbb->boundIntersection(*aabb), true);
}

// --- Property / invariant tests: no exact numbers, only "for any valid input, P holds" ---

TEST(BoundTest, AABBUnionThenInBound) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    Eigen::Vector3f point(2.f, 3.f, -1.f);
    aabb.Union(point);
    EXPECT_TRUE(aabb.inBound(point)) << "Union(point) must contain point";
}

TEST(BoundTest, AABBClosestPointInVolumeInsideOrOnBound) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 2, 2));
    Eigen::Vector3f outside(5, 5, 5);
    auto closest = aabb.closestPointInVolume(outside);
    EXPECT_TRUE(std::isfinite(closest.point(0)) && std::isfinite(closest.point(1)) && std::isfinite(closest.point(2)));
    EXPECT_TRUE(aabb.inBound(closest.point)) << "closestPointInVolume must return point inside or on bound";
}

TEST(BoundTest, AABBRayHitNonNegativeT) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 2, 2));
    Ray3f ray{Eigen::Vector3f(-1, 1, 1), Eigen::Vector3f(1, 0, 0).normalized()};
    auto hit = aabb.rayIntersection(ray);
    if (hit.is_hit) {
        EXPECT_GE(hit.t, 0.f) << "hit t must be non-negative";
        Eigen::Vector3f hit_point = ray.position() + hit.t * ray.direction();
        EXPECT_TRUE(aabb.inBound(hit_point)) << "hit point must be on or inside bound";
    }
}

TEST(BoundTest, AABBBoundIntersectionSymmetric) {
    AxisAlignedBound3f aabb_a(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    AxisAlignedBound3f aabb_b(Eigen::Vector3f(0.5f, 0.5f, 0.5f), Eigen::Vector3f(2, 2, 2));
    EXPECT_EQ(aabb_a.boundIntersection(aabb_b), aabb_b.boundIntersection(aabb_a));
}

TEST(BoundTest, SphereUnionThenInBound) {
    SphereBound3f sbb(1.f, Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f point(3.f, 0.f, 0.f);
    sbb.Union(point);
    EXPECT_TRUE(sbb.inBound(point)) << "Union(point) must contain point";
}

TEST(BoundTest, SphereClosestPointInVolumeInsideOrOnBound) {
    SphereBound3f sbb(2.f, Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f outside(10.f, 0.f, 0.f);
    auto closest = sbb.closestPointInVolume(outside);
    EXPECT_TRUE(std::isfinite(closest.point(0)) && std::isfinite(closest.point(1)) && std::isfinite(closest.point(2)));
    EXPECT_TRUE(sbb.inBound(closest.point)) << "closestPointInVolume must return point inside or on bound";
}

TEST(BoundTest, SphereRayHitNonNegativeT) {
    SphereBound3f sbb(2.f, Eigen::Vector3f(0, 0, 0));
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    auto hit = sbb.rayIntersection(ray);
    if (hit.is_hit) {
        EXPECT_GE(hit.t, 0.f);
        Eigen::Vector3f hit_point = ray.position() + hit.t * ray.direction();
        EXPECT_TRUE(sbb.inBound(hit_point));
    }
}

TEST(BoundTest, SphereBoundIntersectionSymmetric) {
    SphereBound3f sphere_a(2.f, Eigen::Vector3f(0, 0, 0));
    SphereBound3f sphere_b(1.f, Eigen::Vector3f(1, 0, 0));
    EXPECT_EQ(sphere_a.boundIntersection(sphere_b), sphere_b.boundIntersection(sphere_a));
}

// --- Randomized invariant tests: same properties, many inputs (no fixed expected values) ---

static Eigen::Vector3f random_point(std::mt19937 &rng, float low, float high) {
    std::uniform_real_distribution<float> dist(low, high);
    return Eigen::Vector3f(dist(rng), dist(rng), dist(rng));
}

TEST(BoundTest, AABBRandomUnionThenInBound) {
    std::mt19937 rng(12345);
    const int num_iters = 300;
    for (int i = 0; i < num_iters; ++i) {
        Eigen::Vector3f min_v = random_point(rng, -5.f, 5.f);
        Eigen::Vector3f max_v = random_point(rng, -5.f, 5.f);
        for (int dim = 0; dim < 3; ++dim) {
            if (max_v(dim) < min_v(dim)) {
                std::swap(max_v(dim), min_v(dim));
            }
        }
        AxisAlignedBound3f aabb(min_v, max_v);
        Eigen::Vector3f point = random_point(rng, -10.f, 10.f);
        aabb.Union(point);
        EXPECT_TRUE(aabb.inBound(point)) << "Union(p) must contain p, i=" << i;
    }
}

TEST(BoundTest, AABBRandomClosestPointInVolumeInsideOrOnBound) {
    std::mt19937 rng(67890);
    const int num_iters = 300;
    for (int i = 0; i < num_iters; ++i) {
        Eigen::Vector3f min_v = random_point(rng, -4.f, 4.f);
        Eigen::Vector3f max_v = random_point(rng, -4.f, 4.f);
        for (int dim = 0; dim < 3; ++dim) {
            if (max_v(dim) < min_v(dim)) {
                std::swap(max_v(dim), min_v(dim));
            }
        }
        AxisAlignedBound3f aabb(min_v, max_v);
        Eigen::Vector3f query = random_point(rng, -15.f, 15.f);
        auto closest = aabb.closestPointInVolume(query);
        EXPECT_TRUE(std::isfinite(closest.point(0)) && std::isfinite(closest.point(1)) &&
                    std::isfinite(closest.point(2)))
            << "i=" << i;
        EXPECT_TRUE(aabb.inBound(closest.point)) << "closest point must be inside/on bound, i=" << i;
    }
}

TEST(BoundTest, AABBRandomRayHitInvariants) {
    std::mt19937 rng(11111);
    const int num_iters = 400;
    for (int i = 0; i < num_iters; ++i) {
        Eigen::Vector3f min_v = random_point(rng, -3.f, 3.f);
        Eigen::Vector3f max_v = random_point(rng, -3.f, 3.f);
        for (int dim = 0; dim < 3; ++dim) {
            if (max_v(dim) < min_v(dim)) {
                std::swap(max_v(dim), min_v(dim));
            }
        }
        AxisAlignedBound3f aabb(min_v, max_v);
        Eigen::Vector3f origin = random_point(rng, -8.f, 8.f);
        Eigen::Vector3f dir = random_point(rng, -1.f, 1.f);
        if (dir.norm() < 1e-6f) {
            continue;
        }
        Ray3f ray(origin, dir);
        auto hit = aabb.rayIntersection(ray);
        if (hit.is_hit) {
            EXPECT_GE(hit.t, 0.f) << "i=" << i;
            Eigen::Vector3f hit_point = ray.position() + hit.t * ray.direction();
            EXPECT_TRUE(aabb.inBound(hit_point)) << "i=" << i;
        }
    }
}

TEST(BoundTest, SphereRandomUnionThenInBound) {
    std::mt19937 rng(22222);
    const int num_iters = 300;
    for (int i = 0; i < num_iters; ++i) {
        float radius = std::uniform_real_distribution<float>(0.5f, 4.f)(rng);
        Eigen::Vector3f center = random_point(rng, -4.f, 4.f);
        SphereBound3f sbb(radius, center);
        Eigen::Vector3f point = random_point(rng, -10.f, 10.f);
        sbb.Union(point);
        EXPECT_TRUE(sbb.inBound(point, k_tolerance)) << "i=" << i;
    }
}

TEST(BoundTest, SphereRandomClosestPointInVolumeInsideOrOnBound) {
    std::mt19937 rng(33333);
    const int num_iters = 300;
    for (int i = 0; i < num_iters; ++i) {
        float radius = std::uniform_real_distribution<float>(0.5f, 5.f)(rng);
        Eigen::Vector3f center = random_point(rng, -4.f, 4.f);
        SphereBound3f sbb(radius, center);
        Eigen::Vector3f query = random_point(rng, -15.f, 15.f);
        auto closest = sbb.closestPointInVolume(query);
        EXPECT_TRUE(std::isfinite(closest.point(0)) && std::isfinite(closest.point(1)) &&
                    std::isfinite(closest.point(2)))
            << "i=" << i;
        EXPECT_TRUE(sbb.inBound(closest.point, k_tolerance)) << "i=" << i;
    }
}

TEST(BoundTest, SphereRandomRayHitInvariants) {
    std::mt19937 rng(44444);
    const int num_iters = 400;
    for (int i = 0; i < num_iters; ++i) {
        float radius = std::uniform_real_distribution<float>(0.5f, 4.f)(rng);
        SphereBound3f sbb(radius, random_point(rng, -4.f, 4.f));
        Eigen::Vector3f origin = random_point(rng, -10.f, 10.f);
        Eigen::Vector3f dir = random_point(rng, -1.f, 1.f);
        if (dir.norm() < 1e-6f) {
            continue;
        }
        Ray3f ray(origin, dir);
        auto hit = sbb.rayIntersection(ray);
        if (hit.is_hit) {
            EXPECT_GE(hit.t, 0.f) << "i=" << i;
            Eigen::Vector3f hit_point = ray.position() + hit.t * ray.direction();
            EXPECT_TRUE(sbb.inBound(hit_point, k_tolerance)) << "i=" << i;
        }
    }
}

TEST(BoundTest, AABBRandomBoundIntersectionSymmetric) {
    std::mt19937 rng(55555);
    const int num_iters = 200;
    for (int i = 0; i < num_iters; ++i) {
        Eigen::Vector3f min_a = random_point(rng, -5.f, 5.f);
        Eigen::Vector3f max_a = random_point(rng, -5.f, 5.f);
        Eigen::Vector3f min_b = random_point(rng, -5.f, 5.f);
        Eigen::Vector3f max_b = random_point(rng, -5.f, 5.f);
        for (int dim = 0; dim < 3; ++dim) {
            if (max_a(dim) < min_a(dim)) {
                std::swap(max_a(dim), min_a(dim));
            }
            if (max_b(dim) < min_b(dim)) {
                std::swap(max_b(dim), min_b(dim));
            }
        }
        AxisAlignedBound3f aabb_a(min_a, max_a);
        AxisAlignedBound3f aabb_b(min_b, max_b);
        EXPECT_EQ(aabb_a.boundIntersection(aabb_b), aabb_b.boundIntersection(aabb_a)) << "i=" << i;
    }
}

// --- Strict / edge / degenerate tests for coverage ---

TEST(BoundTest, AABBSinglePointUnion) {
    AxisAlignedBound3f aabb;
    EXPECT_FALSE(aabb.valid());
    Eigen::Vector3f p(1.f, 2.f, 3.f);
    aabb.Union(p);
    EXPECT_TRUE(aabb.valid());
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(aabb.minVertex()(i), p(i));
        EXPECT_FLOAT_EQ(aabb.maxVertex()(i), p(i));
    }
    EXPECT_TRUE(aabb.inBound(p));
}

TEST(BoundTest, AABBGetCornersAllInBound) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    auto corners = aabb.getCorners();
    EXPECT_EQ(corners.size(), 1u << 3);
    for (const auto &c : corners) {
        EXPECT_TRUE(aabb.inBound(c)) << "corner " << c.transpose() << " must be in bound";
        EXPECT_TRUE(std::isfinite(c(0)) && std::isfinite(c(1)) && std::isfinite(c(2)));
    }
}

TEST(BoundTest, AABBGetTransformedIdentity) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(1, 2, 3), Eigen::Vector3f(4, 5, 6));
    Eigen::Matrix4f id = Eigen::Matrix4f::Identity();
    auto transformed = aabb.getTransformed(id);
    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(transformed.minVertex()(i), aabb.minVertex()(i), k_tolerance);
        EXPECT_NEAR(transformed.maxVertex()(i), aabb.maxVertex()(i), k_tolerance);
    }
}

TEST(BoundTest, AABBCast) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(1.f, 2.f, 3.f), Eigen::Vector3f(4.f, 5.f, 6.f));
    auto aabb_d = aabb.cast<double>();
    for (int i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(static_cast<double>(aabb.minVertex()(i)), aabb_d.minVertex()(i));
        EXPECT_DOUBLE_EQ(static_cast<double>(aabb.maxVertex()(i)), aabb_d.maxVertex()(i));
    }
}

TEST(BoundTest, SphereBoundCast) {
    SphereBound3f sbb(2.f, Eigen::Vector3f(1.f, 2.f, 3.f));
    auto sbb_d = sbb.cast<double>();
    EXPECT_DOUBLE_EQ(static_cast<double>(sbb.radius()), sbb_d.radius());
    for (int i = 0; i < 3; ++i) {
        EXPECT_DOUBLE_EQ(static_cast<double>(sbb.center()(i)), sbb_d.center()(i));
    }
}

TEST(BoundTest, AABBNormalization) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 4, 6));
    Eigen::Vector3f min_n = aabb.normalization(aabb.minVertex());
    Eigen::Vector3f max_n = aabb.normalization(aabb.maxVertex());
    for (int i = 0; i < 3; ++i) {
        EXPECT_NEAR(min_n(i), 0.f, k_tolerance);
        EXPECT_NEAR(max_n(i), 1.f, k_tolerance);
    }
}

TEST(BoundTest, RayFromInsideAABBHitAtZero) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 2, 2));
    Eigen::Vector3f inside(1, 1, 1);
    Ray3f ray(inside, Eigen::Vector3f(1, 0, 0));
    auto hit = aabb.rayIntersection(ray);
    EXPECT_TRUE(hit.is_hit);
    EXPECT_FLOAT_EQ(hit.t, 0.f);
}

TEST(BoundTest, RayFromInsideSphereHitAtZero) {
    SphereBound3f sbb(2.f, Eigen::Vector3f(0, 0, 0));
    Eigen::Vector3f inside(0.5f, 0, 0);
    Ray3f ray(inside, Eigen::Vector3f(1, 0, 0));
    auto hit = sbb.rayIntersection(ray);
    EXPECT_TRUE(hit.is_hit);
    EXPECT_FLOAT_EQ(hit.t, 0.f);
}

TEST(BoundTest, AABBBuildBoundFromRange) {
    std::vector<Eigen::Vector3f> points = {{1, 2, 3}, {-1, 0, 1}, {2, 2, 2}};
    AxisAlignedBound3f aabb(points.begin(), points.end());
    EXPECT_TRUE(aabb.valid());
    EXPECT_NEAR(aabb.minVertex()(0), -1.f, k_tolerance);
    EXPECT_NEAR(aabb.minVertex()(1), 0.f, k_tolerance);
    EXPECT_NEAR(aabb.minVertex()(2), 1.f, k_tolerance);
    EXPECT_NEAR(aabb.maxVertex()(0), 2.f, k_tolerance);
    EXPECT_NEAR(aabb.maxVertex()(1), 2.f, k_tolerance);
    EXPECT_NEAR(aabb.maxVertex()(2), 3.f, k_tolerance);
    for (const auto &p : points) {
        EXPECT_TRUE(aabb.inBound(p));
    }
}

TEST(BoundTest, SphereBoundBuildBoundFromRange) {
    std::vector<Eigen::Vector3f> points = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}};
    SphereBound3f sbb(points.begin(), points.end());
    EXPECT_TRUE(sbb.valid());
    EXPECT_GE(sbb.radius(), 0.f);
    for (const auto &p : points) {
        EXPECT_TRUE(sbb.inBound(p, k_tolerance));
    }
}

TEST(BoundTest, BoundSetRayIntersectionMissingTypeReturnsNoHit) {
    Bounds3f bounds;
    bounds.emplace<AxisAlignedBound3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    Ray3f ray(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(-1, -1, -1).normalized());
    auto sbb_hit = bounds.rayIntersection<SphereBound3f>(ray);
    EXPECT_FALSE(sbb_hit.is_hit);
    EXPECT_FLOAT_EQ(sbb_hit.t, 0.f);
}

TEST(BoundTest, AABBRayMissNoHit) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    Ray3f ray(Eigen::Vector3f(2, 2, 2), Eigen::Vector3f(1, 1, 1).normalized());
    auto hit = aabb.rayIntersection(ray);
    EXPECT_FALSE(hit.is_hit);
}

TEST(BoundTest, SphereBoundRayMissNoHit) {
    SphereBound3f sbb(1.f, Eigen::Vector3f(0, 0, 0));
    Ray3f ray(Eigen::Vector3f(3, 0, 0), Eigen::Vector3f(1, 0, 0));
    auto hit = sbb.rayIntersection(ray);
    EXPECT_FALSE(hit.is_hit);
}

TEST(BoundTest, AABBUnionInvalidSkips) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    AxisAlignedBound3f invalid;
    EXPECT_FALSE(invalid.valid());
    aabb.Union(invalid);
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(aabb.minVertex()(i), 0.f);
        EXPECT_FLOAT_EQ(aabb.maxVertex()(i), 1.f);
    }
}

TEST(BoundTest, SphereBoundUnionInvalidSkips) {
    SphereBound3f sbb(1.f, Eigen::Vector3f(0, 0, 0));
    SphereBound3f invalid;
    EXPECT_FALSE(invalid.valid());
    sbb.Union(invalid);
    EXPECT_FLOAT_EQ(sbb.radius(), 1.f);
    EXPECT_FLOAT_EQ(sbb.center()(0), 0.f);
}

TEST(BoundTest, AABBLongestDim) {
    AxisAlignedBound3f aabb(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(2, 8, 4));
    EXPECT_EQ(aabb.longestDim(), 1);
    AxisAlignedBound3f aabb2(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 10));
    EXPECT_EQ(aabb2.longestDim(), 2);
}

TEST(BoundTest, AABBBuildBoundWithValueFunc) {
    std::vector<int> indices = {0, 1, 2};
    std::vector<Eigen::Vector3f> points = {{1, 2, 3}, {-1, 0, 1}, {2, 2, 2}};
    AxisAlignedBound3f aabb(indices.begin(), indices.end(),
                            [&points](std::vector<int>::const_iterator it) { return points[*it]; });
    EXPECT_TRUE(aabb.valid());
    EXPECT_NEAR(aabb.minVertex()(0), -1.f, k_tolerance);
    EXPECT_NEAR(aabb.maxVertex()(0), 2.f, k_tolerance);
}

TEST(BoundTest, SphereBoundBuildBoundWithValueFunc) {
    std::vector<int> indices = {0, 1, 2};
    std::vector<Eigen::Vector3f> points = {{0, 0, 0}, {2, 0, 0}, {0, 2, 0}};
    SphereBound3f sbb(indices.begin(), indices.end(),
                      [&points](std::vector<int>::const_iterator it) { return points[*it]; });
    EXPECT_TRUE(sbb.valid());
    EXPECT_GE(sbb.radius(), 0.f);
}

TEST(BoundTest, BoundSetUnionBoundSet) {
    Bounds3f a;
    a.emplace<AxisAlignedBound3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1));
    a.emplace<SphereBound3f>(2.f, Eigen::Vector3f(0, 0, 0));
    Bounds3f b;
    b.emplace<AxisAlignedBound3f>(Eigen::Vector3f(-1, -1, -1), Eigen::Vector3f(2, 2, 2));
    b.emplace<SphereBound3f>(3.f, Eigen::Vector3f(1, 0, 0));
    a.Union(b);
    auto *aabb = a.get<AxisAlignedBound3f>();
    ASSERT_NE(aabb, nullptr);
    EXPECT_NEAR(aabb->minVertex()(0), -1.f, k_tolerance);
    EXPECT_NEAR(aabb->maxVertex()(0), 2.f, k_tolerance);
}
