#include "geometry/common/bound.hpp"
#include <gtest/gtest.h>

using namespace Vernon::Geometry;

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
    Eigen::Vector3f p1 = aabb.closestPointInVolume(Eigen::Vector3f(-2, -2, -2)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(p1(i), -1);
    }
    Eigen::Vector3f p2 = aabb.closestPointInVolume(Eigen::Vector3f(0, 0, 0)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(p2(i), 0);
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
    Eigen::Vector3f p1 = sbb.closestPointInVolume(Eigen::Vector3f(-2, -2, -2)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(p1(i), -2);
    }
    Eigen::Vector3f p2 = sbb.closestPointInVolume(Eigen::Vector3f(0, 0, 10)).point;
    for (int i = 0; i < 3; ++i) {
        EXPECT_FLOAT_EQ(p2(i), Eigen::Vector3f(0, 0, 8)(i));
    }
}

TEST(BoundTest, AxisAlignedSphereBoundMixed) {
    // test boundset
    Bounds3f a;
    a.emplaceBound<AxisAlignedBound3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 3));
    a.emplaceBound<SphereBound3f>(4);
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    // 1. test ray intersection with aabb
    RayIntersectionf aabb_res = a.rayIntersection<AxisAlignedBound3f>(ray);
    EXPECT_EQ(aabb_res.is_hit, true);
    EXPECT_FLOAT_EQ(aabb_res.t, 2);
    // 2. test ray intersection with sbb
    RayIntersectionf sbb_res = a.rayIntersection<SphereBound3f>(ray);
    EXPECT_EQ(sbb_res.is_hit, true);
    EXPECT_FLOAT_EQ(sbb_res.t, 1);
    // 3. test aabb-sbb, aabb-aabb, sbb-sbb intersection
    AxisAlignedBound3f *aabb = a.getBound<AxisAlignedBound3f>();
    SphereBound3f *sbb = a.getBound<SphereBound3f>();
    EXPECT_EQ(aabb->boundIntersection(*aabb), true);
    EXPECT_EQ(aabb->boundIntersection(*sbb), true);
    EXPECT_EQ(sbb->boundIntersection(*sbb), true);
    EXPECT_EQ(sbb->boundIntersection(*aabb), true);
}
