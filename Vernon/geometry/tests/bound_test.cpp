#include "geometry/common/bound.h"
#include <gtest/gtest.h>
#include <iostream>

using namespace Vernon::Geometry;

TEST(BoundTest, BoundIntersection) {
    // bound test
    Bounds3f a;
    a.emplaceBound<AxisAlignedBound3f>(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(3, 4, 3));
    a.emplaceBound<SphereBound3f>(Eigen::Vector3f(0, 0, 0), 4);
    Ray3f ray{Eigen::Vector3f(0, 0, 5), Eigen::Vector3f(0, 0, -1)};
    RayIntersectionf aabb_res = a.rayIntersection<AxisAlignedBound3f>(ray);
    RayIntersectionf sbb_res = a.rayIntersection<SphereBound3f>(ray);
    std::cout << "aabb hit=" << aabb_res.is_hit << ", t=" << aabb_res.t << std::endl;
    std::cout << "sbb hit=" << sbb_res.is_hit << ", t=" << sbb_res.t << std::endl;
    AxisAlignedBound3f *aabb = a.getBound<AxisAlignedBound3f>();
    SphereBound3f *sbb = a.getBound<SphereBound3f>();
    std::cout << "aabb intersect aabb=" << aabb->boundIntersection(*aabb) << std::endl;
    std::cout << "aabb intersect sbb=" << aabb->boundIntersection(*sbb) << std::endl;
    std::cout << "sbb intersect sbb=" << sbb->boundIntersection(*sbb) << std::endl;
    std::cout << "sbb intersect aabb=" << sbb->boundIntersection(*aabb) << std::endl;
    // 4d triangle
    // Triangle<float, 4> tri(Eigen::Vector4f(1, 0, 0, 0), Eigen::Vector4f(0, 1, 0, 0), Eigen::Vector4f(0, 0, 1, 0));
    // std::cout << "normal=" << tri.normal() << std::endl;
}