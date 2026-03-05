#include "geometry/algorithm/convex_collision.hpp"
#include <gtest/gtest.h>
#include <iostream>
#include <vector>
using namespace vernon;

template <int DIM>
geometry::SupportVertex<DIM> supportFunction(const std::vector<Eigen::Vector<double, DIM>> &convex,
                                             const Eigen::Vector<double, DIM> &v) {
    double max_support = std::numeric_limits<double>::lowest();
    int idx = -1;
    for (int i = 0; i < convex.size(); ++i) {
        double dot_val = convex[i].dot(v);
        if (dot_val > max_support) {
            max_support = dot_val;
            idx = i;
        }
    }
    return geometry::SupportVertex<DIM>{max_support, convex[idx], idx};
}

TEST(GJKTest, ConvexHullCollsion2d) {
    std::vector<Eigen::Vector2d> convex_a;
    std::vector<Eigen::Vector2d> convex_b;
    // 2D case
    convex_a.emplace_back(Eigen::Vector2d(0, 0));
    convex_a.emplace_back(Eigen::Vector2d(2, 0));

    convex_b.emplace_back(Eigen::Vector2d(1, 0.1));

    geometry::ConvexCollision2d convex_collision(
        [&convex_a](const Eigen::Vector2d &v) { return supportFunction<2>(convex_a, v); },
        [&convex_b](const Eigen::Vector2d &v) { return supportFunction<2>(convex_b, v); });

    auto result = convex_collision.distance();
    std::cout << "2d collide=" << result.collide << std::endl;
}

TEST(GJKTest, ConvexHullCollsion3d) {
    std::vector<Eigen::Vector3d> convex_a;
    std::vector<Eigen::Vector3d> convex_b;
    // 3D case
    convex_a.emplace_back(Eigen::Vector3d(0, 0, 0));
    convex_a.emplace_back(Eigen::Vector3d(1, 0, 1));
    convex_a.emplace_back(Eigen::Vector3d(1, 1, 0));

    convex_b.emplace_back(Eigen::Vector3d(0, 0.5, 0.5));
    convex_b.emplace_back(Eigen::Vector3d(2, 0.5, 0.5));
    convex_b.emplace_back(Eigen::Vector3d(1, 0.5, 1.5));
    convex_b.emplace_back(Eigen::Vector3d(1, 1.5, 0.5));

    geometry::ConvexCollision3d convex_collision(
        [&convex_a](const Eigen::Vector3d &v) { return supportFunction<3>(convex_a, v); },
        [&convex_b](const Eigen::Vector3d &v) { return supportFunction<3>(convex_b, v); });

    auto result = convex_collision.distance();
    std::cout << "3d collide=" << result.collide << std::endl;
}