#include "geometry/algorithm/GJK.h"
#include "geometry/algorithm/convex_collision.h"
#include "geometry/common/convex_hull.h"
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
        [&convex_a](const Eigen::Vector2d &v) { return supportFunction(convex_a, v); },
        [&convex_b](const Eigen::Vector2d &v) { return supportFunction(convex_b, v); });

    auto result = convex_collision.gjk();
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
        [&convex_a](const Eigen::Vector3d &v) { return supportFunction(convex_a, v); },
        [&convex_b](const Eigen::Vector3d &v) { return supportFunction(convex_b, v); });

    auto result = convex_collision.gjk();
    std::cout << "3d collide=" << result.collide << std::endl;
    // std::cout << "dist=" << result.distance << std::endl;
    // std::cout << "witness a=" << result.info_a.witness_pos << std::endl;
    // std::cout << "witness b=" << result.info_b.witness_pos << std::endl;
    // Degenerated 3D case (2D)
    // a.points.emplace_back(Eigen::Vector3f(0, 1, 0));
    // a.points.emplace_back(Eigen::Vector3f(1, 0, 0));
    // a.points.emplace_back(Eigen::Vector3f(0, 0, 0));

    // b.points.emplace_back(Eigen::Vector3f(2.5, 1, 0));
    // b.points.emplace_back(Eigen::Vector3f(1.5, 0, 0));
    // b.points.emplace_back(Eigen::Vector3f(2.5, 0, 0));
    // vernon::geometry::GJK gjk(a, b);
    // vernon::geometry::CollsionResult res = gjk.convexDistance();
    // std::cout << "collide=" << res.collide << std::endl;
    // std::cout << "dist=" << res.distance << std::endl;
    // std::cout << "witness a=" << res.witness_a << std::endl;
    // std::cout << "witness b=" << res.witness_b << std::endl;
    // std::vector<int> A{1, 2, 3, 4};
    // std::vector<std::vector<int>> all_sets = gjk.subsets(A);
    // for (auto &set : all_sets) {
    //     std::cout << "set: {";
    //     for (auto &e : set) {
    //         std::cout << " " << e;
    //     }
    //     std::cout << " }" << std::endl;
    // }
}