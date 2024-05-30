#include "geometry/algorithm/GJK.h"
#include "geometry/common/convex_hull.h"
#include <gtest/gtest.h>
#include <iostream>

TEST(GJKTest, ConvexHullCollsion) {
    // Vernon::Geometry::ConvexHull a;
    // Vernon::Geometry::ConvexHull b;
    // // 3D case
    // a.points.emplace_back(Eigen::Vector3f(0, 0, 0));
    // a.points.emplace_back(Eigen::Vector3f(2, 0, 0));
    // a.points.emplace_back(Eigen::Vector3f(1, 0, 1));
    // a.points.emplace_back(Eigen::Vector3f(1, 1, 0));

    // b.points.emplace_back(Eigen::Vector3f(0, 0.5, 0.5));
    // b.points.emplace_back(Eigen::Vector3f(2, 0.5, 0.5));
    // b.points.emplace_back(Eigen::Vector3f(1, 0.5, 1.5));
    // b.points.emplace_back(Eigen::Vector3f(1, 1.5, 0.5));
    // 2D caae
    // a.points.emplace_back(Eigen::Vector3f(0, 1, 0));
    // a.points.emplace_back(Eigen::Vector3f(1, 0, 0));
    // a.points.emplace_back(Eigen::Vector3f(0, 0, 0));

    // b.points.emplace_back(Eigen::Vector3f(2.5, 1, 0));
    // b.points.emplace_back(Eigen::Vector3f(1.5, 0, 0));
    // b.points.emplace_back(Eigen::Vector3f(2.5, 0, 0));
    // Vernon::Geometry::GJK gjk(a, b);
    // Vernon::Geometry::CollsionResult res = gjk.convexDistance();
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