#include "geometry/common/common.hpp"
#include "geometry/common/plane.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace vernon;

TEST(ShapeTest, Plane) {
    // plane equation f = ax+by+cz-d
    // fit plane
    // J = min{sum{(a*x_i+b*y_i+c*z_i-d)^2}}
    // L = sum{(a*x_i+b*y_i+c*z_i-d)^2}
    // dJ/da = sum{x_i(a*x_i+b*y_i+c*z_i-d)} = 0
    // dJ/db = sum{y_i(a*x_i+b*y_i+c*z_i-d)} = 0
    // dJ/dc = sum{z_i(a*x_i+b*y_i+c*z_i-d)} = 0
    // dJ/dd = a*sum{x_i}+b*sum{y_i}+c*sum{z_i}-n*d = 0 => d=a*sum{x_i}+b*sum{y_i}+c*sum{z_i}/n
    // [sum{x_i*(x_i-sum{x_i}/n)} sum{x_i*(y_i-sum{y_i}/n)} sum{x_i*(z_i-sum{z_i}/n)}] [a]   [0]
    // [sum{y_i*(x_i-sum{x_i}/n)} sum{y_i*(y_i-sum{y_i}/n)} sum{y_i*(z_i-sum{z_i}/n)}] [b] = [0]
    // [sum{z_i*(x_i-sum{x_i}/n)} sum{z_i*(y_i-sum{y_i}/n)} sum{z_i*(z_i-sum{z_i}/n)}] [c]   [0]
    int a = 3;
}

TEST(ShapeTest, Simplex) {
    Eigen::Matrix3f vertices;
    vertices.col(0) = Eigen::Vector3f(0, 0, 0);
    vertices.col(1) = Eigen::Vector3f(0, 0, 0.00001);
    vertices.col(2) = Eigen::Vector3f(0, 0, 0.00002);
    EXPECT_EQ((geometry::Simplex<float, 2, 3>::isDegenerate(vertices)), true);
    vertices.col(2) = Eigen::Vector3f(0, 0.00001, 0);
    EXPECT_EQ((geometry::Simplex<float, 2, 3>::isDegenerate(vertices)), false);
}