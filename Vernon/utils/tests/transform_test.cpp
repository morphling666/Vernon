#include "utils/transform.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon;

TEST(TransformTest, TransformUtils) {
    Eigen::Matrix4f trans(Eigen::Matrix4f::Identity());
    trans = Utils::rotate(trans, Utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    trans = Utils::translate(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = Utils::scale(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = Utils::perspective(Utils::radians(45.f), 1.0f, 0.1f, 1000.0f);
    trans = Utils::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans = Utils::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans =
        Utils::lookAt(Eigen::Vector3f(1.0, 2.0, 1.0), Eigen::Vector3f(0.5, 0.5, -1.5), Eigen::Vector3f(0.0, 1.0, 0.0));
    // std::cout << trans.getRotation() << std::endl;
    Eigen::Vector4f res(2.0, 4.5, 11.5, 1.0);
    std::cout << trans << std::endl;
    std::cout << "==================" << std::endl;

    Eigen::Matrix4f test_trans = Utils::translate<float>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_rot =
        Utils::rotate<float>(Eigen::Matrix4f::Identity(), Utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    Eigen::Matrix4f test_sc = Utils::scale<float>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_transform = test_trans * test_rot * test_sc;
    std::cout << "test rotation=" << test_rot << std::endl;
    std::cout << "after transform=" << test_trans * test_rot << std::endl;
    std::cout << "after scale=" << test_transform << std::endl;
    Eigen::Vector3f translate_vec(test_transform(0, 3), test_transform(1, 3), test_transform(2, 3));

    Eigen::Vector3f scale_vec;
    Eigen::Matrix4f rotation = Eigen::Matrix4f::Identity();
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = test_transform(i, j);
        }
    }
    std::cout << "inter rotation=" << rotation << std::endl;
    for (int i = 0; i < 3; ++i) {
        scale_vec(i) = std::sqrt(rotation(0, i) * rotation(0, i) + rotation(1, i) * rotation(1, i) +
                                 rotation(2, i) * rotation(2, i));
    }
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            rotation(i, j) = rotation(i, j) / scale_vec(j);
        }
    }
    std::cout << "translate=" << translate_vec << std::endl;
    std::cout << "rotation=" << rotation << std::endl;
    std::cout << "scale=" << scale_vec << std::endl;
}

TEST(TransformTest, Transform2D) {
    Utils::Transform2f parent;
    Utils::Transform2f child;
    parent.addChild(&child);
    child.frame().setLocalCoordinate(Eigen::Vector2f(1, 1), Eigen::Matrix2f::Identity());
    parent.updateFrameFromLocal();
    parent.translate(Eigen::Vector2f(2, 1));
    for (int i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(child.frame().localOrigin()(i), Eigen::Vector2f(1, 1)(i));
        EXPECT_FLOAT_EQ(child.frame().origin()(i), Eigen::Vector2f(3, 2)(i));

        EXPECT_FLOAT_EQ(parent.frame().localOrigin()(i), Eigen::Vector2f(2, 1)(i));
        EXPECT_FLOAT_EQ(parent.frame().origin()(i), Eigen::Vector2f(2, 1)(i));
    }
}
