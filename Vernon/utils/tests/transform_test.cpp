#include "utils/transform.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace vernon;

TEST(TransformTest, TransformUtils) {
    Eigen::Matrix4f trans(Eigen::Matrix4f::Identity());
    trans = utils::rotate<float>(trans, utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    trans = utils::translate<float, 3>(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = utils::scale<float, 3>(trans, Eigen::Vector3f(1.0, 2.0, 1.5));
    trans = utils::perspective(utils::radians(45.f), 1.0f, 0.1f, 1000.0f);
    trans = utils::ortho(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans = utils::frustum(-10.0f, 20.0f, -20.0f, 20.0f, 0.1f, 1000.0f);
    trans =
        utils::lookAt(Eigen::Vector3f(1.0, 2.0, 1.0), Eigen::Vector3f(0.5, 0.5, -1.5), Eigen::Vector3f(0.0, 1.0, 0.0));
    // std::cout << trans.getRotation() << std::endl;
    Eigen::Vector4f res(2.0, 4.5, 11.5, 1.0);
    std::cout << trans << std::endl;
    std::cout << "==================" << std::endl;

    Eigen::Matrix4f test_trans =
        utils::translate<float, 3>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_rot =
        utils::rotate<float>(Eigen::Matrix4f::Identity(), utils::radians(45.f), Eigen::Vector3f(1.0, 1.0, 1.0));
    Eigen::Matrix4f test_sc = utils::scale<float, 3>(Eigen::Matrix4f::Identity(), Eigen::Vector3f(1.0, 2.0, 1.5));
    Eigen::Matrix4f test_transform = test_trans * test_rot * test_sc;
    auto [t, r, s] = utils::decomposeTransform<float, 3>(test_transform);
    Eigen::Matrix3f rot3 = test_rot.block<3, 3>(0, 0);
    EXPECT_EQ(t, Eigen::Vector3f(1.0, 2.0, 1.5));
    EXPECT_EQ(r, rot3);
    EXPECT_EQ(s, Eigen::Vector3f(1.0, 2.0, 1.5));
    utils::polarDecompose<float, 3>(test_transform.block(0, 0, 3, 3));
}

TEST(TransformTest, Transform2D) {
    utils::Transform2f parent;
    utils::Transform2f child;
    child.setRelativeFrame(Eigen::Vector2f(1, 1), Eigen::Matrix2f::Identity());
    child.setTransformParent(&parent);

    parent.translate(Eigen::Vector2f(2, 1));
    for (int i = 0; i < 2; ++i) {
        EXPECT_FLOAT_EQ(child.relativeOrigin()(i), Eigen::Vector2f(1, 1)(i));
        EXPECT_FLOAT_EQ(child.worldOrigin()(i), Eigen::Vector2f(3, 2)(i));

        EXPECT_FLOAT_EQ(parent.relativeOrigin()(i), Eigen::Vector2f(2, 1)(i));
        EXPECT_FLOAT_EQ(parent.worldOrigin()(i), Eigen::Vector2f(2, 1)(i));
    }
}

class Point : public utils::Transform3f {
public:
    Point(Eigen::Vector3f pos) : position(std::move(pos)) {}
    Eigen::Vector3f getPosition() const {
        Eigen::Vector4f pos4{Eigen::Vector4f::Ones()};
        pos4.segment<3>(0) = position;
        return (getWorldTransform() * utils::Transform3f(rest_frame_).getWorldTransform().inverse() * pos4).head<3>();
    }

protected:
    void chasingFrame(const utils::Frame3f &from_frame, const utils::Frame3f &to_frame) override {
        position = to_frame.worldOrigin();
    }

private:
    Eigen::Vector3f position;
};

class Object : public utils::Transform3f {
public:
    Object() = default;
    template <typename... Args> Point *append(Args &&...args) {
        auto &p = points.emplace_back(std::make_unique<Point>(std::forward<Args>(args)...));
        p->setTransformParent(this);
        return p.get();
    }

private:
    std::vector<std::unique_ptr<Point>> points;
};
// world origin: (0, 0, 0)
// points1 origin: (0, 1, 0)
// points2 origin: (0, 2, 0)
TEST(TransformTest, TransformTreeUpdate) {
    Point point1(Eigen::Vector3f(1, 1, 1));
    point1.setRelativeFrame(Eigen::Vector3f(0, 1, 0),
                            Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f(0, 0, 1)).toRotationMatrix());
    point1.setLocalScale(Eigen::Vector3f(2, 4, 8));

    Point point2(Eigen::Vector3f(1, 3, 2));
    point2.setRelativeFrame(Eigen::Vector3f(0, 1, 0),
                            Eigen::AngleAxisf(0, Eigen::Vector3f(0, 0, 1)).toRotationMatrix());

    point2.setTransformParent(&point1, utils::FrameUpdateRule::KeepRelativeFrame);
    // [2, 5, 3].cwiseProduct(2, 4, 8) = [4, 20, 24]
    // [0.866025   -0.5   0] [  4 ]   [-6.5359]
    // [   0.5   0.866025 0] [ 20 ] = [20.3205]
    // [    0        0    1] [ 24 ]    [24]
    Eigen::Matrix4f worldTransform = point2.getWorldTransform();
    Eigen::Vector4f method1 = (worldTransform * Eigen::Vector4f(2, 4, 3, 1));
    Eigen::Vector3f method2 = point2.mapFromLocalToWorldPosition(Eigen::Vector3f(2, 4, 3));

    std::cout << "points1 origin=" << point1.worldOrigin() << std::endl;
    std::cout << "points1 local origin=" << point1.relativeOrigin() << std::endl;
    std::cout << "points1 axis=" << point1.worldAxis() << std::endl;
    std::cout << "points1 local axis=" << point1.relativeAxis() << std::endl;

    std::cout << "points2 origin=" << point2.worldOrigin() << std::endl;
    std::cout << "points2 local origin=" << point2.relativeOrigin() << std::endl;
    std::cout << "points2 axis=" << point2.worldAxis() << std::endl;
    std::cout << "points2 local axis=" << point2.relativeAxis() << std::endl;

    std::cout << "method1=" << method1.head<3>() << std::endl;
    std::cout << "method2=" << method2 << std::endl;

    std::cout << "local method1=" << (worldTransform.inverse() * method1).head<3>() << std::endl;
    std::cout << "local method2=" << point2.mapFromWorldToLocalPosition(method2) << std::endl;
}

void setConfiguration(Object &joint, const Eigen::VectorXf &q) {
    utils::Frame3f rest_frame = joint.restFrame();
    rest_frame.rotate(q(0), Eigen::Vector3f(0, -1, 0));
    joint.setRelativeFrame(rest_frame.worldOrigin(), rest_frame.worldAxis());
}

TEST(TransformTest, JointLinkTransform) {
    // init transform
    Object joint;
    joint.setRelativeFrame(Eigen::Vector3f(0, 0, 0));
    Object link;
    link.setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    Point &p1 = *link.append(Eigen::Vector3f(2, 4, 3));
    Point &p2 = *link.append(Eigen::Vector3f(3, 2, 4));

    p1.setRelativeFrame(Eigen::Vector3f(0, 0, -0.75));
    p2.setRelativeFrame(Eigen::Vector3f(0, 0, -1.25));

    p1.setTransformParent(&joint);

    p2.setTransformParent(&joint);

    link.setTransformParent(&joint);

    std::cout << "joint world origin=" << joint.worldOrigin() << std::endl;
    std::cout << "joint relative origin=" << joint.relativeOrigin() << std::endl;
    std::cout << "joint world axis=" << joint.worldAxis() << std::endl;
    std::cout << "joint relative axis=" << joint.relativeAxis() << std::endl;

    std::cout << "link world origin=" << link.worldOrigin() << std::endl;
    std::cout << "link relative origin=" << link.relativeOrigin() << std::endl;
    std::cout << "link world axis=" << link.worldAxis() << std::endl;
    std::cout << "link relative axis=" << link.relativeAxis() << std::endl;

    std::cout << "p1 world origin=" << p1.worldOrigin() << std::endl;
    std::cout << "p1 relative origin=" << p1.relativeOrigin() << std::endl;
    std::cout << "p1 world axis=" << p1.worldAxis() << std::endl;
    std::cout << "p1 relative axis=" << p1.relativeAxis() << std::endl;

    std::cout << "p2 world origin=" << p2.worldOrigin() << std::endl;
    std::cout << "p2 relative origin=" << p2.relativeOrigin() << std::endl;
    std::cout << "p2 world axis=" << p2.worldAxis() << std::endl;
    std::cout << "p2 relative axis=" << p2.relativeAxis() << std::endl;

    joint.setRestFrame(joint.frame());
    link.setRestFrame(link.frame());
    p1.setRestFrame(p1.frame(), true);
    p2.setRestFrame(p2.frame(), true);

    Eigen::VectorXf q(1);
    q(0) = utils::radians(30.f);
    setConfiguration(joint, q);
    std::cout << "transform 1================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
    q(0) = utils::radians(60.f);
    setConfiguration(joint, q);
    std::cout << "transform 2================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
}

TEST(TransformTest, QuaternionToRpy) {
    // 示例四元数（假设已归一化）
    Eigen::Quaterniond quaternion(0.983, 0.034, 0.096, 0.146); // w, x, y, z

    // 计算欧拉角
    Eigen::Vector3d euler_angles = utils::getEulerFromQuaternion(quaternion);
    Eigen::Matrix3d gap = quaternion.toRotationMatrix() -
                          utils::getRotationFromEuler<double>(euler_angles[0], euler_angles[1], euler_angles[2]);
    EXPECT_TRUE(gap.norm() < 1e-3);
}

TEST(TransformTest, Orthonormalize) {
    // 示例四元数（假设已归一化）
    Eigen::Quaterniond quaternion(0.983, 0.034, 0.096, 0.146); // w, x, y, z

    Eigen::Matrix3d rot = quaternion.toRotationMatrix();
    Eigen::Matrix3d rot1 = utils::GramSchmidtProcess<double, 3>(rot);
    Eigen::Matrix3d rot2 = utils::Reorthonormalize<double, 3>(rot);

    EXPECT_TRUE((rot1 - rot).norm() < 1e-3);
    EXPECT_TRUE((rot2 - rot).norm() < 1e-3);
}
