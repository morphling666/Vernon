#include "utils/transform_new.hpp"
#include <gtest/gtest.h>
#include <iostream>
using namespace Vernon::Utils;

class Point : public Transform3f {
public:
    Point(Eigen::Vector3f pos) : position(std::move(pos)) {}
    Eigen::Vector3f getPosition() const {
        Eigen::Vector4f pos4{Eigen::Vector4f::Ones()};
        pos4.segment<3>(0) = position;
        return (getWorldTransform() * Transform3f(rest_frame).getWorldTransform().inverse() * pos4).head<3>();
    }

protected:
    void alignToRestFrame() override { position = rest_frame.worldOrigin(); }

private:
    Eigen::Vector3f position;
};

class Object : public Transform3f {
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
TEST(TransformNewTest, TransformObj) {
    Point point1(Eigen::Vector3f(1, 1, 1));
    point1.setRelativeFrame(Eigen::Vector3f(0, 1, 0),
                            Eigen::AngleAxisf(M_PI / 6, Eigen::Vector3f(0, 0, 1)).toRotationMatrix(),
                            Eigen::Vector3f(2, 4, 8));

    Point point2(Eigen::Vector3f(1, 3, 2));
    point2.setRelativeFrame(Eigen::Vector3f(0, 1, 0), Eigen::AngleAxisf(0, Eigen::Vector3f(0, 0, 1)).toRotationMatrix(),
                            Eigen::Vector3f(1, 1, 1));

    point2.setTransformParent(&point1, TransformUpdateRule::KeepRelativeTransform);
    // [2, 5, 3].cwiseProduct(2, 4, 8) = [4, 20, 24]
    // [0.866025   -0.5   0] [  4 ]   [-6.5359]
    // [   0.5   0.866025 0] [ 20 ] = [20.3205]
    // [    0        0    1] [ 24 ]    [24]
    Eigen::Matrix4f worldTransform = point2.getWorldTransform();
    Eigen::Vector4f method1 = (worldTransform * Eigen::Vector4f(2, 4, 3, 1));
    Eigen::Vector3f method2 = point2.mapFromLocalToWorldPosition(Eigen::Vector3f(2, 4, 3));

    std::cout << "points1 origin=" << point1.frame().worldOrigin() << std::endl;
    std::cout << "points1 local origin=" << point1.frame().relativeOrigin() << std::endl;
    std::cout << "points1 axis=" << point1.frame().worldAxis() << std::endl;
    std::cout << "points1 local axis=" << point1.frame().relativeAxis() << std::endl;

    std::cout << "points2 origin=" << point2.frame().worldOrigin() << std::endl;
    std::cout << "points2 local origin=" << point2.frame().relativeOrigin() << std::endl;
    std::cout << "points2 axis=" << point2.frame().worldAxis() << std::endl;
    std::cout << "points2 local axis=" << point2.frame().relativeAxis() << std::endl;

    std::cout << "method1=" << method1.head<3>() << std::endl;
    std::cout << "method2=" << method2 << std::endl;

    std::cout << "local method1=" << (worldTransform.inverse() * method1).head<3>() << std::endl;
    std::cout << "local method2=" << point2.mapFromWorldToLocalPosition(method2) << std::endl;
}

void setConfiguration(Object &joint, const Eigen::VectorXf &q) {
    Transform rest(joint.restFrame());
    rest.rotate(q(0), Eigen::Vector3f(0, -1, 0));
    joint.setRelativeFrame(rest.frame().relativeOrigin(), rest.frame().relativeAxis());
}

TEST(TransformNewTest, JointLinkTransform) {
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

    std::cout << "joint world origin=" << joint.frame().worldOrigin() << std::endl;
    std::cout << "joint relative origin=" << joint.frame().relativeOrigin() << std::endl;
    std::cout << "joint world axis=" << joint.frame().worldAxis() << std::endl;
    std::cout << "joint relative axis=" << joint.frame().relativeAxis() << std::endl;

    std::cout << "link world origin=" << link.frame().worldOrigin() << std::endl;
    std::cout << "link relative origin=" << link.frame().relativeOrigin() << std::endl;
    std::cout << "link world axis=" << link.frame().worldAxis() << std::endl;
    std::cout << "link relative axis=" << link.frame().relativeAxis() << std::endl;

    std::cout << "p1 world origin=" << p1.frame().worldOrigin() << std::endl;
    std::cout << "p1 relative origin=" << p1.frame().relativeOrigin() << std::endl;
    std::cout << "p1 world axis=" << p1.frame().worldAxis() << std::endl;
    std::cout << "p1 relative axis=" << p1.frame().relativeAxis() << std::endl;

    std::cout << "p2 world origin=" << p2.frame().worldOrigin() << std::endl;
    std::cout << "p2 relative origin=" << p2.frame().relativeOrigin() << std::endl;
    std::cout << "p2 world axis=" << p2.frame().worldAxis() << std::endl;
    std::cout << "p2 relative axis=" << p2.frame().relativeAxis() << std::endl;

    joint.setRestFrame(joint.frame());
    link.setRestFrame(link.frame());
    p1.setRestFrame(p1.frame(), true);
    p2.setRestFrame(p2.frame(), true);

    Eigen::VectorXf q(1);
    q(0) = radians(30.f);
    setConfiguration(joint, q);
    std::cout << "transform 1================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
    q(0) = radians(60.f);
    setConfiguration(joint, q);
    std::cout << "transform 2================" << std::endl;
    std::cout << "point1 pos=" << p1.getPosition() << std::endl;
    std::cout << "point2 pos=" << p2.getPosition() << std::endl;
}