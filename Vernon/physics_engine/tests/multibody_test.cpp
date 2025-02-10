#include "physics_engine/multibody.h"
#include <gtest/gtest.h>
using namespace Vernon::PhysicsEngine;

TEST(MultiBodyTest, FixedBase) {
    Kinematics::Skeleton skeleton;
    auto world = std::make_shared<Kinematics::Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Kinematics::Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<Kinematics::Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<Kinematics::RevolauteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "world");
    auto joint2 = std::make_shared<Kinematics::RevolauteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    joint2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    joint2->setChildParentLink("link2", "link1");
    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addLink(link2);
    skeleton.addJoint(joint1);
    skeleton.addJoint(joint2);
    skeleton.finalize();
    EXPECT_EQ(skeleton.degreeOfFreedom(), 2);
    EXPECT_EQ(skeleton.configLength(), 2);

    MultiBody multibody(&skeleton);
    Eigen::Vector2d gv_dot(0, 0);
    Eigen::Vector2d gv(0, 0);
    Eigen::Vector2d config(M_PI / 3, M_PI / 6);
    auto ik_result = multibody.inverseKinematics(gv_dot, gv, config);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            std::cout << "from:" << i << " to:" << j << std::endl;
            std::cout << "X=" << ik_result.X[i][j] << std::endl;
        }
    }
}

TEST(MultiBodyTest, FloatingBase) {
    Kinematics::Skeleton skeleton;
    auto body = std::make_shared<Kinematics::Link>("body");
    body->setInertia(Eigen::Matrix3d::Zero());
    body->setMass(10);

    auto link1 = std::make_shared<Kinematics::Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<Kinematics::Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<Kinematics::RevolauteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "body");
    auto joint2 = std::make_shared<Kinematics::RevolauteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    joint2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    joint2->setChildParentLink("link2", "link1");
    skeleton.addLink(body);
    skeleton.addLink(link1);
    skeleton.addLink(link2);
    skeleton.addJoint(joint1);
    skeleton.addJoint(joint2);
    skeleton.finalize();
    EXPECT_EQ(skeleton.degreeOfFreedom(), 8);
    EXPECT_EQ(skeleton.configLength(), 9);

    MultiBody multibody(&skeleton);
    Eigen::VectorXd gv_dot(8);
    gv_dot.setZero();
    Eigen::VectorXd gv(8);
    gv.setZero();
    Eigen::VectorXd config(9);
    config.setZero();
    config(0) = std::cos(PI / 6);
    config(1) = 0.5;
    config(2) = 0;
    config(3) = 0;
    config(7) = M_PI / 3;
    config(8) = M_PI / 6;
    auto ik_result = multibody.inverseKinematics(gv_dot, gv, config);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            std::cout << "from:" << i << " to:" << j << std::endl;
            std::cout << "X=" << ik_result.X[i][j] << std::endl;
        }
    }
}
