#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "physics_engine/kinematics/skeleton.h"
#include "physics_engine/kinematics_result.h"
#include "physics_engine/multibody.h"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

TEST(MultiBodyTest, FixedBase) {
    kinematics::Skeleton skeleton;
    auto world = std::make_shared<kinematics::Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<kinematics::Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<kinematics::Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<kinematics::RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "world");
    auto joint2 = std::make_shared<kinematics::RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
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

// --- setSkeleton and Skeleton* interface tests ---

TEST(MultiBodyTest, SetSkeletonSizesStateVectors) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "world");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addJoint(joint1);
    skeleton.finalize();

    MultiBody mb;
    mb.setSkeleton(&skeleton);

    EXPECT_EQ(mb.configurationState().size(), skeleton.configLength());
    EXPECT_EQ(mb.generalizedVelocity().size(), skeleton.degreeOfFreedom());
    EXPECT_EQ(mb.generalizedAcceleration().size(), skeleton.degreeOfFreedom());
    EXPECT_EQ(mb.generalizedForce().size(), skeleton.degreeOfFreedom());
}

TEST(MultiBodyTest, ConstructorWithSkeletonPtr) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    j1->setChildParentLink("link1", "world");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addJoint(j1);
    skeleton.finalize();

    MultiBody mb(&skeleton);

    EXPECT_EQ(mb.skeleton(), &skeleton);
    EXPECT_EQ(mb.degreeOfFreedom(), skeleton.degreeOfFreedom());
    EXPECT_EQ(mb.configurationState().size(), skeleton.configLength());
}

TEST(MultiBodyTest, NullSkeletonConstructor) {
    MultiBody mb(nullptr);
    EXPECT_EQ(mb.skeleton(), nullptr);
}

TEST(MultiBodyTest, DelegatesUpdateConfigurationToKinematicGraph) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    j1->setChildParentLink("link1", "world");
    auto j2 = std::make_shared<RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    j2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    j2->setChildParentLink("link2", "link1");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addLink(link2);
    skeleton.addJoint(j1);
    skeleton.addJoint(j2);
    skeleton.finalize();

    MultiBody mb(&skeleton);
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd q(2);
    q << M_PI / 4, M_PI / 6;
    mb.updateConfiguration(gv, q);

    EXPECT_TRUE(mb.configurationState().isApprox(q));
    EXPECT_TRUE(mb.generalizedVelocity().isApprox(gv));
}

TEST(MultiBodyTest, DelegatesIntegrationToKinematicGraph) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    j1->setChildParentLink("link1", "world");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addJoint(j1);
    skeleton.finalize();

    MultiBody mb(&skeleton);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd dq(1);
    dq << 0.1;

    auto [next_gv_mb, next_q_mb] = mb.integration(q, gv, dq, 0.01);
    auto [next_gv_kg, next_q_kg] = skeleton.kinematicGraph().integration(q, gv, dq, 0.01);

    EXPECT_TRUE(next_gv_mb.isApprox(next_gv_kg)) << "MultiBody integration should match KinematicGraph integration";
    EXPECT_TRUE(next_q_mb.isApprox(next_q_kg)) << "MultiBody integration should match KinematicGraph integration";
}

TEST(MultiBodyTest, IKResultUsesSharedTypes) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    j1->setChildParentLink("link1", "world");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addJoint(j1);
    skeleton.finalize();

    MultiBody mb(&skeleton);
    Eigen::VectorXd gv_dot = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd q(1);
    q << 0.5;

    IKResult<double> result = mb.inverseKinematics(gv_dot, gv, q);

    int n = skeleton.kinematicGraph().boneCount();
    EXPECT_EQ(static_cast<int>(result.v.size()), n);
    EXPECT_EQ(static_cast<int>(result.X.size()), n);
    EXPECT_EQ(static_cast<int>(result.Jacobi.size()), n);
    EXPECT_EQ(static_cast<int>(result.joint_param.size()), n);
    EXPECT_EQ(result.tau.size(), skeleton.degreeOfFreedom());

    Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < n; ++i) {
        EXPECT_TRUE(result.X[i][i].isApprox(identity)) << "X[" << i << "][" << i << "] should be identity";
    }
}

TEST(MultiBodyTest, ForwardDynamicsReturnsFKResult) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    j1->setChildParentLink("link1", "world");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addJoint(j1);
    skeleton.finalize();

    MultiBody mb(&skeleton);
    Eigen::VectorXd tau = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(1);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(1);

    FKResult<double> fk = mb.forwardKinematics(tau, gv, q);

    int dof = skeleton.degreeOfFreedom();
    EXPECT_EQ(fk.gv_dot.size(), dof);
    EXPECT_EQ(fk.inertia_term.rows(), dof);
    EXPECT_EQ(fk.inertia_term.cols(), dof);
}

TEST(MultiBodyTest, FloatingBase) {
    kinematics::Skeleton skeleton;
    auto body = std::make_shared<kinematics::Link>("body");
    body->setInertia(Eigen::Matrix3d::Zero());
    body->setMass(10);

    auto link1 = std::make_shared<kinematics::Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<kinematics::Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<kinematics::RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "body");
    auto joint2 = std::make_shared<kinematics::RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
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
    config(0) = std::cos(M_PI / 6);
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
