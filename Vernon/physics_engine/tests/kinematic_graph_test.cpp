#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/kinematic_graph.h"
#include "physics_engine/kinematics/link.h"
#include "physics_engine/kinematics/skeleton.h"
#include "physics_engine/kinematics_result.h"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

namespace {

std::shared_ptr<Skeleton> makeFixedBaseTwoRevolute() {
    auto sk = std::make_shared<Skeleton>();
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

    sk->addLink(world);
    sk->addLink(link1);
    sk->addLink(link2);
    sk->addJoint(j1);
    sk->addJoint(j2);
    sk->finalize();
    return sk;
}

std::shared_ptr<Skeleton> makeChainWithFixedJoint() {
    auto sk = std::make_shared<Skeleton>();
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(1);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto j1 = std::make_shared<FixedJoint>("fixed_joint");
    j1->setChildParentLink("link1", "world");

    sk->addLink(world);
    sk->addLink(link1);
    sk->addJoint(j1);
    sk->finalize();
    return sk;
}

std::shared_ptr<Skeleton> makeSphericalChain() {
    auto sk = std::make_shared<Skeleton>();
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -0.5f));

    auto j1 = std::make_shared<SphericalJoint>("ball");
    j1->setChildParentLink("link1", "world");

    sk->addLink(world);
    sk->addLink(link1);
    sk->addJoint(j1);
    sk->finalize();
    return sk;
}

// Shared parent so finalize() + setTransformParent pointers stay valid for the whole test process.
vernon::Object g_floating_chain_anchor("floating_chain_anchor");

std::shared_ptr<Skeleton> makeFloatingBaseTwoRevolute() {
    auto sk = std::make_shared<Skeleton>();
    auto body = std::make_shared<Link>("body");
    body->setInertia(Eigen::Matrix3d::Zero());
    body->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto link2 = std::make_shared<Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));

    auto joint1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "body");
    auto joint2 = std::make_shared<RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    joint2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    joint2->setChildParentLink("link2", "link1");

    sk->addLink(body);
    sk->addLink(link1);
    sk->addLink(link2);
    sk->addJoint(joint1);
    sk->addJoint(joint2);
    sk->finalize();

    // Same pattern as robotics::Robot::build: world link and base joint are siblings under one Object.
    sk->getLinkById(0)->setTransformParent(&g_floating_chain_anchor);
    sk->getJointById(1)->setTransformParent(&g_floating_chain_anchor);
    return sk;
}

} // namespace

// --- Topology queries after finalize ---

TEST(KinematicGraphTest, FixedBaseTopology) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    EXPECT_EQ(kg.degreeOfFreedom(), 2);
    EXPECT_EQ(kg.configLength(), 2);
    EXPECT_EQ(kg.boneCount(), 3);
    EXPECT_EQ(kg.jointCount(), 2);
}

TEST(KinematicGraphTest, BoneOriginsAreTheLinksInTheirJointFrames) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    EXPECT_EQ(kg.boneOrigin(0), Eigen::Vector3d::Zero());
    for (int i = 1; i < kg.boneCount(); ++i) {
        EXPECT_EQ(kg.boneOrigin(i), Eigen::Vector3d(0.0, 0.0, -1.0)) << kg.boneName(i);
    }
}

TEST(KinematicGraphTest, LocalPosesComposeIntoTheForwardKinematicsFrames) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();
    Eigen::VectorXd q(2);
    q << 0.7, -0.4;

    const auto fk = kg.forwardKinematics(q, Eigen::VectorXd::Zero(kg.degreeOfFreedom()));
    const std::vector<JointPose> poses = kg.localPoses(q);
    std::vector<JointPose> world(kg.boneCount());
    for (int i = 1; i < kg.boneCount(); ++i) {
        const int parent = kg.parentBone(i);
        world[i] = parent > 0 ? world[parent] * poses[i] : poses[i];
        // X[0][i] maps base motion into body i: its rotation block is the body's world rotation transposed, and its
        // lower block is -E * skew(r) for the body's world origin r.
        const Eigen::Matrix3d E = fk.X[0][i].block<3, 3>(0, 0);
        const Eigen::Matrix3d skew_r = -E.transpose() * fk.X[0][i].block<3, 3>(3, 0);
        EXPECT_TRUE(world[i].linear().isApprox(E.transpose(), 1e-12)) << kg.jointName(i);
        EXPECT_TRUE(world[i].translation().isApprox(Eigen::Vector3d(skew_r(2, 1), skew_r(0, 2), skew_r(1, 0)), 1e-12))
            << kg.jointName(i) << ": " << world[i].translation().transpose();
    }
    EXPECT_FALSE(world[2].translation().isApprox(poses[2].translation(), 1e-3)) << "the second joint must move";
}

TEST(KinematicGraphTest, JointParamNonNullAfterFinalize) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    for (int j = 1; j <= kg.jointCount(); ++j) {
        EXPECT_NE(kg.getJointParamById(j), nullptr) << "joint " << j << " param should be non-null";
    }
}

TEST(KinematicGraphTest, DofEqualsJointDofSum) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    int dof_sum = 0;
    for (int j = 1; j <= kg.jointCount(); ++j) {
        dof_sum += kg.getJointParamById(j)->dof();
    }
    EXPECT_EQ(kg.degreeOfFreedom(), dof_sum);
}

TEST(KinematicGraphTest, ConfigLengthEqualsJointConfigLengthSum) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    int config_sum = 0;
    for (int j = 1; j <= kg.jointCount(); ++j) {
        config_sum += kg.getJointParamById(j)->configLength();
    }
    EXPECT_EQ(kg.configLength(), config_sum);
}

TEST(KinematicGraphTest, ParentChildRelationship) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    for (int j = 1; j <= kg.jointCount(); ++j) {
        int pred = kg.predBoneOfJoint(j);
        int succ = kg.succBoneOfJoint(j);
        EXPECT_EQ(kg.parentBone(succ), pred) << "parent of successor bone should be predecessor bone for joint " << j;
    }
}

TEST(KinematicGraphTest, StateOffsetMonotonicallyIncreasing) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();

    int prev_config = -1;
    int prev_dof = -1;
    for (int j = 1; j <= kg.jointCount(); ++j) {
        auto [config_off, dof_off] = kg.stateOffset(j);
        EXPECT_GT(config_off, prev_config) << "config offset should increase for joint " << j;
        EXPECT_GT(dof_off, prev_dof) << "dof offset should increase for joint " << j;
        prev_config = config_off;
        prev_dof = dof_off;
    }
}

// --- Fixed joint topology ---

TEST(KinematicGraphTest, FixedJointZeroDof) {
    auto sk = makeChainWithFixedJoint();
    const auto &kg = sk->kinematicGraph();

    EXPECT_EQ(kg.degreeOfFreedom(), 0);
    EXPECT_EQ(kg.configLength(), 0);
    EXPECT_EQ(kg.boneCount(), 2);
    EXPECT_EQ(kg.jointCount(), 1);

    auto *jp = kg.getJointParamById(1);
    ASSERT_NE(jp, nullptr);
    EXPECT_EQ(jp->type(), JointParamType::Fixed);
    EXPECT_EQ(jp->dof(), 0);
}

// --- Spherical joint topology ---

TEST(KinematicGraphTest, SphericalJointDofAndConfigLength) {
    auto sk = makeSphericalChain();
    const auto &kg = sk->kinematicGraph();

    EXPECT_EQ(kg.degreeOfFreedom(), 3);
    EXPECT_EQ(kg.configLength(), 4);
}

// --- Forward kinematics invariants ---

TEST(KinematicGraphTest, FKResultIdentityDiagonal) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto fk = kg.forwardKinematics(q, gv);

    Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < kg.boneCount(); ++i) {
        EXPECT_TRUE(fk.X[i][i].isApprox(identity)) << "X[" << i << "][" << i << "] should be identity after FK";
    }
}

TEST(KinematicGraphTest, FKResultBaseVelocityZero) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto fk = kg.forwardKinematics(q, gv);
    EXPECT_TRUE(fk.v[0].isZero()) << "v[0] (base bone) should be zero";
}

TEST(KinematicGraphTest, FKResultSizingConsistency) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto fk = kg.forwardKinematics(q, gv);

    int n = kg.boneCount();
    int dof = kg.degreeOfFreedom();

    EXPECT_EQ(static_cast<int>(fk.v.size()), n);
    EXPECT_EQ(static_cast<int>(fk.X.size()), n);
    EXPECT_EQ(static_cast<int>(fk.Jacobi.size()), n);
    EXPECT_EQ(static_cast<int>(fk.joint_param.size()), n);
    EXPECT_EQ(fk.tau.size(), dof);
}

TEST(KinematicGraphTest, FKResultTauZeroForKinematicsOnly) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q(2);
    q << M_PI / 4, -M_PI / 6;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);

    auto fk = kg.forwardKinematics(q, gv);
    EXPECT_TRUE(fk.tau.isZero()) << "tau should be zero for FK-only (no dynamics)";
}

// --- calcJointParam returns correct type ---

TEST(KinematicGraphTest, CalcJointParamRevoluteMotionSubspace) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto jp = kg.calcJointKinematics<double>(1, q, gv);
    EXPECT_EQ(jp.S.rows(), 6);
    EXPECT_EQ(jp.S.cols(), 1);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
}

TEST(KinematicGraphTest, CalcJointParamFixedMotionSubspace) {
    auto sk = makeChainWithFixedJoint();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto jp = kg.calcJointKinematics<double>(1, q, gv);
    EXPECT_EQ(jp.S.cols(), 0);
    EXPECT_EQ(jp.S_comp.cols(), 6);
    EXPECT_TRUE(jp.vJ.isZero()) << "vJ should be zero for fixed joint";
}

TEST(KinematicGraphTest, CalcJointParamSphericalMotionSubspace) {
    auto sk = makeSphericalChain();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    q(0) = 1.0; // unit quaternion w component
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto jp = kg.calcJointKinematics<double>(1, q, gv);
    EXPECT_EQ(jp.S.rows(), 6);
    EXPECT_EQ(jp.S.cols(), 3);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
}

// --- Integration ---

TEST(KinematicGraphTest, IntegrationPreservesVectorSizes) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q = Eigen::VectorXd::Zero(kg.configLength());
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(kg.degreeOfFreedom());
    dq << 0.1, -0.05;

    auto [next_gv, next_q] = kg.integration(q, gv, dq, 0.01);
    EXPECT_EQ(next_gv.size(), kg.degreeOfFreedom());
    EXPECT_EQ(next_q.size(), kg.configLength());
}

TEST(KinematicGraphTest, FloatingBasePoseMovesBody) {
    auto sk = makeFloatingBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();
    ASSERT_EQ(kg.degreeOfFreedom(), 8);
    ASSERT_EQ(kg.configLength(), 9);

    Eigen::VectorXd q0 = kg.restConfiguration();
    sk->pose(q0);
    Eigen::Vector3f p0 = sk->getLinkByName("body")->frame().worldOrigin();

    Eigen::VectorXd q1 = q0;
    q1(4) = 0.5;
    q1(5) = -0.25;
    q1(6) = 1.0;
    sk->pose(q1);
    Eigen::Vector3f p1 = sk->getLinkByName("body")->frame().worldOrigin();

    EXPECT_GT((p1 - p0).norm(), 1e-3f) << "floating-base translation in q should move body link in world frame";
}

TEST(KinematicGraphTest, IntegrationZeroDqNoChange) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    Eigen::VectorXd q(2);
    q << 0.3, -0.2;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd dq = Eigen::VectorXd::Zero(2);

    auto [next_gv, next_q] = kg.integration(q, gv, dq, 0.01);
    EXPECT_TRUE(next_gv.isZero()) << "gv should stay zero with zero dq";
    EXPECT_TRUE(next_q.isApprox(q, 1e-12)) << "q should not change with zero gv and dq";
}

// --- FK with non-zero configuration produces different transforms ---

TEST(KinematicGraphTest, FKNonZeroConfigProducesDifferentTransforms) {
    auto sk = makeFixedBaseTwoRevolute();
    auto &kg = sk->kinematicGraph();

    int n = kg.boneCount();
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(kg.degreeOfFreedom());

    auto fk_zero = kg.forwardKinematics(Eigen::VectorXd::Zero(kg.configLength()), gv);

    Eigen::VectorXd q_nonzero(2);
    q_nonzero << M_PI / 4, M_PI / 6;
    auto fk_rot = kg.forwardKinematics(q_nonzero, gv);

    bool any_different = false;
    for (int i = 1; i < n; ++i) {
        if (!fk_zero.X[0][i].isApprox(fk_rot.X[0][i], 1e-10)) {
            any_different = true;
            break;
        }
    }
    EXPECT_TRUE(any_different) << "Non-zero config should produce different transforms";
}
