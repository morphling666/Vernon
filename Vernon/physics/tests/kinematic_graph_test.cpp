#include "physics/kinematics/kinematic_graph.h"
#include "physics/kinematics/link_tree.h"
#include "physics/kinematics_result.h"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

namespace {

BodyInertia unitLink(const Eigen::Vector3d &center) { return {1.0, Eigen::Matrix3d::Identity(), center}; }

JointPose translation(const Eigen::Vector3d &offset) { return JointPose::from({}, offset).expect("finite"); }

std::shared_ptr<LinkTree> makeFixedBaseTwoRevolute() {
    auto sk = std::make_shared<LinkTree>();
    sk->addLink("link1", unitLink({0, 0, -1}));
    sk->addLink("link2", unitLink({0, 0, -1}));
    sk->addJoint("joint1", "world", "link1", RevoluteJointParam(Eigen::Vector3f(0, 1, 0)));
    sk->addJoint("joint2", "link1", "link2", RevoluteJointParam(Eigen::Vector3f(1, 0, 0)), translation({0, 0, -1}));
    sk->finalize().unwrap();
    return sk;
}

std::shared_ptr<LinkTree> makeChainWithFixedJoint() {
    auto sk = std::make_shared<LinkTree>();
    sk->addLink("link1", unitLink({0, 0, -1}));
    sk->addJoint("fixed_joint", "world", "link1", FixedJointParam{});
    sk->finalize().unwrap();
    return sk;
}

std::shared_ptr<LinkTree> makeSphericalChain() {
    auto sk = std::make_shared<LinkTree>();
    sk->addLink("link1", unitLink({0, 0, -0.5}));
    sk->addJoint("ball", "world", "link1", SphericalJointParam{});
    sk->finalize().unwrap();
    return sk;
}

std::shared_ptr<LinkTree> makeFloatingBaseTwoRevolute() {
    auto sk = std::make_shared<LinkTree>();
    sk->addLink("body", BodyInertia{10.0, Eigen::Matrix3d::Identity()});
    sk->addLink("link1", unitLink({0, 0, -1}));
    sk->addLink("link2", unitLink({0, 0, -1}));
    sk->addJoint("joint1", "body", "link1", RevoluteJointParam(Eigen::Vector3f(0, 1, 0)));
    sk->addJoint("joint2", "link1", "link2", RevoluteJointParam(Eigen::Vector3f(1, 0, 0)), translation({0, 0, -1}));
    sk->finalize().unwrap();
    return sk;
}

JointParam hinge() { return RevoluteJointParam(Eigen::Vector3f(0, 0, 1)); }

bool failsWith(KinematicGraph &graph, const std::string &part) {
    auto finalized = graph.finalize();
    return finalized.is_err() && finalized.unwrap_err().find(part) != std::string::npos;
}

} // namespace

// --- Numbering ---

TEST(KinematicGraphTest, BonesAreNumberedDepthFirstThroughTheJointsInTheOrderTheyWereAdded) {
    KinematicGraph graph;
    for (const char *bone : {"base", "leg", "foot", "arm", "hand"}) {
        graph.addBone(bone);
    }
    graph.addJoint("arm_joint", "base", "arm", hinge());
    graph.addJoint("foot_joint", "leg", "foot", hinge());
    graph.addJoint("leg_joint", "base", "leg", hinge());
    graph.addJoint("hand_joint", "arm", "hand", hinge());
    graph.addJoint("loop_joint", "hand", "foot", hinge());
    ASSERT_TRUE(graph.finalize().is_ok());
    ASSERT_TRUE(graph.validate().is_ok());

    // The base's joints in the order added: arm's subtree, then leg's; a parent precedes its children.
    const std::vector<std::string> bones{"base", "arm", "hand", "leg", "foot"};
    const std::vector<int> parents{-1, 0, 1, 0, 3};
    ASSERT_EQ(graph.boneCount(), 5);
    for (int id = 0; id < graph.boneCount(); ++id) {
        EXPECT_EQ(graph.boneName(id), bones[id]);
        EXPECT_EQ(graph.parentBone(id), parents[id]) << bones[id];
    }
    EXPECT_EQ(graph.childBones(0), (std::vector<int>{1, 3}));
    for (int id = 1; id < graph.boneCount(); ++id) {
        EXPECT_EQ(graph.succBoneOfJoint(id), id) << "a tree joint shares its bone's id";
    }
    EXPECT_EQ(graph.jointName(1), "arm_joint");
    EXPECT_EQ(graph.jointName(3), "leg_joint");
    EXPECT_EQ(graph.jointName(4), "foot_joint");

    // The second joint into the foot closes a loop, so it is a chord, numbered after every tree joint.
    ASSERT_EQ(graph.jointCount(), 5);
    EXPECT_EQ(graph.getJointId("loop_joint"), 5);
    EXPECT_EQ(graph.predBoneOfJoint(5), 2);
    EXPECT_EQ(graph.succBoneOfJoint(5), 4);
    EXPECT_EQ(graph.degreeOfFreedom(), 4) << "a chord adds no coordinates";
}

TEST(KinematicGraphTest, FinalizeRejectsAGraphItCannotNumber) {
    KinematicGraph empty;
    EXPECT_TRUE(failsWith(empty, "needs a base bone"));

    KinematicGraph bones;
    bones.addBone("base");
    bones.addBone("base");
    EXPECT_TRUE(failsWith(bones, "two bones are named 'base'"));

    KinematicGraph joints;
    joints.addBone("base");
    joints.addBone("a");
    joints.addBone("b");
    joints.addJoint("joint", "base", "a", hinge());
    joints.addJoint("joint", "a", "b", hinge());
    EXPECT_TRUE(failsWith(joints, "two joints are named 'joint'"));

    KinematicGraph unknown;
    unknown.addBone("base");
    unknown.addJoint("joint", "base", "missing", hinge());
    EXPECT_TRUE(failsWith(unknown, "joint 'joint' names a bone the graph lacks"));

    KinematicGraph base;
    base.addBone("base");
    base.addBone("a");
    base.addJoint("joint", "a", "base", hinge());
    EXPECT_TRUE(failsWith(base, "moves the base bone 'base'"));

    KinematicGraph detached;
    detached.addBone("base");
    detached.addBone("a");
    detached.addBone("b");
    detached.addJoint("joint", "a", "b", hinge());
    EXPECT_TRUE(failsWith(detached, "bone 'a' is not joined to the base bone 'base'"));
}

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

TEST(KinematicGraphTest, BasePosesAreTheForwardKinematicsFrames) {
    auto sk = makeFixedBaseTwoRevolute();
    const auto &kg = sk->kinematicGraph();
    Eigen::VectorXd q(2);
    q << 0.7, -0.4;

    const auto fk = kg.forwardKinematics(q, Eigen::VectorXd::Zero(kg.degreeOfFreedom()));
    const std::vector<JointPose> poses = kg.localPoses(q);
    const std::vector<JointPose> world = kg.basePoses(q);
    for (int i = 1; i < kg.boneCount(); ++i) {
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
    q << EIGEN_PI / 4, -EIGEN_PI / 6;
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

    const int body = kg.succBoneOfJoint(kg.getJointId("world_base_joint_0"));
    ASSERT_EQ(kg.boneName(body), "body");
    Eigen::VectorXd q = kg.restConfiguration();
    EXPECT_TRUE(kg.basePoses(q)[body].translation().isZero());

    q.segment<3>(4) << 0.5, -0.25, 1.0;
    EXPECT_TRUE(kg.basePoses(q)[body].translation().isApprox(Eigen::Vector3d(0.5, -0.25, 1.0), 1e-12))
        << "floating-base translation in q should move the body in the base frame";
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
    q_nonzero << EIGEN_PI / 4, EIGEN_PI / 6;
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
