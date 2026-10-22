#include "physics_engine/jacobian_ik_qp.h"
#include "physics_engine/kinematics/skeleton.h"
#include "physics_engine/kinematics_result.h"
#include "physics_engine/multibody.h"
#include "physics_engine/spatial_algebra.hpp"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

namespace {

BodyInertia unitLink(const Eigen::Vector3d &center) { return {1.0, Eigen::Matrix3d::Identity(), center}; }

std::shared_ptr<Skeleton> makeTwoRevoluteArmWithLimits(const JointLimit &limit) {
    auto sk = std::make_shared<Skeleton>();
    sk->addLink("link1", unitLink({0, 0, -1}));
    sk->addLink("link2", unitLink({0, 0, -1}));
    sk->addJoint("joint1", Skeleton::base_link, "link1", RevoluteJointParam(Eigen::Vector3f(0, 1, 0), limit));
    sk->addJoint("joint2", "link1", "link2", RevoluteJointParam(Eigen::Vector3f(1, 0, 0), limit),
                 JointPose::from({}, Eigen::Vector3d(0, 0, -1)).expect("finite"));
    sk->finalize();
    return sk;
}

std::shared_ptr<Skeleton> makeTwoRevoluteArm() { return makeTwoRevoluteArmWithLimits(JointLimit{}); }

std::shared_ptr<Skeleton> makeTwoRevoluteArmWithLimits(double lower, double upper, double vel_limit) {
    JointLimit limit;
    limit.lower = lower;
    limit.upper = upper;
    limit.velocity = vel_limit;
    return makeTwoRevoluteArmWithLimits(limit);
}

/// The bone moved by joint `joint`.
int boneOf(const Skeleton &skeleton, const std::string &joint) {
    const KinematicGraph &kg = skeleton.kinematicGraph();
    return kg.succBoneOfJoint(kg.getJointId(joint));
}

/// Where bone `bone`'s origin, which effectors track, is in the base frame under configuration `q`.
Eigen::Vector3d boneOriginAt(const Skeleton &skeleton, int bone, const Eigen::VectorXd &q) {
    const KinematicGraph &kg = skeleton.kinematicGraph();
    return kg.basePoses(q)[bone].mapPoint(kg.boneOrigin(bone));
}

JacobianIkEffector boneEffector(int bone, const Eigen::Vector3d &target) {
    JacobianIkEffector eff;
    eff.id = bone;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;
    return eff;
}

} // namespace

TEST(JacobianIkQPTest, TwoRevoluteReachesTarget) {
    auto sk = makeTwoRevoluteArm();
    const int tip = boneOf(*sk, "joint2");

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    const Eigen::Vector3d target = boneOriginAt(*sk, tip, q_goal);

    Eigen::VectorXd q(2);
    q << 0.1, 0.15;

    JacobianIkQPOptions opt;
    opt.max_iterations = 100;
    opt.step_scale = 0.9;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 5e-3;
    opt.enforce_joint_limits = false;

    EXPECT_TRUE(solveJacobianPositionIkQP(sk->kinematicGraph(), {boneEffector(tip, target)}, q, opt));
    EXPECT_NEAR((boneOriginAt(*sk, tip, q) - target).norm(), 0.0, 8e-3);
}

TEST(JacobianIkQPTest, JointLimitsEnforced) {
    auto sk = makeTwoRevoluteArmWithLimits(-0.3, 0.3, std::numeric_limits<double>::max());
    const int tip = boneOf(*sk, "joint2");

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    const Eigen::Vector3d target = boneOriginAt(*sk, tip, q_goal);

    Eigen::VectorXd q(2);
    q << 0.0, 0.0;

    JacobianIkQPOptions opt;
    opt.max_iterations = 100;
    opt.step_scale = 0.9;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 1e-3;
    opt.enforce_joint_limits = true;

    solveJacobianPositionIkQP(sk->kinematicGraph(), {boneEffector(tip, target)}, q, opt);

    constexpr double slack = 1e-3;
    EXPECT_GE(q(0), -0.3 - slack);
    EXPECT_LE(q(0), 0.3 + slack);
    EXPECT_GE(q(1), -0.3 - slack);
    EXPECT_LE(q(1), 0.3 + slack);
}

TEST(JacobianIkQPTest, VelocityLimitsEnforced) {
    auto sk = makeTwoRevoluteArmWithLimits(-3.14, 3.14, 0.01);
    const int tip = boneOf(*sk, "joint2");

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    const Eigen::Vector3d target = boneOriginAt(*sk, tip, q_goal);

    JacobianIkQPOptions opt;
    opt.max_iterations = 5;
    opt.step_scale = 1.0;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 1e-6;
    opt.enforce_joint_limits = true;

    Eigen::VectorXd q = Eigen::VectorXd::Zero(2);
    solveJacobianPositionIkQP(sk->kinematicGraph(), {boneEffector(tip, target)}, q, opt);

    EXPECT_LE(std::abs(q(0)), 0.06);
    EXPECT_LE(std::abs(q(1)), 0.06);
}

TEST(JacobianIkQPTest, RestPoseBias) {
    auto sk = makeTwoRevoluteArm();
    const int tip = boneOf(*sk, "joint2");

    Eigen::VectorXd q_goal(2);
    q_goal << 0.3, -0.2;
    const Eigen::Vector3d target = boneOriginAt(*sk, tip, q_goal);
    const JacobianIkEffector eff = boneEffector(tip, target);

    Eigen::VectorXd q_no_bias = Eigen::VectorXd::Zero(2);
    {
        JacobianIkQPOptions opt;
        opt.max_iterations = 100;
        opt.step_scale = 0.9;
        opt.default_damping_squared = 0.005 * 0.005;
        opt.position_tolerance = 1e-3;
        opt.enforce_joint_limits = false;
        EXPECT_TRUE(solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q_no_bias, opt));
    }

    Eigen::VectorXd q_with_bias = Eigen::VectorXd::Zero(2);
    {
        JacobianIkQPOptions opt;
        opt.max_iterations = 200;
        opt.step_scale = 0.9;
        opt.default_damping_squared = 0.005 * 0.005;
        opt.position_tolerance = 1e-3;
        opt.enforce_joint_limits = false;
        opt.q_rest = Eigen::VectorXd::Zero(2);
        opt.rest_pose_weight = 0.001;
        EXPECT_TRUE(solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q_with_bias, opt));
    }

    EXPECT_NEAR((boneOriginAt(*sk, tip, q_with_bias) - target).norm(), 0.0, 5e-3);
    EXPECT_LE(q_with_bias.norm(), q_no_bias.norm() + 1e-4);
}

TEST(JacobianIkQPTest, SphericalJointQP) {
    Skeleton skeleton;
    skeleton.addLink("link1", unitLink({0, 0, -0.5}));
    skeleton.addLink("link2", unitLink({0, 0, -0.5}));
    skeleton.addJoint("ball", Skeleton::base_link, "link1", SphericalJointParam{});
    skeleton.addJoint("hinge", "link1", "link2", RevoluteJointParam(Eigen::Vector3f(0, 0, 1)));
    skeleton.finalize();
    const int tip = boneOf(skeleton, "hinge");

    Eigen::VectorXd q = Eigen::VectorXd::Zero(skeleton.configLength());
    q(0) = 1.0;
    Eigen::VectorXd q_goal = q;
    q_goal(0) = 0.92;
    q_goal(1) = 0.35;
    q_goal(2) = -0.1;
    q_goal(3) = 0.15;
    const Eigen::Vector3d target = boneOriginAt(skeleton, tip, q_goal);

    JacobianIkQPOptions opt;
    opt.max_iterations = 120;
    opt.step_scale = 0.85;
    opt.default_damping_squared = 0.01 * 0.01;
    opt.position_tolerance = 5e-3;
    opt.enforce_joint_limits = false;

    EXPECT_TRUE(solveJacobianPositionIkQP(skeleton.kinematicGraph(), {boneEffector(tip, target)}, q, opt));
    EXPECT_NEAR((boneOriginAt(skeleton, tip, q) - target).norm(), 0.0, 8e-3);
}

TEST(JacobianIkQPTest, AnalyticalMatchesNumerical) {
    auto sk = makeTwoRevoluteArm();
    MultibodyMinimalCoordinates<double> mb(sk.get());
    const KinematicGraph &kg = sk->kinematicGraph();
    const int dof = sk->degreeOfFreedom();
    const int link_id = boneOf(*sk, "joint2");

    Eigen::VectorXd q(2);
    q << 0.55, -0.42;
    Eigen::VectorXd gv0 = Eigen::VectorXd::Zero(dof);

    auto ik_result = mb.inverseKinematics(gv0, gv0, q);
    Eigen::Matrix3d R_i = ik_result.X[0][link_id].block<3, 3>(0, 0).transpose();
    const Eigen::Vector3d d = kg.boneOrigin(link_id);
    Eigen::MatrixXd J_analytical = R_i * (ik_result.Jacobi[link_id].bottomRows(3) -
                                          vernon::utils::euclideanCross(d) * ik_result.Jacobi[link_id].topRows(3));

    auto linkWorldPosFromRNEA = [&](const Eigen::VectorXd &q_in) -> Eigen::Vector3d {
        auto res = mb.inverseKinematics(gv0, gv0, q_in);
        Eigen::Matrix3d E = res.X[0][link_id].block<3, 3>(0, 0);
        Eigen::Matrix3d skew_r = -E.transpose() * res.X[0][link_id].block<3, 3>(3, 0);
        Eigen::Vector3d joint_world(skew_r(2, 1), skew_r(0, 2), skew_r(1, 0));
        return joint_world + E.transpose() * d;
    };

    constexpr double h = 1e-6;
    Eigen::Vector3d p0 = linkWorldPosFromRNEA(q);
    Eigen::MatrixXd J_numerical(3, dof);
    for (int i = 0; i < dof; ++i) {
        Eigen::VectorXd inc = Eigen::VectorXd::Zero(dof);
        inc(i) = h;
        Eigen::VectorXd q_plus = kg.integration(q, gv0, inc, 1.0).second;
        Eigen::Vector3d p_plus = linkWorldPosFromRNEA(q_plus);
        J_numerical.col(i) = (p_plus - p0) / h;
    }

    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < dof; ++c) {
            EXPECT_NEAR(J_analytical(r, c), J_numerical(r, c), 1e-4) << "mismatch at (" << r << "," << c << ")";
        }
    }
}

TEST(JacobianIkQPTest, FKResultInvariantsAfterIK) {
    auto sk = makeTwoRevoluteArm();
    auto &kg = sk->kinematicGraph();
    const int tip = boneOf(*sk, "joint2");

    Eigen::VectorXd q(2);
    q << 0.3, -0.2;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    const Eigen::Vector3d target = boneOriginAt(*sk, tip, q);

    Eigen::VectorXd q_solve(2);
    q_solve << 0.0, 0.0;

    JacobianIkQPOptions opt;
    opt.max_iterations = 50;
    opt.step_scale = 0.9;
    opt.position_tolerance = 1e-3;
    opt.enforce_joint_limits = false;
    solveJacobianPositionIkQP(kg, {boneEffector(tip, target)}, q_solve, opt);

    auto fk = kg.forwardKinematics(q_solve, gv);
    int n = kg.boneCount();

    EXPECT_EQ(static_cast<int>(fk.v.size()), n);
    EXPECT_EQ(static_cast<int>(fk.X.size()), n);
    EXPECT_EQ(static_cast<int>(fk.Jacobi.size()), n);
    EXPECT_TRUE(fk.v[0].isZero()) << "base velocity should be zero";

    Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
    for (int i = 0; i < n; ++i) {
        EXPECT_TRUE(fk.X[i][i].isApprox(identity)) << "X[" << i << "][" << i << "] should be identity after IK + FK";
    }

    EXPECT_TRUE(fk.tau.isZero()) << "tau should be zero (FK-only, no dynamics)";
}
