#include "physics_engine/jacobian_ik_qp.h"
#include "physics_engine/kinematics/joint.h"
#include "physics_engine/kinematics/link.h"
#include "physics_engine/kinematics/skeleton.h"
#include "physics_engine/kinematics_result.h"
#include "physics_engine/multibody.h"
#include "physics_engine/spatial_algebra.hpp"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

namespace {

std::shared_ptr<Skeleton> makeTwoRevoluteArm() {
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

    auto joint1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "world");
    auto joint2 = std::make_shared<RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    joint2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    joint2->setChildParentLink("link2", "link1");

    sk->addLink(world);
    sk->addLink(link1);
    sk->addLink(link2);
    sk->addJoint(joint1);
    sk->addJoint(joint2);
    sk->finalize();
    return sk;
}

std::shared_ptr<Skeleton> makeTwoRevoluteArmWithLimits(double lower, double upper, double vel_limit) {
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

    auto joint1 = std::make_shared<RevoluteJoint>("joint1", Eigen::Vector3f(0, 1, 0));
    joint1->setChildParentLink("link1", "world");
    joint1->limit().lower = lower;
    joint1->limit().upper = upper;
    joint1->limit().velocity = vel_limit;

    auto joint2 = std::make_shared<RevoluteJoint>("joint2", Eigen::Vector3f(1, 0, 0));
    joint2->setRelativeFrame(Eigen::Vector3f(0, 0, -1));
    joint2->setChildParentLink("link2", "link1");
    joint2->limit().lower = lower;
    joint2->limit().upper = upper;
    joint2->limit().velocity = vel_limit;

    sk->addLink(world);
    sk->addLink(link1);
    sk->addLink(link2);
    sk->addJoint(joint1);
    sk->addJoint(joint2);
    sk->finalize();
    return sk;
}

} // namespace

TEST(JacobianIkQPTest, TwoRevoluteReachesTarget) {
    auto sk = makeTwoRevoluteArm();
    MultiBody mb(sk.get());

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    mb.updateConfiguration(gv, q_goal);
    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    const Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    Eigen::VectorXd q(2);
    q << 0.1, 0.15;

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 100;
    opt.step_scale = 0.9;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 5e-3;
    opt.enforce_joint_limits = false;

    EXPECT_TRUE(solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q, opt));

    mb.updateConfiguration(gv, q);
    Eigen::Vector3d end = tip->frame().worldOrigin().cast<double>();
    EXPECT_NEAR((end - target).norm(), 0.0, 8e-3);
}

TEST(JacobianIkQPTest, JointLimitsEnforced) {
    auto sk = makeTwoRevoluteArmWithLimits(-0.3, 0.3, std::numeric_limits<double>::max());
    MultiBody mb(sk.get());

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    mb.updateConfiguration(gv, q_goal);
    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    const Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    Eigen::VectorXd q(2);
    q << 0.0, 0.0;

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 100;
    opt.step_scale = 0.9;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 1e-3;
    opt.enforce_joint_limits = true;

    solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q, opt);

    constexpr double slack = 1e-3;
    EXPECT_GE(q(0), -0.3 - slack);
    EXPECT_LE(q(0), 0.3 + slack);
    EXPECT_GE(q(1), -0.3 - slack);
    EXPECT_LE(q(1), 0.3 + slack);
}

TEST(JacobianIkQPTest, VelocityLimitsEnforced) {
    auto sk = makeTwoRevoluteArmWithLimits(-3.14, 3.14, 0.01);
    MultiBody mb(sk.get());

    Eigen::VectorXd q_goal(2);
    q_goal << 0.55, -0.42;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    mb.updateConfiguration(gv, q_goal);
    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    const Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    Eigen::VectorXd q_init(2);
    q_init << 0.0, 0.0;

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 5;
    opt.step_scale = 1.0;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 1e-6;
    opt.enforce_joint_limits = true;

    Eigen::VectorXd q = q_init;
    solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q, opt);

    EXPECT_LE(std::abs(q(0)), 0.06);
    EXPECT_LE(std::abs(q(1)), 0.06);
}

TEST(JacobianIkQPTest, RestPoseBias) {
    auto sk = makeTwoRevoluteArm();
    MultiBody mb(sk.get());

    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);

    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd q_goal(2);
    q_goal << 0.3, -0.2;
    mb.updateConfiguration(gv, q_goal);
    const Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    Eigen::VectorXd q_no_bias(2);
    q_no_bias << 0.0, 0.0;
    {
        JacobianIkQPOptions opt;
        opt.max_iterations = 100;
        opt.step_scale = 0.9;
        opt.default_damping_squared = 0.005 * 0.005;
        opt.position_tolerance = 1e-3;
        opt.enforce_joint_limits = false;
        EXPECT_TRUE(solveJacobianPositionIkQP(sk->kinematicGraph(), {eff}, q_no_bias, opt));
    }

    Eigen::VectorXd q_with_bias(2);
    q_with_bias << 0.0, 0.0;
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

    mb.updateConfiguration(gv, q_with_bias);
    Eigen::Vector3d end = tip->frame().worldOrigin().cast<double>();
    EXPECT_NEAR((end - target).norm(), 0.0, 5e-3);

    EXPECT_LE(q_with_bias.norm(), q_no_bias.norm() + 1e-4);
}

TEST(JacobianIkQPTest, SphericalJointQP) {
    Skeleton skeleton;
    auto world = std::make_shared<Link>("world");
    world->setInertia(Eigen::Matrix3d::Zero());
    world->setMass(10);

    auto link1 = std::make_shared<Link>("link1");
    link1->setInertia(Eigen::Matrix3d::Identity());
    link1->setMass(1.0);
    link1->setRelativeFrame(Eigen::Vector3f(0, 0, -0.5f));

    auto link2 = std::make_shared<Link>("link2");
    link2->setInertia(Eigen::Matrix3d::Identity());
    link2->setMass(1.0);
    link2->setRelativeFrame(Eigen::Vector3f(0, 0, -0.5f));

    auto joint1 = std::make_shared<SphericalJoint>("ball");
    joint1->setChildParentLink("link1", "world");
    auto joint2 = std::make_shared<RevoluteJoint>("hinge", Eigen::Vector3f(0, 0, 1));
    joint2->setChildParentLink("link2", "link1");

    skeleton.addLink(world);
    skeleton.addLink(link1);
    skeleton.addLink(link2);
    skeleton.addJoint(joint1);
    skeleton.addJoint(joint2);
    skeleton.finalize();

    MultiBody mb(&skeleton);
    Eigen::VectorXd q = Eigen::VectorXd::Zero(skeleton.configLength());
    q(0) = 1.0;

    Eigen::VectorXd gv = Eigen::VectorXd::Zero(skeleton.degreeOfFreedom());
    Eigen::VectorXd q_goal = q;
    q_goal(0) = 0.92;
    q_goal(1) = 0.35;
    q_goal(2) = -0.1;
    q_goal(3) = 0.15;
    mb.updateConfiguration(gv, q_goal);
    Link *tip = skeleton.getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    const Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    q << 1.0, 0.0, 0.0, 0.0, 0.0;
    mb.updateConfiguration(gv, q);

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 120;
    opt.step_scale = 0.85;
    opt.default_damping_squared = 0.01 * 0.01;
    opt.position_tolerance = 5e-3;
    opt.enforce_joint_limits = false;

    EXPECT_TRUE(solveJacobianPositionIkQP(skeleton.kinematicGraph(), {eff}, q, opt));

    mb.updateConfiguration(gv, q);
    Eigen::Vector3d end = tip->frame().worldOrigin().cast<double>();
    EXPECT_NEAR((end - target).norm(), 0.0, 8e-3);
}

TEST(JacobianIkQPTest, AnalyticalMatchesNumerical) {
    auto sk = makeTwoRevoluteArm();
    MultiBody mb(sk.get());
    const int dof = sk->degreeOfFreedom();
    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    const int link_id = tip->link_id;

    Eigen::VectorXd q(2);
    q << 0.55, -0.42;
    Eigen::VectorXd gv0 = Eigen::VectorXd::Zero(dof);

    mb.updateConfiguration(gv0, q);
    auto ik_result = mb.inverseKinematics(gv0, gv0, q);
    Eigen::Matrix3d R_i = ik_result.X[0][link_id].block<3, 3>(0, 0).transpose();
    Eigen::Vector3d d = tip->relativeOrigin().cast<double>();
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
        Eigen::VectorXd q_plus = mb.integration(q, gv0, inc, 1.0).second;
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

    Eigen::VectorXd q(2);
    q << 0.3, -0.2;
    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);

    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);
    kg.updateConfiguration(gv, q);
    Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    Eigen::VectorXd q_solve(2);
    q_solve << 0.0, 0.0;

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 50;
    opt.step_scale = 0.9;
    opt.position_tolerance = 1e-3;
    opt.enforce_joint_limits = false;
    solveJacobianPositionIkQP(kg, {eff}, q_solve, opt);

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

TEST(JacobianIkQPTest, IKWithKinematicGraphDirectly) {
    auto sk = makeTwoRevoluteArm();
    auto &kg = sk->kinematicGraph();

    Link *tip = sk->getLinkByName("link2");
    ASSERT_NE(tip, nullptr);

    Eigen::VectorXd gv = Eigen::VectorXd::Zero(2);
    Eigen::VectorXd q_goal(2);
    q_goal << 0.4, 0.3;
    kg.updateConfiguration(gv, q_goal);
    Eigen::Vector3d target = tip->frame().worldOrigin().cast<double>();

    Eigen::VectorXd q(2);
    q << 0.0, 0.0;

    JacobianIkEffector eff;
    eff.id = tip->link_id;
    eff.target = EffectorTarget::Bone;
    eff.target_world = target;

    JacobianIkQPOptions opt;
    opt.max_iterations = 100;
    opt.step_scale = 0.9;
    opt.default_damping_squared = 0.005 * 0.005;
    opt.position_tolerance = 5e-3;
    opt.enforce_joint_limits = false;

    bool converged = solveJacobianPositionIkQP(kg, {eff}, q, opt);
    EXPECT_TRUE(converged);

    kg.updateConfiguration(gv, q);
    Eigen::Vector3d end = tip->frame().worldOrigin().cast<double>();
    EXPECT_NEAR((end - target).norm(), 0.0, 8e-3);
}
