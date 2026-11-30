#include "physics/kinematics/link_tree.h"
#include "physics/kinematics_result.h"
#include "physics/multibody.h"
#include <gtest/gtest.h>

using namespace vernon::physics;
using namespace vernon::physics::kinematics;

namespace {

BodyInertia unitLink(const Eigen::Vector3d &center) { return {1.0, Eigen::Matrix3d::Identity(), center}; }

JointPose translation(const Eigen::Vector3d &offset) { return JointPose::from({}, offset).expect("finite"); }

/// Two unit links hanging below the base on hinges about y, then x.
void addTwoRevolute(LinkTree &skeleton, const std::string &base) {
    skeleton.addLink("link1", unitLink({0, 0, -1}));
    skeleton.addLink("link2", unitLink({0, 0, -1}));
    skeleton.addJoint("joint1", base, "link1", RevoluteJointParam(Eigen::Vector3f(0, 1, 0)));
    skeleton.addJoint("joint2", "link1", "link2", RevoluteJointParam(Eigen::Vector3f(1, 0, 0)),
                      translation({0, 0, -1}));
}

void makePendulum(LinkTree &skeleton) {
    skeleton.addLink("link1", unitLink({0, 0, -1}));
    skeleton.addJoint("joint1", LinkTree::base_link, "link1", RevoluteJointParam(Eigen::Vector3f(0, 1, 0)));
    skeleton.finalize().unwrap();
}

} // namespace

TEST(MultiBodyTest, FixedBase) {
    LinkTree skeleton;
    addTwoRevolute(skeleton, LinkTree::base_link);
    skeleton.finalize().unwrap();
    EXPECT_EQ(skeleton.degreeOfFreedom(), 2);
    EXPECT_EQ(skeleton.configLength(), 2);

    MultibodyMinimalCoordinates<double> multibody(&skeleton);
    Eigen::Vector2d gv_dot(0, 0);
    Eigen::Vector2d gv(0, 0);
    Eigen::Vector2d config(EIGEN_PI / 3, EIGEN_PI / 6);
    auto ik_result = multibody.inverseKinematics(gv_dot, gv, config);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            std::cout << "from:" << i << " to:" << j << std::endl;
            std::cout << "X=" << ik_result.X[i][j] << std::endl;
        }
    }
}

TEST(MultiBodyTest, ConstructorWithSkeletonPtr) {
    LinkTree skeleton;
    makePendulum(skeleton);

    MultibodyMinimalCoordinates<double> mb(&skeleton);
    EXPECT_EQ(mb.skeleton(), &skeleton);
}

TEST(MultiBodyTest, NullSkeletonConstructor) {
    MultibodyMinimalCoordinates<double> mb(nullptr);
    EXPECT_EQ(mb.skeleton(), nullptr);
}

TEST(MultiBodyTest, IKResultUsesSharedTypes) {
    LinkTree skeleton;
    makePendulum(skeleton);

    MultibodyMinimalCoordinates<double> mb(&skeleton);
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
    LinkTree skeleton;
    makePendulum(skeleton);

    MultibodyMinimalCoordinates<double> mb(&skeleton);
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
    LinkTree skeleton;
    skeleton.addLink("body", BodyInertia{10.0, Eigen::Matrix3d::Identity()});
    addTwoRevolute(skeleton, "body");
    skeleton.finalize().unwrap();
    EXPECT_EQ(skeleton.degreeOfFreedom(), 8);
    EXPECT_EQ(skeleton.configLength(), 9);

    MultibodyMinimalCoordinates<double> multibody(&skeleton);
    Eigen::VectorXd gv_dot(8);
    gv_dot.setZero();
    Eigen::VectorXd gv(8);
    gv.setZero();
    Eigen::VectorXd config(9);
    config.setZero();
    config(0) = std::cos(EIGEN_PI / 6);
    config(1) = 0.5;
    config(2) = 0;
    config(3) = 0;
    config(7) = EIGEN_PI / 3;
    config(8) = EIGEN_PI / 6;
    auto ik_result = multibody.inverseKinematics(gv_dot, gv, config);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            std::cout << "from:" << i << " to:" << j << std::endl;
            std::cout << "X=" << ik_result.X[i][j] << std::endl;
        }
    }
}

TEST(MultiBodyTest, ModelsEachLinksInertiaAboutItsOrigin) {
    LinkTree skeleton;
    skeleton.addLink("bob", BodyInertia{2.0, Eigen::Vector3d(1, 3, 5).asDiagonal(), Eigen::Vector3d(0, 0, -1)});
    skeleton.addJoint("hinge", LinkTree::base_link, "bob", RevoluteJointParam(Eigen::Vector3f::UnitY()));
    skeleton.finalize().unwrap();

    MultibodyMinimalCoordinates<double> model(&skeleton);
    const Eigen::VectorXd zero = Eigen::VectorXd::Zero(1);
    const FKResult<double> result = model.forwardKinematics(zero, zero, skeleton.kinematicGraph().restConfiguration());

    // About the hinge: the bob's own I_yy plus m * d^2 for its center of mass one unit off the axis.
    ASSERT_EQ(result.inertia_term.rows(), 1);
    EXPECT_NEAR(result.inertia_term(0, 0), 3.0 + 2.0 * 1.0, 1e-12);
}
