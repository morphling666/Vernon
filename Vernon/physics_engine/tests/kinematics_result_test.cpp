#include "physics_engine/kinematics_result.h"
#include <gtest/gtest.h>

using namespace vernon::physics;

// --- JointParam<double> construction invariants ---

TEST(KinematicsResultTest, JointParamDefaultConstructionDoF0) {
    JointKinematics<double> jp(0);
    EXPECT_EQ(jp.S.rows(), 6);
    EXPECT_EQ(jp.S.cols(), 0);
    EXPECT_EQ(jp.S_comp.rows(), 6);
    EXPECT_EQ(jp.S_comp.cols(), 6);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
    EXPECT_TRUE(jp.XJ.isZero());
    EXPECT_TRUE(jp.vJ.isZero());
    EXPECT_TRUE(jp.cJ.isZero());
    EXPECT_TRUE(jp.sigma.isZero());
}

TEST(KinematicsResultTest, JointParamRevoluteDoF1) {
    JointKinematics<double> jp(1);
    EXPECT_EQ(jp.S.rows(), 6);
    EXPECT_EQ(jp.S.cols(), 1);
    EXPECT_EQ(jp.S_comp.rows(), 6);
    EXPECT_EQ(jp.S_comp.cols(), 5);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
    EXPECT_TRUE(jp.S.isZero());
    EXPECT_TRUE(jp.S_comp.isZero());
}

TEST(KinematicsResultTest, JointParamSphericalDoF3) {
    JointKinematics<double> jp(3);
    EXPECT_EQ(jp.S.cols(), 3);
    EXPECT_EQ(jp.S_comp.cols(), 3);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
}

TEST(KinematicsResultTest, JointParamFloatingDoF6) {
    JointKinematics<double> jp(6);
    EXPECT_EQ(jp.S.rows(), 6);
    EXPECT_EQ(jp.S.cols(), 6);
    EXPECT_EQ(jp.S_comp.rows(), 6);
    EXPECT_EQ(jp.S_comp.cols(), 0);
    EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6);
}

TEST(KinematicsResultTest, JointParamSColsPlusSCompColsInvariant) {
    for (int dof = 0; dof <= 6; ++dof) {
        JointKinematics<double> jp(dof);
        EXPECT_EQ(jp.S.cols() + jp.S_comp.cols(), 6) << "Invariant violated for DoF=" << dof;
        EXPECT_EQ(jp.S.rows(), 6) << "S rows wrong for DoF=" << dof;
        EXPECT_EQ(jp.S_comp.rows(), 6) << "S_comp rows wrong for DoF=" << dof;
    }
}

// --- IKResult<double> construction invariants ---

TEST(KinematicsResultTest, IKResultConstruction) {
    const int link_num = 4;
    const int dof = 5;
    IKResult<double> res(link_num, dof);

    EXPECT_EQ(res.tau.size(), dof);
    EXPECT_EQ(static_cast<int>(res.v.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.X.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.Jacobi.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.joint_param.size()), link_num);
}

TEST(KinematicsResultTest, IKResultSizingConsistency) {
    const int link_num = 3;
    const int dof = 2;
    IKResult<double> res(link_num, dof);

    EXPECT_EQ(static_cast<int>(res.v.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.X.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.Jacobi.size()), link_num);
    EXPECT_EQ(static_cast<int>(res.joint_param.size()), link_num);
}

TEST(KinematicsResultTest, IKResultDiagonalIdentity) {
    const int link_num = 4;
    const int dof = 3;
    IKResult<double> res(link_num, dof);

    for (int i = 0; i < link_num; ++i) {
        EXPECT_EQ(static_cast<int>(res.X[i].size()), link_num);
        Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
        EXPECT_TRUE(res.X[i][i].isApprox(identity)) << "X[" << i << "][" << i << "] should be identity";
    }
}

TEST(KinematicsResultTest, IKResultJacobiSizing) {
    const int link_num = 3;
    const int dof = 5;
    IKResult<double> res(link_num, dof);

    for (int i = 0; i < link_num; ++i) {
        EXPECT_EQ(res.Jacobi[i].rows(), 6);
        EXPECT_EQ(res.Jacobi[i].cols(), dof);
        EXPECT_TRUE(res.Jacobi[i].isZero()) << "Jacobi[" << i << "] should be zero-initialized";
    }
}

TEST(KinematicsResultTest, IKResultSingleLink) {
    IKResult<double> res(1, 0);
    EXPECT_EQ(res.tau.size(), 0);
    EXPECT_EQ(static_cast<int>(res.v.size()), 1);
    EXPECT_EQ(static_cast<int>(res.X.size()), 1);
    EXPECT_EQ(static_cast<int>(res.X[0].size()), 1);
    Eigen::Matrix<double, 6, 6> identity = Eigen::Matrix<double, 6, 6>::Identity();
    EXPECT_TRUE(res.X[0][0].isApprox(identity));
}

// --- FKResult<double> ---

TEST(KinematicsResultTest, FKResultDefaultConstruction) {
    FKResult<double> res;
    EXPECT_EQ(res.gv_dot.size(), 0);
    EXPECT_EQ(res.inertia_term.size(), 0);
    EXPECT_EQ(res.C_term.size(), 0);
}
