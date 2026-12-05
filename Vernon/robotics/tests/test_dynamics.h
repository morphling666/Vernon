#ifndef TEST_DYNAMICS_H
#define TEST_DYNAMICS_H

#include "math/autodiff.h"
#include "utils/numeric.h"

using namespace vernon;

struct CartpoleParam {
    double mc;
    double mp;
    double l;
};

/// \brief continuous time dynamics for a cartpole, the state is
/// x = [p, θ, ṗ, θ̇]
/// where p is the horizontal position, and θ is the angle
/// where θ = 0 has the pole hanging down, and θ = 180 is up.

/// The cartpole is parametrized by a cart mass `mc`, pole
/// mass `mp`, and pole length `l`. These parameters are loaded
/// into a `params::NamedTuple`. We are going to design the
/// controller for a estimated `params_est`, and simulate with
/// `params_real`.

template <typename T>
Eigen::VectorX<T> dynamics(const CartpoleParam &params, const Eigen::VectorX<T> &x, const Eigen::VectorX<T> &u) {
    // cartpole ODE, parametrized by params.

    // cartpole physical parameters
    double mc = params.mc;
    double mp = params.mp;
    double l = params.l;

    double g = 9.81;

    Eigen::VectorX<T> x_dot(4);

    Eigen::VectorX<T> q = x.segment(0, 2);
    Eigen::VectorX<T> qd = x.segment(2, 2);

    x_dot.segment(0, 2) = qd;

    using std::cos;
    using std::sin;
    T s = sin(q(1));
    T c = cos(q(1));

    Eigen::MatrixX<T> H(2, 2);
    H << mc + mp, mp * l * c, mp * l * c, mp * l * l;

    Eigen::MatrixX<T> C(2, 2);
    C << 0, -mp * qd(1) * l * s, 0, 0;

    Eigen::VectorX<T> G(2);
    G << 0, mp * g * l * s;

    Eigen::VectorXd B(2);
    B << 1, 0;
    // qdd
    x_dot.segment(2, 2) = -H.inverse() * (C * qd + G - B * u(0));
    return x_dot;
}

// 生成修正罗德里格斯参数（MRP）对应的方向余弦矩阵
template <typename T> Eigen::Matrix3<T> dcmFromMrp(const Eigen::Vector3<T> &p) {
    T p1 = p(0);
    T p2 = p(1);
    T p3 = p(2);
    const T norm_plus_one = p.squaredNorm() + 1;
    T den = norm_plus_one * norm_plus_one;
    T a = 4 * p.squaredNorm() - 4;

    Eigen::Matrix3<T> DCM;
    DCM << (-(8 * (p2 * p2 + p3 * p3) / den - 1) * den), 8 * p1 * p2 + p3 * a, 8 * p1 * p3 - p2 * a,
        8 * p1 * p2 - p3 * a, (-(8 * (p1 * p1 + p3 * p3) / den - 1) * den), 8 * p2 * p3 + p1 * a, 8 * p1 * p3 + p2 * a,
        8 * p2 * p3 - p1 * a, (-(8 * (p1 * p1 + p2 * p2) / den - 1) * den);

    return DCM / den;
}

struct QuadrotorParam {
    double mass;
    Eigen::Matrix3d J;
    Eigen::Vector3d gravity;
    double L;
    double kf;
    double km;
};

// 四旋翼动力学模型
template <typename T>
Eigen::VectorX<T> quadrotorDynamics(const QuadrotorParam &model, const Eigen::VectorX<T> &x,
                                    const Eigen::VectorX<T> &u) {

    Eigen::Vector3<T> r = x.segment(0, 3); // 世界坐标系位置
    Eigen::Vector3<T> v = x.segment(3, 3); // 世界坐标系速度
    Eigen::Vector3<T> p = x.segment(6, 3); // 姿态（MRP）
    Eigen::Vector3<T> w = x.segment(9, 3); // 角速度

    Eigen::Matrix3<T> Q = dcmFromMrp(p);

    // 模型参数
    double mass = model.mass;
    const Eigen::Matrix3d &J = model.J;
    const Eigen::Vector3d &gravity = model.gravity;
    double L = model.L;
    double kf = model.kf;
    double km = model.km;

    // 电机输入
    T w1 = u(0);
    T w2 = u(1);
    T w3 = u(2);
    T w4 = u(3);

    // 计算力和力矩
    T F1 = std::max<T>(T(kf * w1), T(0.0));
    T F2 = std::max<T>(T(kf * w2), T(0.0));
    T F3 = std::max<T>(T(kf * w3), T(0.0));
    T F4 = std::max<T>(T(kf * w4), T(0.0));

    Eigen::Vector3<T> F_body(0.0, 0.0, F1 + F2 + F3 + F4);

    T M1 = km * w1;
    T M2 = km * w2;
    T M3 = km * w3;
    T M4 = km * w4;
    Eigen::Vector3<T> tau_body(L * (F2 - F4), L * (F3 - F1), M1 - M2 + M3 - M4);

    // 动力学方程
    Eigen::Vector3<T> f_world = mass * gravity + Q * F_body;
    Eigen::Vector3<T> v_dot = f_world / mass;

    // MRP导数计算
    Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    Eigen::Matrix3<T> skew_p = vernon::utils::euclideanCross<T>(p);
    T p_sq = p.squaredNorm();
    Eigen::Matrix3<T> p_dot_mat = (1 + p_sq) / 4 * (I + 2 * (skew_p * skew_p + skew_p) / (1 + p_sq));
    Eigen::Vector3<T> p_dot = p_dot_mat * w;

    // 角加速度计算
    Eigen::Vector3<T> w_dot = J.inverse() * (tau_body - w.cross(J * w));

    // 组合状态导数
    Eigen::VectorX<T> xdot(12);
    xdot << v, v_dot, p_dot, w_dot;
    return xdot;
}

#endif
