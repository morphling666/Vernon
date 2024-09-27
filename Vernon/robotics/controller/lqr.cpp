#include "lqr.h"
#include "logger/logger.h"

using namespace Vernon::PhysicsEngine;

namespace Vernon {
namespace Robotics {

void LQR::setMultibody(PhysicsEngine::MultiBody *multibody) {
    _multibody = multibody;
    multibody_autodiff.reset(new PhysicsEngine::MultiBodyAutoDiff(multibody->skeleton()));
}

void LQR::getAB() {
    auto skeleton = multibody_autodiff->skeleton();
    int DoF = skeleton->degreeOfFreedom();
    int link_num = skeleton->getLinks().size();
    AutoDiffVectord q(DoF);
    AutoDiffVectord q_dot(DoF);
    AutoDiffVectord u(DoF);
    for (int i = 0; i < DoF; ++i) {
        q(i).value() = _multibody->generalizedPosition()(i);
        q(i).derivatives().resize(3 * DoF);
        q(i).derivatives().setZero();
        q(i).derivatives()(i) = 1;

        q_dot(i).value() = _multibody->generalizedVelocity()(i);
        q_dot(i).derivatives().resize(3 * DoF);
        q_dot(i).derivatives().setZero();
        q_dot(i).derivatives()(i + DoF) = 1;

        u(i).value() = _multibody->generalizedForce()(i);
        u(i).derivatives().resize(3 * DoF);
        u(i).derivatives().setZero();
        u(i).derivatives()(i + 2 * DoF) = 1;
    }
    auto fk_result = multibody_autodiff->forwardKinematics(u, q_dot, q);
    AutoDiffVectord q_dot_dot = std::move(fk_result.q_dot_dot);
    // x = [q, q_dot]
    // x_dot = f(x, u) = [q_dot, q_dot_dot]
    // df / dx
    Eigen::MatrixXd A(2 * DoF, 2 * DoF);
    // df / du
    Eigen::MatrixXd B(2 * DoF, DoF);
    // d{q_dot} / dq = 0
    A.block(0, 0, DoF, DoF).setZero();
    // d{q_dot} / d{q_dot} = 1
    A.block(0, DoF, DoF, DoF).setIdentity();
    // d{q_dot} / du = 0
    B.block(0, 0, DoF, DoF).setZero();
    for (int i = 0; i < DoF; ++i) {
        Utils::println("autodiff q_dot_dot {}, {}", i, q_dot_dot(i).value());
        A.block(i + DoF, 0, 1, 2 * DoF) = q_dot_dot(i).derivatives().segment(0, 2 * DoF).transpose();
        B.block(i + DoF, 0, 1, DoF) = q_dot_dot(i).derivatives().segment(2 * DoF, DoF).transpose();
        // q_dot_dot(i).derivatives();
    }
    Utils::println("A = {}", A);
    Utils::println("B = {}", B);
}

void LQR::update(double delta_t) {}

} // namespace Robotics
} // namespace Vernon