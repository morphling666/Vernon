#include "simulator.h"
#include "geometry/common/common.hpp"
#include "logger/logger.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

Eigen::MatrixXd ConstraintSystem::calcInertiaTerm(const Eigen::VectorXd &gv, const Eigen::VectorXd &q) const {
    Eigen::MatrixXd M(dof, dof);
    M.setZero();
    for (auto &object : objects) {
        PhysicsMaterial *material = object.second.material;
        const StateRange &state_range = state_ranges.at(object.first);
        const StateRange &config_state_range = config_state_ranges.at(object.first);
        if (auto *particle = dynamic_cast<Particle *>(material)) {
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                particle->mass() * Eigen::Matrix3d::Identity();
        } else if (auto *rigid = dynamic_cast<RigidBody *>(material)) {
            int start_idx = config_state_range.start;
            Eigen::Quaterniond orient(q(start_idx), q(start_idx + 1), q(start_idx + 2), q(start_idx + 3));
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                rigid->calcInertiaTerm(orient);
        } else if (auto *multibody = dynamic_cast<MultiBody *>(material)) {
            Eigen::VectorXd gv_dot(state_range.size);
            gv_dot.setZero();
            Eigen::VectorXd cfg = q.segment(config_state_range.start, config_state_range.size);
            auto ik_result = multibody->inverseKinematics(gv_dot, gv.segment(state_range.start, state_range.size), cfg);
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                multibody->calcInertiaTerm(ik_result.X, ik_result.joint_param, cfg);
        }
    }
    return M;
}

void ConstraintSystem::updateTransform(const Eigen::VectorXd &origin_q, const Eigen::VectorXd &q) {
    transform = Eigen::MatrixXd::Identity(dof, dof);
    for (auto &object : objects) {
        PhysicsMaterial *material = object.second.material;
        const StateRange &state_range = state_ranges.at(object.first);
        const StateRange &config_state_range = config_state_ranges.at(object.first);
        if (auto *multibody = dynamic_cast<MultiBody *>(material)) {
            Eigen::Quaterniond origin_orient(origin_q(0), origin_q(1), origin_q(2), origin_q(3));
            Eigen::Quaterniond orient(q(0), q(1), q(2), q(3));
            // map origin gv to current gv
            Eigen::Matrix3d rotation = orient.toRotationMatrix().transpose() * origin_orient.toRotationMatrix();
            transform.block<3, 3>(0, 0) = rotation;
            transform.block<3, 3>(3, 3) = rotation;
        }
    }
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> ConstraintSystem::nonsmoothNewton(double delta_t) {
    size_t constraint_num = constraints.constraintNum([](auto &constraint) -> size_t {
        if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
            const ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
            return ct.paramNum();
        } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
            const JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
            return jt.paramNum();
        }
        return 0;
    });
    // result vectors
    std::vector<Eigen::VectorXd> lambda(1, Eigen::VectorXd(constraint_num));
    std::vector<Eigen::VectorXd> gv(1, Eigen::VectorXd(dof));
    std::vector<Eigen::VectorXd> q(1, Eigen::VectorXd(config_length));
    lambda[0].setZero();
    gv[0].setZero();
    q[0].setZero();
    q[0] = configuration;

    Eigen::VectorXd gv_minus = generalized_velocity;
    Eigen::VectorXd f = generalized_force - C_term;
    // equations
    // M*(q_dot+ - q_dot-)/h - f - Jn^T*lambda_n - Jf^T*lambda_f = 0
    // min(Cn(q), r*lambda_n) = 0
    // Jf^T*q_dot + |Jf^T*q_dot|*lambda_f/|lambda_f| = 0
    // min(|Jf^T*q_dot|, mu*lambda_n - |lambda_f|) = 0

    // rewrite friction constraint
    // M*(q_dot+ - q_dot_flow)/h - Jn^T*lambda_n - Jf^T*lambda_f = 0
    // M*(q_dot+ - q_dot- -h*M^(-1)*f)/h - Jn^T*lambda_n - Jf^T*lambda_f = 0
    // q_dot_flow = (q_dot- + h*M^(-1)*f)
    // min(Cn(q+), r*lambda_n) = 0
    // Jf^T*q_dot + W*lambda_f = 0
    // W=(|Jf^T*q_dot|-min(|Jf^T*q_dot|, mu*lambda_n-|lambda_f|))/(|lambda_f|+min(|Jf^T*q_dot|, mu*lambda_n-|lambda_f|))
    // rewrite min(Cn(q+), r*lambda_n) = 0
    // min(Cn(q- + delta_t * q_dot+), r*lambda_n) = 0
    // partial_Cn/partial_q_dot = Jn*delta_t
    // partial_Cn/partial_lamda_n = r

    // r(x) = 0
    // x = [q_dot, lambda_n, lamda_f]
    // x^(n+1)=x^n - A^(-1)r(x^n)
    // A*(delta_x) = -r(x^n)
    // partial_Cn/partial_q *(partial_q)/partial_q_dot) =
    // [    M/h     -Jn^T -Jf^T][ delta_q_dot  ] = -[M*(q_dot^n - q_dot_flow)/h- Jn^T*lambda_n - Jf^T*lambda_f]
    // [delta_t*Jn    S     0  ][delta_lambda_n] = -[Cn(q- + delta_t * q_dot[n])]
    // [    Jf^T      0     W  ][delta_lambda_f] = -[Jf^T d_fot^n + W*lambda_f^n]
    Eigen::MatrixXd M_minus = calcInertiaTerm(generalized_velocity, configuration);
    // generalized velocity relative to rest frame
    // q_dot(n+1) = q_dot(n) + h*q_dot_dot(n+1)
    // q_dot_dot(n+1) = (q_dot(n+1)-q_dot(n))/h
    Eigen::VectorXd local_gv = gv[0];
    Eigen::VectorXd g_prev;
    for (int i = 0; i >= 0; ++i) {
        // update state at each step
        updateTransform(q[0], q[i]);
        if (i > 0) {
            updateConfiguration(local_gv, q[i]);
            updateCurrentState();
        }

        Eigen::MatrixXd M = M_minus;
        Eigen::MatrixXd inverse_M = M.inverse();
        // Utils::println("M={}", M);
        // Utils::println("inverse_M={}", inverse_M);
        Eigen::MatrixXd H = M;
        // double r = 1;
        Eigen::MatrixXd J(constraint_num, dof);
        Eigen::MatrixXd C(constraint_num, constraint_num);
        Eigen::VectorXd h(constraint_num);
        J.setZero();
        C.setZero();
        h.setZero();

        int begin_index = 0;
        int col_index = 0;
        for (auto &constraint : constraints) {
            if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
                ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
                size_t contact_num = ct.contactNum();
                // contact jacobi block
                Eigen::VectorXd C_n(contact_num);
                for (int j = 0; j < contact_num; ++j) {
                    auto [dist, Jn, Jf] = getContactParam(contact_params[j]);
                    Utils::println("dist={}", dist);
                    C_n(j) = dist;
                    ct.contact.jacobi.block(j, 0, 1, dof) = Jn;
                    ct.friction.jacobi.block(j * 2, 0, 2, dof) = Jf;
                }
                // Utils::println("Jn={}", ct.contact.jacobi);
                // Utils::println("Jf={}", ct.friction.jacobi);
                Eigen::VectorXd lambda_n = lambda[i].segment(begin_index, contact_num);
                // gradient = contact_jacobi, f_n = contact_jacobi^T * lambda_n
                const Eigen::MatrixXd &contact_jacobi = ct.contact.jacobi;
                Eigen::VectorXd contact_r(contact_num);
                // calculate scale factor r for unilateral constraint (here is contact, of course include joint limit)
                Eigen::MatrixXd contact_precompute = contact_jacobi * inverse_M * contact_jacobi.transpose();
                for (int j = 0; j < contact_num; ++j) {
                    contact_r(j) = (delta_t * delta_t) * contact_precompute(j, j);
                }
                Utils::println("contact_r={}", contact_r);
                // J_n = partial_phi / partial_q
                J.block(begin_index, 0, contact_num, dof) =
                    FischerBurmeister::contactPartialQ(C_n, lambda_n, contact_jacobi, contact_r);
                // Utils::println("J_n={}", J.block(begin_index, 0, contact_num, dof));
                Eigen::MatrixXd S(contact_num, contact_num);
                S.setZero();
                Eigen::VectorXd s_ii = FischerBurmeister::contactPartialLambda(C_n, lambda_n, contact_r);
                // Utils::println("sii={}", s_ii);
                for (int j = 0; j < contact_num; ++j) {
                    S(j, j) = s_ii(j);
                }
                // Utils::println("S={}", S);
                // contact C block
                C.block(begin_index, col_index, contact_num, contact_num) = S / (delta_t * delta_t);
                h.segment(begin_index, contact_num) =
                    FischerBurmeister::eval(C_n, lambda[i].segment(begin_index, contact_num), contact_r) / delta_t;

                begin_index += contact_num;
                col_index += contact_num;
                // friction jacobi block, D^T = friction_jacobi, f_f = friction_jacobi^T*lambda_f
                const Eigen::MatrixXd &friction_jacobi = ct.friction.jacobi;
                J.block(begin_index, 0, 2 * contact_num, dof) = friction_jacobi;
                // Utils::println("J_f={}", J.block(begin_index, 0, 2 * contact_num, dof));
                Eigen::VectorXd friction_r(2 * contact_num);
                // calculate scale factor r for friction constraint
                Eigen::MatrixXd friction_precompute = friction_jacobi * inverse_M * friction_jacobi.transpose();
                for (int j = 0; j < 2 * contact_num; ++j) {
                    friction_r(j) = delta_t * friction_precompute(j, j);
                }
                Utils::println("friction_r={}", friction_r);
                // friction W
                Eigen::MatrixXd W(2 * contact_num, 2 * contact_num);
                W.setZero();
                double epsilon = 1e-10;
                Eigen::VectorXd lambda_f = lambda[i].segment(begin_index, 2 * contact_num);
                // Utils::println("lambda_f={}", lambda_f);
                Eigen::VectorXd w_ii =
                    FischerBurmeister::evalfrictionW(friction_jacobi * gv[i], lambda_f, ct.mu, lambda_n, friction_r);
                // Utils::println("w_ii={}", w_ii);
                for (int j = 0; j < contact_num; ++j) {
                    if (ct.mu(j) * lambda_n(j) > epsilon) {
                        W.block(2 * j, 2 * j, 2, 2) = Eigen::Matrix2d::Identity() * w_ii(j);
                    } else {
                        W.block(2 * j, 2 * j, 2, 2).setIdentity();
                    }
                }
                // Utils::println("W={}", W);
                // friction C block
                C.block(begin_index, col_index, 2 * contact_num, 2 * contact_num) = W / delta_t;
                // friction h block
                h.segment(begin_index, 2 * contact_num) = friction_jacobi * gv[i] + W * lambda_f;
                // for (int j = 0; j < lambda_n.size(); ++j) {
                //     // zero friction if no contact
                //     if (lambda_n(j) < 0) {
                //         J.block(begin_index + 2 * j, 0, 2, dof).setZero();
                //         C.block(begin_index + 2 * j, col_index + 2 * j, 2, 2).setZero();
                //         h.segment(begin_index + 2 * j, 2).setZero();
                //     }
                // }
                begin_index += 2 * contact_num;
                col_index += 2 * contact_num;
            } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
                // place holder here
                JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
                int limit_num = jt.paramNum();
                Eigen::VectorXd g_q(limit_num);
                for (int j = 0; j < limit_num; ++j) {
                    auto [val, Jl] = getLimitParam(delta_t, q[0], limit_params[j]);
                    Utils::println("val={}", val);
                    g_q(j) = val;
                    jt.jacobi.block(j, 0, 1, dof) = Jl;
                }
                Eigen::VectorXd lambda_l = lambda[i].segment(begin_index, limit_num);
                // gradient = contact_jacobi, f_n = contact_jacobi^T * lambda_n
                const Eigen::MatrixXd &limit_jacobi = jt.jacobi;
                Eigen::VectorXd limit_r(limit_num);
                // calculate scale factor r for unilateral constraint (here is contact, of course include joint limit)
                Eigen::MatrixXd limit_precompute = limit_jacobi * inverse_M * limit_jacobi.transpose();
                for (int j = 0; j < limit_num; ++j) {
                    limit_r(j) = (delta_t * delta_t) * limit_precompute(j, j);
                }
                Utils::println("limit_r={}", limit_r);
                // J_n = partial_phi / partial_q
                J.block(begin_index, 0, limit_num, dof) =
                    FischerBurmeister::contactPartialQ(g_q, lambda_l, limit_jacobi, limit_r);
                Eigen::MatrixXd S(limit_num, limit_num);
                S.setZero();
                Eigen::VectorXd s_ii = FischerBurmeister::contactPartialLambda(g_q, lambda_l, limit_r);
                // Utils::println("sii={}", s_ii);
                for (int j = 0; j < limit_num; ++j) {
                    S(j, j) = s_ii(j);
                }
                // Utils::println("S={}", S);
                // contact C block
                C.block(begin_index, col_index, limit_num, limit_num) = S / (delta_t * delta_t);
                h.segment(begin_index, limit_num) =
                    FischerBurmeister::eval(g_q, lambda[i].segment(begin_index, limit_num), limit_r) / delta_t;
                begin_index += limit_num;
                col_index += limit_num;
            }
        }
        // Utils::println("C={}", C);
        // Utils::println("J={}", J);
        Eigen::VectorXd gv_minus_flow = gv_minus + delta_t * inverse_M * f;
        Eigen::VectorXd g = M * (gv[i] - gv_minus_flow) - delta_t * J.transpose() * lambda[i];
        // Utils::println("g={}", g);
        // Utils::println("h={}", h);
        // if ((g.norm() < 1e-3 && h.norm() < 1e-3)) {
        //     Utils::println("1 iteration number={}", i);
        //     break;
        // }
        // if (i > 0) {
        //     const Eigen::VectorXd &g_cur = g;
        //     Eigen::VectorXd delta_gv = gv[i] - gv[i - 1];
        //     for (int k = 0; k < dof; ++k) {
        //         double ck = -(g_cur(k) - g_prev(k) + (M * delta_gv)(k)) / (delta_gv(k));
        //         // Utils::println("k={}, ck={}", k, ck);
        //         H(k, k) -= std::min(0.0, ck);
        //     }
        // }
        g_prev = g;
        Eigen::MatrixXd H_inv = H.inverse();
        Eigen::VectorXd b = (J * H_inv * g - h) / delta_t;
        // Utils::println("b={}", b);
        double t = 0.25;
        Eigen::MatrixXd regulization_term = Eigen::MatrixXd::Zero(constraint_num, constraint_num);
        regulization_term.diagonal().setConstant(1e-6);
        Eigen::MatrixXd left_term = J * H_inv * J.transpose() + C;
        // Eigen::VectorXd delta_lambda = (left_term + regulization_term).lu().solve(b);
        Eigen::VectorXd delta_lambda = (left_term + regulization_term).fullPivLu().solve(b);
        Eigen::VectorXd delta_q_dot = H_inv * (J.transpose() * delta_lambda * delta_t - g);
        // Utils::println("result={}", (left_term + regulization_term) * delta_lambda);
        Utils::println("delta_lambda={}", delta_lambda.transpose());
        // Utils::println("delta_q_dot={}", delta_q_dot.transpose());
        //  lambda[i + 1] = lambda[i] + t * delta_lambda;
        //   q_dot[i + 1] = q_dot[i] + t * delta_q_dot;
        //       q[i + 1] = q[0] + delta_t * q_dot[i + 1];
        lambda.emplace_back(lambda[i] + t * delta_lambda);
        // Utils::println("lambda={}", lambda.back());
        gv.emplace_back(gv[i] + t * delta_q_dot);
        // gv is in local frame, we need to get q in rest frame
        auto [next_local_gv, next_q] = integration(q[0], gv_minus, gv[i + 1], delta_t);
        local_gv = next_local_gv;
        q.emplace_back(next_q);
        Utils::println("lambda={}", lambda.back().transpose());
        Utils::println("q={}", q.back().transpose());
        // if step is small, break
        if ((delta_lambda.norm() < 1e-2 && delta_q_dot.norm() < 1e-2) || (i == 200)) {
            Utils::println("iteration number={}", i);
            break;
        }
    }
    // Utils::println("lambda={}", lambda.back());
    Utils::println("q={}", q.back());
    Utils::println("gv={}", local_gv);
    return {q.back(), local_gv};
    // return {generalized_position + delta_t * q_dot.back(), q_dot.back()};
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> ConstraintSystem::integration(const Eigen::VectorXd &q_minus,
                                                                          const Eigen::VectorXd &gv_minus,
                                                                          const Eigen::VectorXd &next_step_gv,
                                                                          double delta_t) {
    std::pair<Eigen::VectorXd, Eigen::VectorXd> next_step(next_step_gv, q_minus);
    for (auto &obj : objects) {
        const StateRange &state_range = state_ranges[obj.first];
        const StateRange &config_state_range = config_state_ranges[obj.first];
        // set spatial velocity and jacobi
        if (auto multibody = dynamic_cast<MultiBody *>(obj.second.material)) {
            auto [next_gv, next_config] = multibody->integration(q_minus, gv_minus, next_step_gv - gv_minus, delta_t);
            next_step.first.segment(state_range.start, state_range.size) = next_gv;
            next_step.second.segment(config_state_range.start, config_state_range.size) = next_config;
        } else if (auto rigidbody = dynamic_cast<RigidBody *>(obj.second.material)) {
            auto [next_gv, next_config] = rigidbody->integration(q_minus, gv_minus, next_step_gv - gv_minus, delta_t);
            next_step.first.segment(state_range.start, state_range.size) = next_gv;
            next_step.second.segment(config_state_range.start, config_state_range.size) = next_config;
        } else {
            next_step.second.segment(config_state_range.start, config_state_range.size) +=
                delta_t * next_step_gv.segment(state_range.start, state_range.size);
        }
    }
    return next_step;
}

std::tuple<double, Eigen::MatrixXd, Eigen::MatrixXd> ConstraintSystem::getContactParam(const ContactParam &param) {
    auto cld_result = param.collider_pair.collider_a.collisionDetection(param.collider_pair.collider_b);
    Eigen::MatrixXd contact_jacobi(1, dof);
    contact_jacobi.setZero();
    Eigen::MatrixXd friction_jacobi(2, dof);
    friction_jacobi.setZero();

    SpatialVectord normal(SpatialVectord::Zero());
    normal.segment<3>(3) = param.normal;

    Eigen::Matrix<double, 6, 2> tangent(Eigen::Matrix<double, 6, 2>::Zero());
    tangent.block<3, 1>(3, 0) = param.tangent;
    tangent.block<3, 1>(3, 1) = param.bitangent;
    if (Jacobi.count(param.obj_a)) {
        // if not freeze
        SpatialTransform<float> helper_a(param.obj_a->parentFrame(), Utils::Frame3f(cld_result.witness_a));
        SpatialMatrixd X_a = helper_a.motionSpatialTransformAtoB().cast<double>();
        contact_jacobi = normal.transpose() * X_a * Jacobi[param.obj_a] * transform;
        friction_jacobi = tangent.transpose() * X_a * Jacobi[param.obj_a] * transform;
        Utils::println("obj name={}", param.obj_a->name());
        // Utils::println("witness={}", cld_result.witness_a);
        // Utils::println("Xa={}", X_a);
        // Utils::println("Jacobi={}", Jacobi[param.obj_a]);
    }
    if (Jacobi.count(param.obj_b)) {
        SpatialTransform<float> helper_b(param.obj_b->parentFrame(), Utils::Frame3f(cld_result.witness_b));
        SpatialMatrixd X_b = helper_b.motionSpatialTransformAtoB().cast<double>();
        contact_jacobi -= normal.transpose() * X_b * Jacobi[param.obj_b] * transform;
        friction_jacobi -= tangent.transpose() * X_b * Jacobi[param.obj_b] * transform;
    }
    // Utils::println("Jn={}", contact_jacobi);
    // Utils::println("Jf={}", friction_jacobi);
    return {cld_result.distance, contact_jacobi, friction_jacobi};
}

std::tuple<double, Eigen::MatrixXd> ConstraintSystem::getLimitParam(double h, const Eigen::VectorXd &q_minus,
                                                                    const LimitParam &param) {
    Eigen::MatrixXd limit_jacobi;
    const StateRange &config_state_range = config_state_ranges[param.link];
    const StateRange &state_range = state_ranges[param.link];
    double config = configuration(config_state_range.start);
    double g_q = (param.limit.upper - config) * (config - param.limit.lower);
    // g = (q_minus + h*s*G*gv - q_lower)(q_upper - q_minus-h*s*G*gv)
    //   = (ql + h*s*G*gv)(qu - h*s*G*gv)
    // qu - ql = q_upper-q_minus-q_minus+q_lower
    // partial(g)/partial(gv)= (qu-ql)(h*s*G)-2*h*h*s*G*gv
    // (upper+lower) * q(k) + c - q(k)^2
    // partial(g_q)/partial_gv= (upper+lower) - 2*q
    Eigen::VectorXd select_vector(config_length);
    select_vector.setZero();
    select_vector(config_state_range.start) = 1;
    /// FIXME: G is not consider quaternion factor
    Eigen::MatrixXd G(config_length, dof);
    G.setZero();
    G.block(4, 3, dof - 3, dof - 3).setIdentity();
    Eigen::VectorXd SG = select_vector.transpose() * G;
    Eigen::VectorXd SG_mat = SG.transpose() * SG;
    limit_jacobi = (param.limit.upper + param.limit.lower - 2 * q_minus(config_state_range.start)) * SG -
                   h * (SG_mat + SG_mat.transpose()) * generalized_velocity;
    Utils::println("Jl={}", limit_jacobi);
    return {g_q, limit_jacobi};
}

void ConstraintSystem::findConstraints() {
    if (!collision_pairs.size()) {
        // no collision
        return;
    }
    contact_params.clear();
    for (auto &collision : collision_pairs) {
        // a from b
        Object *obj_a = collision.sub_obj_a;
        Object *obj_b = collision.sub_obj_b;
        Utils::println("obj a={}, obj b={}", obj_a->name(), obj_b->name());
        for (auto &result : collision.results) {
            Eigen::Vector3f contact_point = result.second.contact->contact_point;
            Utils::Frame3f contact_frame(contact_point, Eigen::Matrix3f::Identity());
            Utils::println("contact point={}", contact_point);
            // the contact direction of normal is pointing from b to a
            Eigen::Vector3f normal = result.second.contact->normal;
            auto [t, b] = Geometry::getOrthogonalVectors<float, 3>(normal);
            Utils::println("normal={}, tangent={}, bitangent={}", normal.transpose(), t.transpose(), b.transpose());

            ContactParam param;
            param.collider_pair = result.first;
            param.obj_a = obj_a;
            param.obj_b = obj_b;
            param.normal = normal.cast<double>();
            param.tangent = t.cast<double>();
            param.bitangent = b.cast<double>();
            contact_params.emplace_back(std::move(param));
        }
    }

    int contact_num = contact_params.size();
    if (!contact_num)
        return;
    ContactFrictionConstraint constraint;
    constraint.contact.lambda.resize(contact_num);
    constraint.contact.jacobi.resize(contact_num, dof);
    constraint.contact.normal.resize(contact_num, 6);

    constraint.friction.lambda.resize(2 * contact_num);
    constraint.friction.jacobi.resize(2 * contact_num, dof);
    constraint.friction.tangent.resize(2 * contact_num, 6);
    constraint.mu.resize(contact_num);

    for (int i = 0; i < contact_num; ++i) {
        auto &param = contact_params[i];
        SpatialVectord normal(SpatialVectord::Zero());
        normal.segment<3>(3) = param.normal;

        Eigen::Matrix<double, 6, 2> tangent(Eigen::Matrix<double, 6, 2>::Zero());
        tangent.block<3, 1>(3, 0) = param.tangent;
        tangent.block<3, 1>(3, 1) = param.bitangent;
        // force on obj_a: n*lambda, force on obj_b: -n*lambda
        // torque_a = [r_ax]*(E_a^T * n)*lambda
        // torque_b = -[r_bx]*(E_b^T * n)*lambda
        // tau_a = J_a^T * [torque_a] =  J_a^T * [E_a^T  [r_ax]E_a^T] [0] * lambda
        //                 [force_a ]            [  0       E_a^T   ] [n]
        // tau_b = -J_b^T * [torque_b] = -J_b^T * [E_b^T  [r_bx]E_b^T] [0] * lambda
        //                  [force_b ]            [  0       E_b^T   ] [n]
        // tau = tau_a + tau_b
        // tau = gradient^T * lambda
        // gradient = normal^T * (X_a * J_a - X_b * J_b)

        // [E_a^T [rx]E_a^T] [0    0  ] [0]= [0   [rx]E_a*E_a][0] = []
        // [  0      E_a^T ] [0  E_a^T] [n]  [0    E_a*E_a   ][n]
        constraint.contact.normal.block(i, 0, 1, 6) = normal.transpose();
        constraint.friction.tangent.block(2 * i, 0, 2, 6) = tangent.transpose();
        // set mu
        constraint.mu(i) = 0.5;
    }
    constraints.appendConstraint<ContactFrictionConstraint>(constraint);
    // joint limit constraint
    for (auto &obj : objects) {
        if (auto multibody = dynamic_cast<MultiBody *>(obj.second.material)) {
            auto skeleton = multibody->skeleton();
            int link_num = skeleton->getLinks().size();
            for (int jid = 1; jid < link_num; ++jid) {
                auto link = skeleton->getLink(jid);
                const StateRange &config_state_range = config_state_ranges[link.get()];
                auto joint = skeleton->getJoint(jid);
                if (auto rj = std::dynamic_pointer_cast<Kinematics::RevolauteJoint>(joint)) {
                    if (rj->limit().hasLowerUpperLimit()) {
                        Kinematics::JointLimit &limit = rj->limit();
                        double radian = configuration(config_state_range.start);
                        if ((radian <= limit.lower) || (radian >= limit.upper)) {
                            Utils::println("joint name={}, q={}", joint->name(), radian);
                            Utils::println("lower={}, upper={}", limit.lower, limit.upper);
                            LimitParam param;
                            param.link = link.get();
                            param.limit = limit;
                            limit_params.emplace_back(std::move(param));
                        }
                    }
                } else if (auto pj = std::dynamic_pointer_cast<Kinematics::PrismaticJoint>(joint)) {
                    Kinematics::JointLimit &limit = rj->limit();
                    double radian = configuration(config_state_range.start);
                    if ((radian <= limit.lower) || (radian >= limit.upper)) {
                        LimitParam param;
                        param.link = link.get();
                        param.limit = limit;
                        limit_params.emplace_back(std::move(param));
                    }
                }
            }
        }
    }
    int limit_num = limit_params.size();
    if (!limit_num)
        return;
    JointLimitConstraint limit_constraint;
    limit_constraint.jacobi.resize(limit_num, dof);
    limit_constraint.lambda.resize(limit_num);

    // constraints.appendConstraint<JointLimitConstraint>(limit_constraint);
}

Eigen::MatrixXd getJacobian(Object *obj, PhysicsMaterial *material) {
    Eigen::MatrixXd jacobian;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        jacobian = Eigen::Matrix<double, 6, 3>::Zero();
        jacobian.block(3, 0, 3, 3) = Eigen::Matrix3d::Identity();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        jacobian = Eigen::Matrix<double, 6, 6>::Identity();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        jacobian = multibody->jacobian(dynamic_cast<Kinematics::Link *>(obj)->link_id);
    }
    return jacobian;
}

Eigen::MatrixXd getInertiaTerm(PhysicsMaterial *material) {
    Eigen::MatrixXd inertia;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        inertia = particle->mass() * Eigen::Matrix3d::Identity();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        inertia = rigid_body->inertiaTerm();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        inertia = multibody->inertiaTerm();
    }
    return inertia;
}

Eigen::VectorXd getCTerm(PhysicsMaterial *material) {
    Eigen::VectorXd C;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        C = Eigen::Vector3d::Zero();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        C = rigid_body->CTerm();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        C = multibody->CTerm();
    }
    return C;
}

Eigen::VectorXd getConfiguration(PhysicsMaterial *material) {
    Eigen::VectorXd configuration;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        configuration = particle->position();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        configuration = rigid_body->configuration();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        configuration = multibody->configurationState();
    }
    return configuration;
}

Eigen::VectorXd getGeneralizedVelocity(PhysicsMaterial *material) {
    Eigen::VectorXd generalized_velocity;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        generalized_velocity = particle->velocity();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        generalized_velocity = rigid_body->velocity();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        generalized_velocity = multibody->generalizedVelocity();
    }
    return generalized_velocity;
}

Eigen::VectorXd getGeneralizedForce(PhysicsMaterial *material) {
    Eigen::VectorXd generalized_force;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        generalized_force = particle->force();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        generalized_force = rigid_body->force();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        generalized_force = multibody->generalizedForce();
    }
    return generalized_force;
}

void ConstraintSystem::updateCurrentState() {
    // update current state (X, Jacobi, M_term, C_term)
    inertia_term.resize(dof, dof);
    C_term.resize(dof);
    configuration.resize(config_length);
    generalized_velocity.resize(dof);
    generalized_force.resize(dof);
    for (auto &obj : objects) {
        obj.second.material->updateCurrentState();
        const StateRange &state_range = state_ranges[obj.first];
        const StateRange &config_state_range = config_state_ranges[obj.first];
        // set spatial velocity and jacobi
        for (auto &sub_obj : obj.second.objects) {
            Jacobi[sub_obj].resize(6, dof);
            Eigen::MatrixXd jacobi = getJacobian(sub_obj, obj.second.material);
            int obj_dof = jacobi.cols();
            Jacobi[sub_obj].block(0, state_range.start, 6, obj_dof) = jacobi;
        }
        inertia_term.block(state_range.start, state_range.start, state_range.size, state_range.size) =
            getInertiaTerm(obj.second.material);
        C_term.segment(state_range.start, state_range.size) = getCTerm(obj.second.material);
        generalized_velocity.segment(state_range.start, state_range.size) = getGeneralizedVelocity(obj.second.material);
        generalized_force.segment(state_range.start, state_range.size) = getGeneralizedForce(obj.second.material);

        configuration.segment(config_state_range.start, config_state_range.size) =
            getConfiguration(obj.second.material);
    }
    // Utils::println("M={}", inertia_term);
    // Utils::println("C={}", C_term);
}

void ConstraintSystem::updateConfiguration(const Eigen::VectorXd &gv, const Eigen::VectorXd &q) {
    for (auto &obj : objects) {
        const StateRange &state_range = state_ranges[obj.first];
        const StateRange &config_state_range = config_state_ranges[obj.first];
        PhysicsMaterial *material = obj.second.material;
        if (auto particle = dynamic_cast<Particle *>(material)) {
            particle->updateConfiguration(gv.segment(state_range.start, state_range.size),
                                          q.segment(config_state_range.start, config_state_range.size));
        } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
            rigid_body->updateConfiguration(gv.segment(state_range.start, state_range.size),
                                            q.segment(config_state_range.start, config_state_range.size));
        } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
            multibody->updateConfiguration(gv.segment(state_range.start, state_range.size),
                                           q.segment(config_state_range.start, config_state_range.size));
        }
    }
}

void ConstraintSystem::step(double delta_t) {
    // update current state (X, Jacobi, M_term, C_term)
    updateCurrentState();
    // add contraints for solver
    findConstraints();
    // handle constraints
    if (constraints.size()) {
        auto [next_q, next_gv] = nonsmoothNewton(delta_t);
        configuration = next_q;
        generalized_velocity = next_gv;
        constraints.clear();
        updateConfiguration(next_gv, next_q);
    } else {
        // update next state when no collision
        for (auto &obj : objects) {
            obj.second.material->step(delta_t);
        }
    }
}

void SimulationCluster::addObject(Geometry::Primitive *prim, const PhysicsObject &object) {
    // make sure no duplicate
    if (exist(prim))
        return;
    if (object.freeze) {
        // freeze but collidable object should not add to state vector
        objects[prim] = object;
        return;
    }
    /// TODO: add other material to constraint system, now only support particle, rigid body and multibody
    if (auto rigid_body = dynamic_cast<Particle *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, 3};
        system.config_state_ranges[prim] = ConstraintSystem::StateRange{system.config_length, 3};
        system.dof += 3;
        system.config_length += 3;
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, 6};
        // quaternion(4) and displacecment(3), total 7 state
        system.config_state_ranges[prim] = ConstraintSystem::StateRange{system.config_length, 7};
        system.dof += 6;
        system.config_length += 7;
    } else if (auto multibody = dynamic_cast<MultiBody *>(object.material)) {
        system.objects[prim] = object;
        int dof = multibody->skeleton()->degreeOfFreedom();
        int config_len = multibody->skeleton()->configLength();
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, dof};
        system.config_state_ranges[prim] = ConstraintSystem::StateRange{system.config_length, config_len};
        // update state range in multibody
        int joint_num = multibody->skeleton()->getJoints().size();
        for (int i = 1; i <= joint_num; ++i) {
            auto &joint = multibody->skeleton()->getJoint(i);
            auto &link = multibody->skeleton()->getLink(i);
            system.state_ranges[link.get()] = ConstraintSystem::StateRange{system.dof, joint->degreeOfFreedom()};
            system.config_state_ranges[link.get()] =
                ConstraintSystem::StateRange{system.config_length, joint->configLength()};

            system.dof += joint->degreeOfFreedom();
            system.config_length += joint->configLength();
        }
    } else {
        // cloth, fluid, elastic and etc.
        objects[prim] = object;
    }
}

void SimulationCluster::addCollision(const ObjectCollision &collision) {
    system.collision_pairs.emplace_back(collision);
}

bool SimulationCluster::exist(Geometry::Primitive *prim) const {
    return system.objects.count(prim) || objects.count(prim);
}

void SimulationCluster::step(double delta_t) {
    // update current state
    system.step(delta_t);

    // step for other materials
    for (auto &free_obj : objects) {
        if (!free_obj.second.freeze)
            free_obj.second.material->step(delta_t);
    }
}

void PhysicsSimulator::bindScene(Scene *scene) {
    for (auto &group : scene->getObjectGroups()) {
        addObjectGroup(group.get());
    }
    for (auto &object : scene->getObjects()) {
        addObject(object.get());
    }
    /// TODO: monitor scene add/remove object
}

void PhysicsSimulator::addObject(Object *obj) {
    // have physics material and not in any obj_group
    if (obj->physicsMaterial()) {
        if (collision_system.addObject(obj)) {
            std::unordered_set<Object *> sub_objs;
            sub_objs.insert(obj);
            phyx_object_map[obj] = PhysicsObject{obj->physicsMaterial(), std::move(sub_objs), obj->freeze()};
        }
    }
}

void PhysicsSimulator::addObjectGroup(ObjectGroup *obj_group) {
    // have physics material and don't repeat add
    if (obj_group->physicsMaterial()) {
        if (collision_system.addObjectGroup(obj_group)) {
            phyx_object_map[obj_group].freeze = obj_group->freeze();
            std::unordered_set<Object *> sub_objs;
            for (auto &obj : obj_group->objects()) {
                if (obj->physicsMaterial()) {
                    sub_objs.insert(obj.get());
                }
            }
            phyx_object_map[obj_group] =
                PhysicsObject{obj_group->physicsMaterial(), std::move(sub_objs), obj_group->freeze()};
        }
    }
}

void PhysicsSimulator::unbindScene(Scene *scene) {
    // for (auto &object: scene->getObjects()) {
    //     removeObject(object.get());
    // }
    // TODO: connect scene RemoveObjectEvent to remove object to simulator
    // connect<RemoveObjectEvent>(scene, this, [](const RemoveObjectEvent &event) {
    //     removeObject(event.objects);
    // });
}

void PhysicsSimulator::advance(float total_time) {
    float ts = 0;
    while (ts < total_time) {
        auto prev = std::chrono::steady_clock::now();
        update();
        auto after = std::chrono::steady_clock::now();
        auto ms_prev = std::chrono::duration_cast<std::chrono::milliseconds>(prev.time_since_epoch());
        auto ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
        while (ms_after.count() - ms_prev.count() < _time_step) {
            after = std::chrono::steady_clock::now();
            ms_after = std::chrono::duration_cast<std::chrono::milliseconds>(after.time_since_epoch());
        }
        ts += _time_step;
    }
}

void PhysicsSimulator::collisionDetection() {
    clusters.clear();
    std::unordered_set<Geometry::Primitive *> already_in_clusters;
    for (auto &collision : collision_system.collisionDetection()) {
        // have collision
        if (collision.results.size()) {
            bool find_cluster = false;
            for (auto &cluster : clusters) {
                if (cluster.exist(collision.obj_a) || cluster.exist(collision.obj_b)) {
                    cluster.addObject(collision.obj_a, phyx_object_map[collision.obj_a]);
                    cluster.addObject(collision.obj_b, phyx_object_map[collision.obj_b]);
                    cluster.addCollision(collision);
                    already_in_clusters.insert(collision.obj_a);
                    already_in_clusters.insert(collision.obj_b);
                    find_cluster = true;
                    break;
                }
            }
            if (!find_cluster) {
                // create new cluster
                auto &cluster = clusters.emplace_back();
                cluster.addObject(collision.obj_a, phyx_object_map[collision.obj_a]);
                cluster.addObject(collision.obj_b, phyx_object_map[collision.obj_b]);
                cluster.addCollision(collision);
                already_in_clusters.insert(collision.obj_a);
                already_in_clusters.insert(collision.obj_b);
            }
        }
    }
    // add remain object to clusters
    for (auto &obj : phyx_object_map) {
        if (!already_in_clusters.count(obj.first)) {
            auto &cluster = clusters.emplace_back();
            cluster.addObject(obj.first, obj.second);
        }
    }
}

void PhysicsSimulator::update() {
    auto t1 = std::chrono::high_resolution_clock::now();
    collisionDetection();
    // parallel here
    // Parallel::parallelFor(0, clusters.size(), [this](size_t i) {
    //     clusters[i].step(_time_step / 1000.0);
    // });
    Utils::println("cluster num={}", clusters.size());
    for (auto &cluster : clusters) {
        cluster.step(_time_step / 1000.0);
    }
    auto t2 = std::chrono::high_resolution_clock::now();
    Utils::println("step time={}", (t2 - t1).count());
}

} // namespace PhysicsEngine
} // namespace Vernon