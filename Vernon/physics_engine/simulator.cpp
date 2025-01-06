#include "simulator.h"
#include "geometry/common/common.hpp"
#include "logger/logger.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

Eigen::MatrixXd ConstraintSystem::calcInertiaTerm(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) const {
    Eigen::MatrixXd M(dof, dof);
    M.setZero();
    for (auto &object : objects) {
        PhysicsMaterial *material = object.second.material;
        const StateRange &state_range = state_ranges.at(object.first);
        if (auto *particle = dynamic_cast<Particle *>(material)) {
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                particle->mass() * Eigen::Matrix3d::Identity();
        } else if (auto *rigid = dynamic_cast<RigidBody *>(material)) {
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                rigid->calcInertiaTerm(q.segment(state_range.start, state_range.size));
        } else if (auto *multibody = dynamic_cast<MultiBody *>(material)) {
            Eigen::VectorXd q_dot_dot(state_range.size);
            q_dot_dot.setZero();
            auto ik_result = multibody->inverseKinematics(q_dot_dot, q_dot.segment(state_range.start, state_range.size),
                                                          q.segment(state_range.start, state_range.size));
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                multibody->calcInertiaTerm(ik_result.X, ik_result.joint_param);
        }
    }
    return M;
}

// double lineSearch(double alpha = 0.1, double beta = 0.5, double t = 1.0) {
//     // Backtracking until the Armijo condition is satisfied
//     while (f(x + t * delta_x).squaredNorm() > normFx + alpha * t * (f(x).transpose() * delta_x)) {
//         t *= beta; // Reduce step size
//     }
//     return 0.1;
// }

Eigen::VectorXd ConstraintSystem::nonsmoothNewton(double delta_t) {
    size_t constraint_num = constraints.constraintNum([](auto &constraint) -> size_t {
        if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
            const ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
            return ct.paramNum();
        } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
            const JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
            return jt.lowerLimitNum() + jt.upperLimitNum();
        }
        return 0;
    });
    // result vectors
    std::vector<Eigen::VectorXd> lambda(1, Eigen::VectorXd(constraint_num));
    std::vector<Eigen::VectorXd> q_dot(1, Eigen::VectorXd(dof));
    std::vector<Eigen::VectorXd> q(1, Eigen::VectorXd(dof));
    lambda[0].setZero();
    q_dot[0].setZero();
    q[0].setZero();
    q[0] = generalized_position;

    Eigen::VectorXd q_dot_minus = generalized_velocity;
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
    int i = 0;
    Eigen::VectorXd g_prev;
    bool converge = false;
    while (!converge) {
        // for (int i = 0; i < newton_iters - 1; ++i) {
        Eigen::MatrixXd M = calcInertiaTerm(q_dot[i], q[i]);
        Eigen::MatrixXd inverse_M = M.inverse();
        // Utils::println("M={}", M);
        // Utils::println("inverse_M={}", inverse_M);
        Eigen::MatrixXd H = M;
        // double r = 1;
        Eigen::MatrixXd J(constraint_num, dof);
        Eigen::MatrixXd C(constraint_num, constraint_num);
        Eigen::VectorXd h(constraint_num);

        int begin_index = 0;
        int col_index = 0;
        for (auto &constraint : constraints) {
            if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
                ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
                size_t contact_num = ct.contactNum();
                // contact jacobi block
                int contact_begin_index = begin_index;
                /// TODO: calculate collider distance each step

                Object *obj_a = collision_pairs[0].obj_a;
                Object *obj_b = collision_pairs[0].obj_b;
                updateConfiguration(q_dot[i], q[i]);
                updateCurrentState();
                // Utils::println("inertia term={}", inertia_term);
                double min_dist = std::numeric_limits<double>::max();
                Eigen::Vector3f witness_pos;
                for (auto &result : obj_a->colliders().collisionDetection(obj_b->colliders())) {
                    min_dist = (result.distance < min_dist) ? result.distance : min_dist;
                    witness_pos = result.witness_a;
                }
                Utils::Frame3f contact_frame(witness_pos);
                SpatialTransform<float> helper_a(obj_a->parentFrame(), contact_frame);
                SpatialMatrixd X_a = helper_a.motionSpatialTransformAtoB().cast<double>();
                ct.contact.jacobi = ct.contact.normal * X_a * Jacobi[obj_a];
                ct.friction.jacobi = ct.friction.tangent * X_a * Jacobi[obj_a];

                // Utils::println("min dist={}", min_dist);
                Eigen::VectorXd C_n(contact_num);
                C_n.setConstant(min_dist);
                Eigen::VectorXd lambda_n = lambda[i].segment(begin_index, contact_num);
                // gradient = contact_jacobi, f_n = contact_jacobi^T * lambda_n
                const Eigen::MatrixXd &contact_jacobi = ct.contact.jacobi;
                Eigen::VectorXd contact_r(contact_num);
                // calculate scale factor r for unilateral constraint (here is contact, of course include joint limit)
                Eigen::MatrixXd contact_precompute = contact_jacobi * inverse_M * contact_jacobi.transpose();
                for (int j = 0; j < contact_num; ++j) {
                    contact_r(j) = (delta_t * delta_t) * contact_precompute(j, j);
                }
                // contact_r.setConstant(1);
                // Utils::println("contact_r={}", contact_r);
                // J_n = partial_phi / partial_q
                J.block(begin_index, 0, contact_num, dof) =
                    MinimumMap::contactPartialQ(C_n, lambda_n, contact_jacobi, contact_r);
                // Utils::println("J_n={}", J.block(begin_index, 0, contact_num, DoF));
                Eigen::MatrixXd S(contact_num, contact_num);
                S.setZero();
                Eigen::VectorXd s_ii = MinimumMap::contactPartialLambda(C_n, lambda_n, contact_r);
                // Utils::println("sii={}", s_ii);
                for (int j = 0; j < contact_num; ++j) {
                    S(j, j) = s_ii(j);
                }
                // Utils::println("S={}", S);
                // contact C block
                C.block(begin_index, col_index, contact_num, contact_num) = S / (delta_t * delta_t);
                h.segment(begin_index, contact_num) =
                    MinimumMap::eval(C_n, lambda[i].segment(begin_index, contact_num), contact_r) / delta_t;

                begin_index += contact_num;
                col_index += contact_num;
                // friction jacobi block, D^T = friction_jacobi, f_f = friction_jacobi^T*lambda_f
                const Eigen::MatrixXd &friction_jacobi = ct.friction.jacobi;
                J.block(begin_index, 0, 2 * contact_num, dof) = friction_jacobi;
                // Utils::println("J_f={}", J.block(begin_index, 0, 2 * contact_num, DoF));
                Eigen::VectorXd friction_r(2 * contact_num);
                // calculate scale factor r for friction constraint
                Eigen::MatrixXd friction_precompute = friction_jacobi * inverse_M * friction_jacobi.transpose();
                for (int j = 0; j < 2 * contact_num; ++j) {
                    friction_r(j) = delta_t * friction_precompute(j, j);
                }
                // friction_r(0) = 0.25;
                // friction_r.setOnes();
                // Utils::println("friction_r={}", friction_r);
                // friction W
                Eigen::MatrixXd W(2 * contact_num, 2 * contact_num);
                W.setZero();
                double epsilon = 1e-10;
                Eigen::VectorXd lambda_f = lambda[i].segment(begin_index, 2 * contact_num);
                // Utils::println("lambda_f={}", lambda_f);
                Eigen::VectorXd w_ii =
                    FischerBurmeister::evalfrictionW(friction_jacobi * q_dot[i], lambda_f, ct.mu, lambda_n, friction_r);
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
                h.segment(begin_index, 2 * contact_num) = friction_jacobi * q_dot[i] + W * lambda_f;
                begin_index += contact_num;
                col_index += 2 * contact_num;
            } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
                // place holder here
                JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
                if (jt.lowerLimitNum()) {
                    J.block(begin_index, 0, jt.lowerLimitNum(), dof) = jt.jacobi_lower;
                    begin_index += jt.lowerLimitNum();
                }
                if (jt.upperLimitNum()) {
                    J.block(begin_index, 0, jt.upperLimitNum(), dof) = jt.jacobi_upper;
                    begin_index += jt.upperLimitNum();
                }
            }
        }
        // Utils::println("C={}", C);
        // Utils::println("J={}", J);
        Eigen::VectorXd q_dot_flow = q_dot_minus + delta_t * inverse_M * f;
        Eigen::VectorXd g = M * (q_dot[i] - q_dot_flow) - delta_t * J.transpose() * lambda[i];
        // Utils::println("g={}", g);
        // Utils::println("h={}", h);

        if (i > 0) {
            const Eigen::VectorXd &g_cur = g;
            Eigen::VectorXd delta_q_dot = q_dot[i] - q_dot[i - 1];
            for (int k = 0; k < dof; ++k) {
                double ck = -(g_cur(k) - g_prev(k) + (M * delta_q_dot)(k)) / (delta_q_dot(k));
                H(k, k) -= std::min(0.0, ck);
            }
        }
        g_prev = g;
        // Utils::println("H={}", H);
        Eigen::MatrixXd H_inv = H.inverse();
        Eigen::VectorXd b = (J * H_inv * g - h) / delta_t;
        // Utils::println("b={}", b);
        double t = 0.25;
        Eigen::MatrixXd regulization_term(constraint_num, constraint_num);
        // regulization_term.setZero();
        // regulization_term.setIdentity();
        regulization_term = regulization_term * 1e-6;
        Eigen::MatrixXd left_term = J * H_inv * J.transpose() + C;
        // Utils::println("left term={}", left_term);
        Eigen::VectorXd delta_lambda = (left_term + regulization_term).lu().solve(b);
        Eigen::VectorXd delta_q_dot = H_inv * (J.transpose() * delta_lambda * delta_t - g);
        if (delta_lambda.squaredNorm() < 1e-4) {
            converge = true;
        }

        lambda.emplace_back(lambda[i] + t * delta_lambda);
        q_dot.emplace_back(q_dot[i] + t * delta_q_dot);
        q.emplace_back(q[0] + delta_t * q_dot[i + 1]);
        ++i;
        // q[i + 1] = q[0] + delta_t * q_dot[i + 1];
        // q[i + 1] = q[i];
        // q[i + 1] = q[i] + delta_t * q_dot[i + 1];
    }
    Utils::println("iteration number={}", i);
    Utils::println("lambda={}", lambda.back());
    generalized_velocity = q_dot.back();
    // return q[newton_iters - 1];
    return generalized_position + delta_t * generalized_velocity;
}
struct ContactParam {
    Object *obj_a{nullptr};
    Object *obj_b{nullptr};
    std::optional<SpatialMatrixd> X_a{std::nullopt};
    std::optional<SpatialMatrixd> X_b{std::nullopt};
    Eigen::Vector3d normal;
    Eigen::Vector3d tangent;
    Eigen::Vector3d bitangent;
};

void ConstraintSystem::findConstraints() {
    if (!collision_pairs.size()) {
        // no collision
        return;
    }

    // record param and see if there true collision
    std::vector<ContactParam> contact_params;
    for (auto &collision : collision_pairs) {
        // a from b
        Object *obj_a = collision.obj_a;
        Object *obj_b = collision.obj_b;
        for (auto &result : collision.results) {
            Eigen::Vector3f contact_point = result.contact->contact_point;
            Utils::Frame3f contact_frame(contact_point, Eigen::Matrix3f::Identity());
            Utils::println("contact point={}", contact_point);
            // the contact direction of normal is pointing from a to b, so flip here
            Eigen::Vector3f normal = result.contact->normal;
            auto [t, b] = Geometry::getOrthogonalVectors<float, 3>(normal);
            Utils::println("normal={}, tangent={}, bitangent={}", normal.transpose(), t.transpose(), b.transpose());

            ContactParam param;
            param.obj_a = obj_a;
            param.obj_b = obj_b;
            param.normal = normal.cast<double>();
            param.tangent = t.cast<double>();
            param.bitangent = b.cast<double>();

            SpatialVectord contact_normal(SpatialVectord::Zero());
            // velocity of obj_a on contact point
            MotionVectord velocity_a(MotionVectord::Zero());
            if (spatial_velocity.count(obj_a)) {
                // if not freeze
                SpatialTransform<float> helper_a(obj_a->parentFrame(), contact_frame);
                SpatialMatrixd X_a = helper_a.motionSpatialTransformAtoB().cast<double>();
                velocity_a = X_a * spatial_velocity[obj_a];
                param.X_a = X_a;
                // param.normal = obj_a->parentFrame().mapFromWorldToLocalVector(normal).cast<double>();
                // param.tangent = obj_a->parentFrame().mapFromWorldToLocalVector(t).cast<double>();
                // param.bitangent = obj_a->parentFrame().mapFromWorldToLocalVector(b).cast<double>();
            }
            // velocity of obj_b on contact point
            MotionVectord velocity_b(MotionVectord::Zero());
            if (spatial_velocity.count(obj_b)) {
                /// FIXME: if obj is link use parent frame (joint frame), otherwise it uses itself's frame
                // Utils::Frame3f frame_b(Eigen::Vector3f(0, 0, -2));
                SpatialTransform<float> helper_b(obj_b->frame(), contact_frame);
                SpatialMatrixd X_b = helper_b.motionSpatialTransformAtoB().cast<double>();
                velocity_b = X_b * spatial_velocity[obj_b];
                param.X_b = X_b;
            }
            contact_normal.segment<3>(3) = param.normal;
            // relative velocity in contact frame
            MotionVectord contact_v = velocity_a - velocity_b;
            double epsilon = 1e-8;
            // Utils::println("dot val={}", contact_v.dot(contact_normal));
            // if (contact_v.norm() > epsilon && contact_v.dot(contact_normal) > epsilon) {
            //     // velocity and normal is in the same direction which indicates it will detach soon
            //     Utils::println("v={}, will detach soon", contact_v);
            //     continue;
            // }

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
        Object *obj_a = param.obj_a;
        Object *obj_b = param.obj_b;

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
        if (param.X_a.has_value()) {
            // support force gradient
            constraint.contact.jacobi.block(i, 0, 1, dof) = normal.transpose() * param.X_a.value() * Jacobi[obj_a];
            // friction force gradient
            constraint.friction.jacobi.block(2 * i, 0, 2, dof) =
                tangent.transpose() * param.X_a.value() * Jacobi[obj_a];
            Utils::println("contact jacobi={}", constraint.contact.jacobi);
            Utils::println("friction jacobi={}", constraint.friction.jacobi);
        }
        if (param.X_b.has_value()) {
            // support force gradient
            constraint.contact.jacobi.block(i, 0, 1, dof) -= normal.transpose() * param.X_b.value() * Jacobi[obj_b];
            // friction force gradient
            constraint.friction.jacobi.block(2 * i, 0, 2, dof) -=
                tangent.transpose() * param.X_b.value() * Jacobi[obj_b];
        }
        constraint.contact.normal.block(i, 0, 1, 6) = normal.transpose();
        constraint.friction.tangent.block(2 * i, 0, 2, 6) = tangent.transpose();
        // set mu
        constraint.mu(i) = 0.5;
    }
    constraints.appendConstraint<ContactFrictionConstraint>(constraint);
}

MotionVectord getSpatialVelocity(Object *obj, PhysicsMaterial *material) {
    MotionVectord velocity(MotionVectord::Zero());
    if (auto particle = dynamic_cast<Particle *>(material)) {
        velocity.segment(3, 3) = particle->velocity();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        velocity.segment(0, 3) = rigid_body->angularVelocity();
        velocity.segment(3, 3) = rigid_body->linearVelocity();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        velocity = multibody->spatialVelocity(dynamic_cast<Kinematics::Link *>(obj)->link_id);
    }
    return velocity;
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

Eigen::VectorXd getGeneralizedPosition(PhysicsMaterial *material) {
    Eigen::VectorXd generalized_position;
    if (auto particle = dynamic_cast<Particle *>(material)) {
        generalized_position = particle->position();
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
        generalized_position = rigid_body->position();
    } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
        generalized_position = multibody->generalizedPosition();
    }
    return generalized_position;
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
    generalized_position.resize(dof);
    generalized_velocity.resize(dof);
    generalized_force.resize(dof);
    for (auto &obj : objects) {
        obj.second.material->updateCurrentState();
        StateRange &state_range = state_ranges[obj.first];
        // set spatial velocity and jacobi
        for (auto &sub_obj : obj.second.objects) {
            spatial_velocity[sub_obj] = getSpatialVelocity(sub_obj, obj.second.material);
            Jacobi[sub_obj].resize(6, dof);
            Eigen::MatrixXd jacobi = getJacobian(sub_obj, obj.second.material);
            int obj_dof = jacobi.cols();
            Jacobi[sub_obj].block(0, state_range.start, 6, obj_dof) = jacobi;
        }
        inertia_term.block(state_range.start, state_range.start, state_range.size, state_range.size) =
            getInertiaTerm(obj.second.material);
        C_term.segment(state_range.start, state_range.size) = getCTerm(obj.second.material);
        generalized_position.segment(state_range.start, state_range.size) = getGeneralizedPosition(obj.second.material);
        generalized_velocity.segment(state_range.start, state_range.size) = getGeneralizedVelocity(obj.second.material);
        generalized_force.segment(state_range.start, state_range.size) = getGeneralizedForce(obj.second.material);
    }
    // Utils::println("M={}", inertia_term);
    // Utils::println("C={}", C_term);
}

void ConstraintSystem::updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) {
    for (auto &obj : objects) {
        StateRange &state_range = state_ranges[obj.first];
        PhysicsMaterial *material = obj.second.material;
        if (auto particle = dynamic_cast<Particle *>(material)) {
            particle->updateConfiguration(q_dot.segment(state_range.start, state_range.size),
                                          q.segment(state_range.start, state_range.size));
        } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
            rigid_body->updateConfiguration(q_dot.segment(state_range.start, state_range.size),
                                            q.segment(state_range.start, state_range.size));
        } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
            multibody->updateConfiguration(q_dot.segment(state_range.start, state_range.size),
                                           q.segment(state_range.start, state_range.size));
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
        Eigen::VectorXd next_q = nonsmoothNewton(delta_t);
        generalized_position = next_q;
        constraints.clear();
        updateConfiguration(generalized_velocity, next_q);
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
    if (object.material->freeze()) {
        // freeze but collidable object should not add to state vector
        objects[prim] = object;
        return;
    }
    /// TODO: add other material to constraint system, now only support particle, rigid body and multibody
    if (auto rigid_body = dynamic_cast<Particle *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, 3};
        system.dof += 3;
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, 6};
        system.dof += 6;
    } else if (auto multibody = dynamic_cast<MultiBody *>(object.material)) {
        system.objects[prim] = object;
        int dof = multibody->skeleton()->degreeOfFreedom();
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.dof, dof};
        // update state range in multibody
        int joint_num = multibody->skeleton()->getJoints().size();
        for (int i = 1; i <= joint_num; ++i) {
            auto &joint = multibody->skeleton()->getJoint(i);
            auto &link = multibody->skeleton()->getLink(i);
            system.state_ranges[link.get()] = ConstraintSystem::StateRange{system.dof, joint->degreeOfFreedom()};
            system.dof += joint->degreeOfFreedom();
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
        if (!free_obj.second.material->freeze())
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
}

void PhysicsSimulator::addObject(Object *obj) {
    // have physics material and not in any obj_group
    if (obj->physicsMaterial() && obj->colliders().size() && !obj_in_groups.count(obj) && !objects.count(obj)) {
        objects[obj].material = obj->physicsMaterial();
        objects[obj].objects.insert(obj);
        spatial_hashing.addObject(obj);

        connect<Object::UpdateEvent>(
            obj, this, [obj, this](const Object::UpdateEvent &event) { spatial_hashing.updateObject(obj); });
    }
}

void PhysicsSimulator::addObjectGroup(ObjectGroup *obj_group) {
    // have physics material and don't repeat add
    if (obj_group->physicsMaterial() && !objects.count(obj_group)) {
        objects[obj_group].material = obj_group->physicsMaterial();
        for (auto &obj : obj_group->objects()) {
            if (obj->physicsMaterial() && obj->colliders().size()) {
                if (obj_in_groups.count(obj.get())) {
                    // if some objects already in group, remove from spatial hasing
                    spatial_hashing.removeObject(obj.get());
                    objects.erase(obj.get());
                }
                objects[obj_group].objects.insert(obj.get());
                obj_in_groups[obj.get()] = obj_group;
            }
        }
        spatial_hashing.addObject(obj_group);
        connect<ObjectGroup::UpdateEvent>(obj_group, this, [obj_group, this](const ObjectGroup::UpdateEvent &event) {
            spatial_hashing.updateObject(obj_group);
        });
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
    broadPhase();
    narrowPhase();
}

void PhysicsSimulator::broadPhase() { potential_pairs = spatial_hashing.broadPhaseCollisionDetection(); }

void PhysicsSimulator::narrowPhase() {
    clusters.clear();
    std::unordered_set<Geometry::Primitive *> already_in_clusters;
    for (auto &ab : potential_pairs) {
        // collision from A to B
        ObjectCollision collision;
        // Utils::println("potential pair=({}, {})", ab.first->name(), ab.second->name());
        for (auto &left : objects[ab.first].objects) {
            for (auto &right : objects[ab.second].objects) {
                for (auto &res : left->colliders().collisionDetection(right->colliders())) {
                    // res.distance < 0.001
                    if (res.collision()) {
                        collision.obj_a = left;
                        collision.obj_b = right;
                        collision.results.emplace_back(res);
                    }
                }
            }
        }
        // have collision
        if (collision.results.size()) {
            bool find_cluster = false;
            for (auto &cluster : clusters) {
                if (cluster.exist(ab.first) || cluster.exist(ab.second)) {
                    cluster.addObject(ab.first, objects[ab.first]);
                    cluster.addObject(ab.second, objects[ab.second]);
                    cluster.addCollision(collision);
                    already_in_clusters.insert(ab.first);
                    already_in_clusters.insert(ab.second);
                    find_cluster = true;
                    break;
                }
            }
            if (!find_cluster) {
                // create new cluster
                auto &cluster = clusters.emplace_back();
                cluster.addObject(ab.first, objects[ab.first]);
                cluster.addObject(ab.second, objects[ab.second]);
                cluster.addCollision(collision);
                already_in_clusters.insert(ab.first);
                already_in_clusters.insert(ab.second);
            }
        }
    }

    // add remain object to clusters
    for (auto &obj : objects) {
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