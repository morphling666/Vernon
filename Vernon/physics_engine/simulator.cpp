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
            Utils::println("qdot={},q={}", q_dot.segment(state_range.start, state_range.size),
                           q.segment(state_range.start, state_range.size));
            auto ik_result = multibody->inverseKinematics(q_dot_dot, q_dot.segment(state_range.start, state_range.size),
                                                          q.segment(state_range.start, state_range.size));
            M.block(state_range.start, state_range.start, state_range.size, state_range.size) =
                multibody->calcInertiaTerm(ik_result.X, ik_result.joint_param);
        }
    }
    return M;
}

Eigen::VectorXd ConstraintSystem::nonsmoothNewton(double delta_t) {
    int newton_iters = 100;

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
    std::vector<Eigen::VectorXd> lambda(newton_iters, Eigen::VectorXd(constraint_num));
    std::vector<Eigen::VectorXd> q_dot(newton_iters, Eigen::VectorXd(dof));
    std::vector<Eigen::VectorXd> q(newton_iters, Eigen::VectorXd(dof));
    lambda[0].setZero();
    q_dot[0].setZero();
    q[0].setZero();
    q[0] = generalized_position;

    Eigen::VectorXd q_dot_minus = generalized_velocity;
    Eigen::VectorXd f = generalized_force - C_term;
    // Utils::println("q_dot_minus={}", q_dot_minus);
    for (int i = 0; i < newton_iters - 1; ++i) {
        // auto ik_result = inverseKinematics(q_dot_dot, q_dot[i], q[i]);
        // Eigen::MatrixXd M = calcInertiaTerm(ik_result.X, ik_result.joint_param);
        Eigen::MatrixXd M = calcInertiaTerm(q_dot[i], q[i]);
        // Utils::println("M={}", M);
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
                Eigen::VectorXd C_n(contact_num);
                C_n.setConstant(0);
                Eigen::VectorXd lambda_n = lambda[i].segment(begin_index, contact_num);
                const Eigen::MatrixXd &contact_jacobi = ct.contact.jacobi;
                Eigen::VectorXd contact_r(contact_num);
                // calculate scale factor r for unilateral constraint (here is contact, of course include joint limit)
                Eigen::MatrixXd contact_precompute = contact_jacobi * M * contact_jacobi.transpose();
                for (int j = 0; j < contact_num; ++j) {
                    contact_r(j) = (delta_t * delta_t) * contact_precompute(j, j);
                }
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
                // friction jacobi block
                const Eigen::MatrixXd &friction_jacobi = ct.friction.jacobi;
                J.block(begin_index, 0, 2 * contact_num, dof) = friction_jacobi;
                // Utils::println("J_f={}", J.block(begin_index, 0, 2 * contact_num, DoF));
                Eigen::VectorXd friction_r(2 * contact_num);
                // calculate scale factor r for friction constraint
                Eigen::MatrixXd friction_precompute = friction_jacobi * M * friction_jacobi.transpose();
                for (int j = 0; j < 2 * contact_num; ++j) {
                    friction_r(j) = delta_t * friction_precompute(j, j);
                }
                // Utils::println("friction_r={}", friction_r);
                // friction W
                Eigen::MatrixXd W(2 * contact_num, 2 * contact_num);
                W.setZero();
                double epsilon = 1e-10;
                Eigen::VectorXd lambda_f = lambda[i].segment(begin_index, 2 * contact_num);
                // Utils::println("lambda_f={}", lambda_f);
                Eigen::VectorXd w_ii =
                    MinimumMap::evalfrictionW(friction_jacobi * q_dot[i], lambda_f, ct.mu, lambda_n, friction_r);
                // Utils::println("w_ii={}", w_ii);
                for (int j = 0; j < contact_num; ++j) {
                    if (ct.mu(j) * lambda_n(j) > epsilon) {
                        W.block(2 * j, 2 * j, 2, 2).setIdentity();
                    } else {
                        W.block(2 * j, 2 * j, 2, 2) = Eigen::Matrix2d::Identity() * w_ii(j);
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
        Eigen::VectorXd q_dot_flow = q_dot_minus + delta_t * M.inverse() * f;
        Eigen::VectorXd g = M * (q_dot[i] - q_dot_flow) - delta_t * J.transpose() * lambda[i];
        // Utils::println("g={}", g);
        if (i > 0) {
            Eigen::VectorXd &g_cur = g;
            Eigen::VectorXd g_prev = M * (q_dot[i - 1] - q_dot_flow) - delta_t * J.transpose() * lambda[i];
            Eigen::VectorXd delta_q_dot = q_dot[i] - q_dot[i - 1];
            for (int k = 0; k < dof; ++k) {
                double ck = -(g_cur(k) - g_prev(k) + (M * delta_q_dot)(k)) / (delta_q_dot(k));
                H(k, k) -= std::min(0.0, ck);
            }
        }
        // Utils::println("H={}", H);
        Eigen::MatrixXd H_inv = H.inverse();
        Eigen::VectorXd b = (J * H_inv * g - h) / delta_t;
        // Utils::println("b={}", b);
        double t = 0.75;
        Eigen::MatrixXd regulization_term(constraint_num, constraint_num);
        regulization_term.setIdentity();
        regulization_term = regulization_term * 1e-6;
        Eigen::MatrixXd left_term = J * H_inv * J.transpose() + C;
        Eigen::VectorXd delta_lambda = (left_term + regulization_term).lu().solve(b);
        Eigen::VectorXd delta_q_dot = H_inv * (J.transpose() * delta_lambda * delta_t - g);
        Utils::println("delta_q_dot={}", delta_q_dot);
        lambda[i + 1] = lambda[i] + t * delta_lambda;
        q_dot[i + 1] = q_dot[i] + t * delta_q_dot;
        q[i + 1] = q[0] + delta_t * q_dot[i + 1];
        // q[i + 1] = q[i] + delta_t * q_dot[i + 1];
    }
    // Utils::println("final q_dot={}", q_dot[newton_iters - 1]);
    Utils::println("lambda={}", lambda[newton_iters - 1]);
    generalized_velocity = q_dot[newton_iters - 1];
    return q[newton_iters - 1];
    // return generalized_position + delta_t * generalized_velocity;
    // return Eigen::VectorXd{};
}
struct ContactParam {
    Object *obj_a;
    Object *obj_b;
    SpatialMatrixd X_a;
    SpatialMatrixd X_b;
    Eigen::Vector3d n_a;
    Eigen::Vector3d t_a;
    Eigen::Vector3d b_a;
    Eigen::Vector3d n_b;
    Eigen::Vector3d t_b;
    Eigen::Vector3d b_b;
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
            Eigen::Vector3f normal(0, 0, 1);
            // Eigen::Vector3f normal = -result.contact->normal;
            auto [t, b] = Geometry::getTBFromN<float>(normal);
            Utils::println("t={}, b={}", t, b);

            SpatialVectord contact_normal(SpatialVectord::Zero());

            SpatialTransform<float> helper_a(obj_a->parentFrame(), contact_frame);
            SpatialMatrixd X_a = helper_a.motionSpatialTransformAtoB().cast<double>();

            Eigen::Vector3d n_a = obj_a->parentFrame().mapFromWorldToLocalVector(normal).cast<double>();
            Eigen::Vector3d t_a = obj_a->parentFrame().mapFromWorldToLocalVector(t).cast<double>();
            Eigen::Vector3d b_a = obj_a->parentFrame().mapFromWorldToLocalVector(b).cast<double>();

            contact_normal.segment(3, 3) = normal.cast<double>();

            Utils::Frame3f frame_b(Eigen::Vector3f(0, 0, -2));
            SpatialTransform<float> helper_b(frame_b, contact_frame);
            SpatialMatrixd X_b = helper_b.motionSpatialTransformAtoB().cast<double>();

            Eigen::Vector3d n_b = frame_b.mapFromWorldToLocalVector(normal).cast<double>();
            Eigen::Vector3d t_b = frame_b.mapFromWorldToLocalVector(t).cast<double>();
            Eigen::Vector3d b_b = frame_b.mapFromWorldToLocalVector(b).cast<double>();
            // relative velocity in contact frame
            Utils::println("link id={}, contact velocity={}", dynamic_cast<Kinematics::Link *>(obj_a)->link_id,
                           spatial_velocity[obj_a]);
            MotionVectord contact_v = X_a * spatial_velocity[obj_a] - X_b * spatial_velocity[obj_b];
            // Utils::println("a velocity={}", spatial_velocity[obj_a]);
            // Utils::println("b velocity={}", spatial_velocity[obj_b]);
            double epsilon = 1e-8;
            // Utils::println("dot val={}", contact_v.dot(contact_normal));
            if (contact_v.norm() > epsilon && contact_v.dot(contact_normal) > epsilon) {
                // velocity and normal is in the same direction which indicates it will detach soon
                Utils::println("v={}, will detach soon", contact_v);
                continue;
            }

            contact_params.emplace_back(ContactParam{obj_a, obj_b, std::move(X_a), std::move(X_b), std::move(n_a),
                                                     std::move(t_a), std::move(b_a), std::move(n_b), std::move(t_b),
                                                     std::move(b_b)});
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
        const SpatialMatrixd &X_a = param.X_a;
        const SpatialMatrixd &X_b = param.X_b;

        SpatialVectord normal_a(SpatialVectord::Zero());
        normal_a.segment(3, 3) = param.n_a;

        SpatialVectord normal_b(SpatialVectord::Zero());
        normal_b.segment(3, 3) = param.n_b;
        // J^T [[rx]*(E^T * n)] = J^T [E^T  [rx]*E^T] [0]
        //     [    E^T * n   ]       [ 0      E^T  ] [n]
        // J_n = n^T (J_a - J_b)
        // new_n = [0   0][0] = [ 0 ]
        //         [0 E^T][n]   [E^T*n]
        // X = [  E   0]
        //     [-E*rx E]
        // J^T*X^T*new_n = J^T*[  E^T     0 ] [   0   ] = J^T *[     0   ]
        //                     [-E*[rx] E^T ] [ E^T*n ]        [E^T*E^T*n]
        // n*lambda on contact point
        // r = c - parent_frame.origin
        //         [x^T]
        // new_n = [y^T]*n = E^T*n
        //         [z^T]
        // [torque] = [[rx]E^T*n*lambda] = [E^T  [rx]E^T][0] * lambda
        // [   f  ]   [  E^T*n*lambda  ]   [ 0     E^T  ][n]
        // tau = J^T*[torque] = J^T*[E^T  [rx]E^T][0] * lambda
        //           [   f  ]       [ 0     E^T  ][n]
        // J_n = [0  ]*[  E     0]
        //       [n^T] [-E[rx]  E]
        // Utils::println("J_a={}", Jacobi[obj_a]);
        // Utils::println("J_b={}", Jacobi[obj_b]);
        constraint.contact.jacobi.block(i, 0, 1, dof) =
            normal_b.transpose() * X_a * Jacobi[obj_a] - normal_b.transpose() * X_b * Jacobi[obj_b];
        // constraint.contact.jacobi.block(i, 0, 1, dof) = normal_a.transpose() * X_a * Jacobi[obj_a];
        constraint.contact.normal.block(i, 0, 1, 6) = normal_a.transpose();

        Eigen::Matrix<double, 6, 2> tangent_a;
        tangent_a.setZero();
        tangent_a.block(3, 0, 3, 1) = param.t_a;
        tangent_a.block(3, 1, 3, 1) = param.b_a;

        Eigen::Matrix<double, 6, 2> tangent_b;
        tangent_b.setZero();
        tangent_b.block(3, 0, 3, 1) = param.t_b;
        tangent_b.block(3, 1, 3, 1) = param.b_b;
        constraint.friction.tangent.block(2 * i, 0, 2, 6) = tangent_a.transpose();
        // J_f = tangent^T (J_a - J_b)
        constraint.friction.jacobi.block(2 * i, 0, 2, dof) =
            tangent_b.transpose() * X_a * Jacobi[obj_a] - tangent_b.transpose() * X_b * Jacobi[obj_b];
        // constraint.friction.jacobi.block(2 * i, 0, 2, dof) = tangent_a.transpose() * X_a * Jacobi[obj_a];
        // set mu
        constraint.mu(i) = 10;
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
        Utils::println("link id={}", dynamic_cast<Kinematics::Link *>(obj)->link_id);
        Utils::println("sp velocity={}", velocity);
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

void ConstraintSystem::step(double delta_t) {
    // update current state (X, Jacobi, M_term, C_term)
    updateCurrentState();
    // add contraints for solver
    findConstraints();
    // handle constraints
    Eigen::VectorXd delta_q;
    if (constraints.size()) {
        Eigen::VectorXd next_q = nonsmoothNewton(delta_t);
        Utils::println("next q={}", next_q);
        delta_q = next_q - generalized_position;
        Utils::println("delta q={}", delta_q);
        generalized_position = next_q;
        constraints.clear();
        for (auto &obj : objects) {
            StateRange &state_range = state_ranges[obj.first];
            PhysicsMaterial *material = obj.second.material;
            if (!material->freeze()) {
                Utils::println("obj name={}", obj.first->name());
                Utils::println("next q={}", next_q.segment(state_range.start, state_range.size));
                Utils::println("delta q={}", delta_q.segment(state_range.start, state_range.size));
                if (auto particle = dynamic_cast<Particle *>(material)) {
                    particle->velocity() = generalized_velocity.segment(state_range.start, state_range.size);
                    particle->position() = next_q.segment(state_range.start, state_range.size);
                    particle->updateConfiguration(delta_q.segment(state_range.start, state_range.size));
                } else if (auto rigid_body = dynamic_cast<RigidBody *>(material)) {
                    rigid_body->velocity() = generalized_velocity.segment(state_range.start, state_range.size);
                    rigid_body->position() = next_q.segment(state_range.start, state_range.size);
                    rigid_body->updateConfiguration(delta_q.segment(state_range.start, state_range.size));
                } else if (auto multibody = dynamic_cast<MultiBody *>(material)) {
                    multibody->generalizedPosition() = next_q.segment(state_range.start, state_range.size);
                    multibody->generalizedVelocity() =
                        generalized_velocity.segment(state_range.start, state_range.size);
                    multibody->updateConfiguration(delta_q.segment(state_range.start, state_range.size));
                }
            }
        }
    } else {
        // update next state when no collision
        for (auto &obj : objects) {
            if (!obj.second.material->freeze())
                obj.second.material->step(delta_t);
        }
    }
}

void SimulationCluster::addObject(Geometry::Primitive *prim, const PhysicsObject &object) {
    // make sure no duplicate
    if (exist(prim))
        return;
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
            Utils::println("link name={},dof={}", link->name(), joint->degreeOfFreedom());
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

                Utils::println("obj in group name={}", obj->name());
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
        // std::vector<Geometry::CollisionResult3f> results;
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
                        // if (!res.collision()) {
                        //     Geometry::Contact<float, 3> contact;
                        //     contact.contact_point = (res.witness_a + res.witness_b) / 2;
                        //     contact.normal = (res.witness_b - res.witness_a).normalized();
                        //     res.contact = contact;
                        // }
                        collision.results.emplace_back(res);
                        // left->colliders().visit([](auto&&cld) {
                        //     if (auto box = dynamic_cast<Geometry::BoxCollider3f *>(cld)) {
                        //         Utils::println("left center={}, size={}", box->center(), box->size());
                        //     }
                        // });
                        // right->colliders().visit([](auto&&cld) {
                        //     if (auto box = dynamic_cast<Geometry::BoxCollider3f *>(cld)) {
                        //         Utils::println("right center={}, size={}", box->center(), box->size());
                        //     }
                        // });
                        // Utils::println("collsion pair=({}, {})", ab.first->name(), ab.second->name());
                        // Utils::println("true collision=({}, {})", left->name(), right->name());
                        // Utils::println("contact point={}", res.contact->contact_point);
                        // Utils::println("contact normal={}", res.contact->normal);
                        // auto [t, b] = Geometry::getTBFromN<float>(res.contact->normal);
                        // Utils::println("t={}, b={}", t, b);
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
    collisionDetection();
    // parallel here
    // Parallel::parallelFor(0, clusters.size(), [this](size_t i) {
    //     clusters[i].step(_time_step / 1000.0);
    // });
    Utils::println("cluster num={}", clusters.size());
    for (auto &cluster : clusters) {
        cluster.step(_time_step / 1000.0);
    }
}

} // namespace PhysicsEngine
} // namespace Vernon