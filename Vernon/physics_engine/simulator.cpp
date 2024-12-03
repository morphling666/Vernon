#include "simulator.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

Eigen::VectorXd ConstraintSystem::nonsmoothNewton(double delta_t) {
    // int newton_iters = 20;
    // int DoF = _skeleton->degreeOfFreedom();
    // size_t constraint_num = constraints.constraintNum([](auto &constraint) -> size_t {
    //     if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
    //         const ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
    //         return ct.paramNum();
    //     } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
    //         const JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
    //         return jt.lowerLimitNum() + jt.upperLimitNum();
    //     }
    //     return 0;
    // });
    // std::vector<Eigen::VectorXd> lambda(newton_iters, Eigen::VectorXd(constraint_num));
    // std::vector<Eigen::VectorXd> q_dot(newton_iters, Eigen::VectorXd(DoF));
    // std::vector<Eigen::VectorXd> q(newton_iters, Eigen::VectorXd(DoF));
    // lambda[0].setZero();
    // q_dot[0].setZero();
    // q[0].setZero();
    // // q[0] = generalized_position;

    // Eigen::VectorXd q_dot_minus = generalized_velocity;
    // Eigen::VectorXd f = generalized_force - C_term;
    // Eigen::VectorXd q_dot_dot(DoF);
    // q_dot_dot.setZero();

    // for (int i = 0; i < newton_iters - 1; ++i) {
    //     auto ik_result = inverseKinematics(q_dot_dot, q_dot[i], q[i]);
    //     Eigen::MatrixXd M = calcInertiaTerm(ik_result.X, ik_result.joint_param);
    //     Eigen::MatrixXd H = M;
    //     // double r = 1;
    //     Eigen::MatrixXd J(constraint_num, DoF);
    //     Eigen::MatrixXd C(constraint_num, constraint_num);
    //     Eigen::VectorXd h(constraint_num);
    //     int begin_index = 0;
    //     int col_index = 0;
    //     for (auto &constraint : constraints) {
    //         if (std::holds_alternative<ContactFrictionConstraint>(constraint)) {
    //             ContactFrictionConstraint &ct = std::get<ContactFrictionConstraint>(constraint);
    //             size_t contact_num = ct.contactNum();
    //             // contact jacobi block
    //             int contact_begin_index = begin_index;
    //             Eigen::VectorXd C_n(contact_num);
    //             C_n.setZero();
    //             Eigen::VectorXd lambda_n = lambda[i].segment(begin_index, contact_num);
    //             const Eigen::MatrixXd &contact_jacobi = ct.contact.jacobi;
    //             Eigen::VectorXd contact_r(contact_num);
    //             // calculate scale factor r for unilateral constraint (here is contact, of course include joint
    //             limit) Eigen::MatrixXd contact_precompute = contact_jacobi * M * contact_jacobi.transpose(); for (int
    //             j = 0; j < contact_num; ++j) {
    //                 contact_r(j) = (delta_t * delta_t) * contact_precompute(j, j);
    //             }
    //             // Utils::println("contact_r={}", contact_r);
    //             // J_n = partial_phi / partial_q
    //             J.block(begin_index, 0, contact_num, DoF) =
    //                 MinimumMap::contactPartialQ(C_n, lambda_n, contact_jacobi, contact_r);
    //             // Utils::println("J_n={}", J.block(begin_index, 0, contact_num, DoF));
    //             Eigen::MatrixXd S(contact_num, contact_num);
    //             S.setZero();
    //             Eigen::VectorXd s_ii = MinimumMap::contactPartialLambda(C_n, lambda_n, contact_r);
    //             // Utils::println("sii={}", s_ii);
    //             for (int j = 0; j < contact_num; ++j) {
    //                 S(j, j) = s_ii(j);
    //             }
    //             // Utils::println("S={}", S);
    //             // contact C block
    //             C.block(begin_index, col_index, contact_num, contact_num) = S / (delta_t * delta_t);
    //             h.segment(begin_index, contact_num) =
    //                 MinimumMap::eval(C_n, lambda[i].segment(begin_index, contact_num), contact_r) / delta_t;

    //             begin_index += contact_num;
    //             col_index += contact_num;
    //             // friction jacobi block
    //             const Eigen::MatrixXd &friction_jacobi = ct.friction.jacobi;
    //             J.block(begin_index, 0, 2 * contact_num, DoF) = friction_jacobi;
    //             // Utils::println("J_f={}", J.block(begin_index, 0, 2 * contact_num, DoF));
    //             Eigen::VectorXd friction_r(2 * contact_num);
    //             // calculate scale factor r for friction constraint
    //             Eigen::MatrixXd friction_precompute = friction_jacobi * M * friction_jacobi.transpose();
    //             for (int j = 0; j < 2 * contact_num; ++j) {
    //                 friction_r(j) = delta_t * friction_precompute(j, j);
    //             }
    //             // Utils::println("friction_r={}", friction_r);
    //             // friction W
    //             Eigen::MatrixXd W(2 * contact_num, 2 * contact_num);
    //             W.setZero();
    //             double epsilon = 1e-10;
    //             Eigen::VectorXd lambda_f = lambda[i].segment(begin_index, 2 * contact_num);
    //             // Utils::println("lambda_f={}", lambda_f);
    //             Eigen::VectorXd w_ii =
    //                 MinimumMap::evalfrictionW(friction_jacobi * q_dot[i], lambda_f, ct.mu, lambda_n, friction_r);
    //             // Utils::println("w_ii={}", w_ii);
    //             for (int j = 0; j < contact_num; ++j) {
    //                 if (ct.mu(j) * lambda_n(j) > epsilon) {
    //                     W.block(2 * j, 2 * j, 2, 2).setIdentity();
    //                 } else {
    //                     W.block(2 * j, 2 * j, 2, 2) = Eigen::Matrix2d::Identity() * w_ii(j);
    //                 }
    //             }
    //             // Utils::println("W={}", W);
    //             // friction C block
    //             C.block(begin_index, col_index, 2 * contact_num, 2 * contact_num) = W / delta_t;
    //             // friction h block
    //             h.segment(begin_index, 2 * contact_num) = friction_jacobi * q_dot[i] + W * lambda_f;
    //             begin_index += contact_num;
    //             col_index += 2 * contact_num;
    //         } else if (std::holds_alternative<JointLimitConstraint>(constraint)) {
    //             // place holder here
    //             JointLimitConstraint &jt = std::get<JointLimitConstraint>(constraint);
    //             if (jt.lowerLimitNum()) {
    //                 J.block(begin_index, 0, jt.lowerLimitNum(), DoF) = jt.jacobi_lower;
    //                 begin_index += jt.lowerLimitNum();
    //             }
    //             if (jt.upperLimitNum()) {
    //                 J.block(begin_index, 0, jt.upperLimitNum(), DoF) = jt.jacobi_upper;
    //                 begin_index += jt.upperLimitNum();
    //             }
    //         }
    //     }
    //     // Utils::println("C={}", C);
    //     // Utils::println("J={}", J);
    //     Eigen::VectorXd q_dot_flow = q_dot_minus + delta_t * M.inverse() * f;
    //     Eigen::VectorXd g = M * (q_dot[i] - q_dot_flow) - delta_t * J.transpose() * lambda[i];
    //     // Utils::println("g={}", g);
    //     if (i > 0) {
    //         Eigen::VectorXd &g_cur = g;
    //         Eigen::VectorXd g_prev = M * (q_dot[i - 1] - q_dot_flow) - delta_t * J.transpose() * lambda[i];
    //         Eigen::VectorXd delta_q_dot = q_dot[i] - q_dot[i - 1];
    //         for (int k = 0; k < DoF; ++k) {
    //             double ck = -(g_cur(k) - g_prev(k) + (M * delta_q_dot)(k)) / (delta_q_dot(k));
    //             H(k, k) -= std::min(0.0, ck);
    //         }
    //     }
    //     // Utils::println("H={}", H);
    //     Eigen::VectorXd b = (J * H.inverse() * g - h) / delta_t;
    //     // Utils::println("b={}", b);
    //     double t = 0.75;
    //     Eigen::VectorXd delta_lambda = (J * H.inverse() * J.transpose() + C).lu().solve(b);
    //     // Utils::println("delta_lambda={}", delta_lambda);
    //     Eigen::VectorXd delta_q_dot = H.inverse() * (J.transpose() * delta_lambda * delta_t - g);
    //     // Utils::println("delta_q_dot={}", delta_q_dot);
    //     lambda[i + 1] = lambda[i] + t * delta_lambda;
    //     q_dot[i + 1] = q_dot[i] + t * delta_q_dot;
    //     // q[i + 1] = q[i] + delta_t * q_dot[i + 1];
    // }
    // // Utils::println("final q_dot={}", q_dot[newton_iters - 1]);
    // // Utils::println("final q={}", q[newton_iters - 1]);
    // generalized_velocity = q_dot[newton_iters - 1];
    // // return q[newton_iters - 1];
    // return generalized_position + delta_t * generalized_velocity;
    return Eigen::VectorXd{};
}

void ConstraintSystem::step(double delta_t) {
    // update current state
    for (auto &obj : objects) {
        obj.second.material->updateCurrentState();
    }
    // handle constraints
    Eigen::VectorXd delta_q;
    if (constraints.size()) {
        Eigen::VectorXd next_q = nonsmoothNewton(delta_t);
        delta_q = next_q - generalized_position;
        generalized_position = next_q;
        constraints.clear();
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
    /// TODO: add other material to constraint system, now only support particle, rigid body and multibody
    if (auto rigid_body = dynamic_cast<Particle *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.degree_of_freedom, 3};
        system.degree_of_freedom += 3;
    } else if (auto rigid_body = dynamic_cast<RigidBody *>(object.material)) {
        system.objects[prim] = object;
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.degree_of_freedom, 6};
        system.degree_of_freedom += 6;
    } else if (auto multibody = dynamic_cast<MultiBody *>(object.material)) {
        system.objects[prim] = object;
    } else {
        // cloth, fluid, elastic and etc.
        objects[prim] = object;
        int dof = multibody->skeleton()->degreeOfFreedom();
        system.state_ranges[prim] = ConstraintSystem::StateRange{system.degree_of_freedom, dof};
        system.degree_of_freedom += multibody->skeleton()->degreeOfFreedom();
    }
}

bool SimulationCluster::exist(Geometry::Primitive *prim) const {
    return system.objects.count(prim) || objects.count(prim);
}

void SimulationCluster::step(double delta_t) {
    // update current state
    system.step(delta_t);

    // // update geomertry transform
    // for (auto &obj: system.objects) {
    //     obj.second.material->updateConfiguration(delta_q);
    // }

    // for (auto &free_obj: objects) {
    //     free_obj.second.material->update(delta_t);
    // }
}

void PhysicsSimulator::bindScene(Scene *scene) {
    for (auto &group : scene->getObjectGroups()) {
        if (group->physicsMaterial()) {
            objects[group.get()] = PhysicsObject{group->physicsMaterial(), group->colliders()};
            for (auto &obj : group->objects()) {
                obj_in_groups.insert(obj.get());
            }
        }
    }
    for (auto &object : scene->getObjects()) {
        if (object->physicsMaterial() && !obj_in_groups.count(object.get())) {
            objects[object.get()] = PhysicsObject{object->physicsMaterial(), {&object->colliders()}};
        }
    }
    spatial_hashing.buildSptialHashing(objects.begin(), objects.end(), [](auto &obj) { return obj.first; });
    // TODO: connect scene AddObjectEvent to add object to simulator
    // connect<AddObjectEvent>(scene, this, [](const AddObjectEvent &event) {
    //     addObject(event.objects);
    // });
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

void PhysicsSimulator::addMultibody(MultiBody *multibody) { multibodys.emplace_back(multibody); }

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
        std::vector<Geometry::CollisionResult3f> results;
        for (auto &left : objects[ab.first].colliders) {
            for (auto &right : objects[ab.second].colliders) {
                auto res = left->collisionDetection(*right);
                results.insert(results.end(), res.begin(), res.end());
            }
        }
        for (auto &result : results) {
            if (result.collision()) {
                bool find_cluster = false;
                for (auto &cluster : clusters) {
                    if (cluster.exist(ab.first) || cluster.exist(ab.second)) {
                        cluster.addObject(ab.first, objects[ab.first]);
                        cluster.addObject(ab.second, objects[ab.second]);
                        already_in_clusters.insert(ab.first);
                        already_in_clusters.insert(ab.second);
                        find_cluster = true;
                    }
                }
                if (!find_cluster) {
                    // create new cluster
                    auto &cluster = clusters.emplace_back();
                    cluster.addObject(ab.first, objects[ab.first]);
                    cluster.addObject(ab.second, objects[ab.second]);
                    already_in_clusters.insert(ab.first);
                    already_in_clusters.insert(ab.second);
                }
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

void PhysicsSimulator::step() {
    collisionDetection();
    // parallel here
    // Parallel::parallelFor(0, clusters.size(), [this](size_t i) {
    //     clusters[i].step(_time_step / 1000.0);
    // });
    for (auto &cluster : clusters) {
        cluster.step(_time_step / 1000.0);
    }
}

void PhysicsSimulator::update() {
    for (auto &multibody : multibodys)
        multibody->step(_time_step / 1000.0);
}

} // namespace PhysicsEngine
} // namespace Vernon