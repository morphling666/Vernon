#include "multibody.h"
#include "logger/logger.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include "utils/utils.h"
// #include "math/symbolic/symbolic.h"

namespace Vernon {
namespace PhysicsEngine {

// void MultiBodyMaximalCoordinates::step(double delta_t) {
//     int link_size = objects.size();
//     for (auto &joint : joints) {
//         auto plink = scene->getObjectByName(joint->parentLinkName());
//         auto clink = scene->getObjectByName(joint->childLinkName());
//         joint_force[joint].jacobi = constraintJacobi(joint, clink.get(), plink.get());
//         Eigen::MatrixXd &J = joint_force[joint].jacobi;
//         // force add lambda * J
//         joint_force[joint].lambda.resize(J.rows());
//         H.block(0, 6 * link_size, 6 * link_size, J.rows()) = -J.transpose();
//         H.block(6 * link_size, 0, 6 * link_size, 6 * link_size) = J;
//     }
//     for (int i = 0; i < objects.size(); ++i) {
//         if (auto rigid = objects[i]->physicsMaterial<RigidBody>()) {
//             Eigen::Matrix3d R = objects[i]->frame().getWorldRotation().cast<double>();
//             Eigen::Matrix3d I_c = R * rigid->inertia().cast<double>() * R.transpose();
//             H.block(pos_offset[i], pos_offset[i], 3, 3) = rigid->mass() * Eigen::Matrix3d::Identity();
//             H.block(pos_offset[i] + 3, pos_offset[i] + 3, 3, 3) = I_c;
//             C.block(pos_offset[i], 0, 3, 1).setZero();
//             // w x I_c w
//             Eigen::Vector3d w = rigid->angularVelocity().cast<double>();
//             C.block(pos_offset[i] + 3, 0, 3, 1) = w.cross(I_c * w);
//         } else if (auto particle = objects[i]->physicsMaterial<Particle>()) {
//             H.block(pos_offset[i], pos_offset[i], 3, 3) = particle->mass() * Eigen::Matrix3d::Identity();
//             C.block(pos_offset[i], 0, 3, 1).setZero();
//         }
//     }
// }

// Eigen::MatrixXd MultiBodyMaximalCoordinates::constraintJacobi(Kinematics::Joint *joint, Geometry::Object *parent,
//                                                               Geometry::Object *child) const {
//     Eigen::MatrixXd jacobi(joint->degreeOfFreedom(), u.size());
//     Eigen::Vector3d anchor = joint->frame().origin().cast<double>();
//     Eigen::Vector3d parent_centroid = parent->frame().origin().cast<double>();
//     Eigen::Vector3d child_centroid = child->frame().origin().cast<double>();
//     int poffset = 0;
//     int coffset = 0;
//     switch (joint->jointType()) {
//     case Kinematics::JointType::FixedJoint:
//         break;
//     case Kinematics::JointType::RevolauteJoint:
//         break;
//     case Kinematics::JointType::ContinousJoint:
//         break;
//     case Kinematics::JointType::PrismaticJoint:
//         break;
//     case Kinematics::JointType::PlanarJoint:
//         break;
//     case Kinematics::JointType::CylindricalJoint:
//         break;
//     case Kinematics::JointType::UniversalJoint:
//         break;
//     case Kinematics::JointType::SphericalJoint:
//         jacobi.block(0, poffset, 3, 3) = Eigen::Matrix3d::Identity();
//         if (auto rigid = parent->physicsMaterial<RigidBody>()) {
//             Eigen::Vector3d r = anchor - parent_centroid;
//             jacobi.block(0, poffset + 3, 3, 3) =
//                 -parent->frame().getWorldRotation().cast<double>() * Utils::euclideanCross<double>(r);
//         }
//         jacobi.block(0, coffset, 3, 3) = -Eigen::Matrix3d::Identity();
//         if (auto rigid = child->physicsMaterial<RigidBody>()) {
//             Eigen::Vector3d r = anchor - child_centroid;
//             jacobi.block(0, coffset + 3, 3, 3) =
//                 parent->frame().getWorldRotation().cast<double>() * Utils::euclideanCross<double>(r);
//         }
//         break;
//     case Kinematics::JointType::FloatingJoint:
//         break;
//     default:
//         break;
//     }
//     return jacobi;
// }

template <typename T> void MultibodyMinimalCoordinates<T>::setSkeleton(Kinematics::Skeleton *skeleton) {
    _skeleton = skeleton;
    if (!_skeleton)
        return;
    int DoF = _skeleton->degreeOfFreedom();
    Utils::println("robot={}, DoF={}", skeleton->name(), DoF);
    generalized_position.resize(DoF);
    generalized_velocity.resize(DoF);
    generalized_accelerate.resize(DoF);
    generalized_force.resize(DoF);

    C_term.resize(DoF);
    // init to zero
    generalized_position.setZero();
    generalized_velocity.setZero();
    generalized_accelerate.setZero();
    generalized_force.setZero();

    int link_num = _skeleton->getLinks().size();
    // external_force.resize(link_num);
    spatial_velocity.resize(link_num);
    spatial_accelerate.resize(link_num);
    spatial_inertia.resize(link_num);

    Jacobi.resize(link_num);
    // J_dot.resize(link_num);
    X.resize(link_num);
    XT.resize(link_num);
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 0; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        Eigen::Vector3d com = links[link_name]->frame().localOrigin().cast<double>();
        spatial_inertia[i] =
            spatialInertia<double>(links[link_name]->inertia().cast<double>(), com, links[link_name]->mass());
        Utils::println("link: {}, id={}, intertia={}", link_name, i, spatial_inertia[i]);
        X[i].resize(link_num);
        Jacobi[i].resize(6, DoF);
        // J_dot[i].resize(6, DoF);
        spatial_velocity[i].setZero();
        spatial_accelerate[i].setZero();
        // external_force[i].setZero();
        if (i > 0) {
            int parent_idx = _skeleton->parent_link[i];
            Utils::Frame3f prev_joint_coord;
            if (parent_idx) {
                prev_joint_coord = _skeleton->getJoint(parent_idx)->frame();
            }
            SpatialTransform<float> helper(prev_joint_coord, joints[joint_name]->frame());
            XT[i] = helper.motionSpatialTransformAtoB().cast<double>();
        }
    }
    int idx = 0;
    joint_start_index.resize(joints.size() + 1);
    joint_start_index[0] = 0;

    for (int i = 1; i <= joints.size(); ++i) {
        joint_start_index[i] = idx;
        Utils::println("joint name={}, id={}, dof={}", _skeleton->getJoint(i)->name(), i,
                       _skeleton->getJoint(i)->degreeOfFreedom());
        idx += _skeleton->getJoint(i)->degreeOfFreedom();
    }
}

template <typename T>
JointParam<T> MultibodyMinimalCoordinates<T>::calcJointParam(int joint_id, const Eigen::VectorX<T> &q,
                                                             const Eigen::VectorX<T> &q_dot) {
    Kinematics::Joint *joint = _skeleton->getJoint(joint_id).get();
    int start_idx = joint_start_index[joint_id];
    int dof = joint->degreeOfFreedom();
    JointParam<T> param(dof);
    if (auto jo = dynamic_cast<Kinematics::ContinousJoint *>(joint)) {
        Eigen::Vector3d axis = jo->axis().cast<double>();
        param.S.block(0, 0, 3, 1) = axis;
        Eigen::Matrix3<T> E = Eigen::AngleAxis<T>(q(start_idx), axis).toRotationMatrix().transpose();
        param.XJ.block(0, 0, 3, 3) = E;
        param.XJ.block(3, 3, 3, 3) = std::move(E);
        param.vJ = param.S * q_dot(start_idx);
    } else if (auto jo = dynamic_cast<Kinematics::RevolauteJoint *>(joint)) {
        Eigen::Vector3d axis = jo->axis().cast<double>();
        param.S.block(0, 0, 3, 1) = axis;
        Eigen::Matrix3<T> E = Eigen::AngleAxis<T>(q(start_idx), axis).toRotationMatrix().transpose();
        param.XJ.block(0, 0, 3, 3) = E;
        param.XJ.block(3, 3, 3, 3) = E;
        param.vJ = param.S * q_dot(start_idx);
    } else if (auto jo = dynamic_cast<Kinematics::PrismaticJoint *>(joint)) {
        Eigen::Vector3d axis = jo->axis().cast<double>();
        param.S.block(3, 0, 3, 1) = axis;
        param.XJ.setIdentity();
        Eigen::Vector3<T> offset = q(start_idx) * axis;
        param.XJ.block(3, 0, 3, 3) = -Utils::euclideanCross(offset);
        param.vJ = param.S * q_dot.segment(start_idx, dof);
    } else if (auto jo = dynamic_cast<Kinematics::FixedJoint *>(joint)) {
        param.XJ.setIdentity();
        param.S_comp.setIdentity();
    } else if (auto jo = dynamic_cast<Kinematics::FloatingJoint *>(joint)) {
        Eigen::Matrix3<T> E = Utils::getRotation<T>(q.segment(start_idx, 3)).transpose();
        Eigen::Vector3<T> translate = q.segment(start_idx + 3, 3);
        param.XJ.block(0, 0, 3, 3) = E;
        param.XJ.block(3, 3, 3, 3) = std::move(E);
        param.XJ.block(3, 0, 3, 3) = -Utils::euclideanCross(translate);
        param.S.setIdentity();
        param.vJ = q_dot.segment(start_idx, dof);
    }
    return param;
}

template <typename T> MultibodyMinimalCoordinates<T>::MultibodyMinimalCoordinates(Kinematics::Skeleton *skeleton) {
    setSkeleton(skeleton);
}

template <typename T> void MultibodyMinimalCoordinates<T>::updateCurrentState() {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->getLinks().size();
    const Eigen::VectorX<T> &q = generalized_position;
    const Eigen::VectorX<T> &q_dot = generalized_velocity;

    Eigen::VectorX<T> q_dot_dot(DoF);
    q_dot_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(q_dot_dot, q_dot, q);
    // update transform, jacobi, spatial_velocity, C_term and inertia_term
    X = std::move(ik_result.X);
    Jacobi = std::move(ik_result.Jacobi);
    spatial_velocity = std::move(ik_result.v);
    C_term = std::move(ik_result.tau);
    inertia_term = calcInertiaTerm(X, ik_result.joint_param);
}

template <typename T>
IKResult<T> MultibodyMinimalCoordinates<T>::inverseKinematics(const Eigen::VectorX<T> &q_dot_dot,
                                                              const Eigen::VectorX<T> &q_dot,
                                                              const Eigen::VectorX<T> &q) {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->getLinks().size();
    // for (int i = 0; i < link_num; ++i) {
    //     fx[i].setZero();
    // }
    IKResult<T> ik_result(link_num, DoF);
    std::vector<MotionVector<T>> &v = ik_result.v;
    std::vector<MotionVector<T>> a(link_num);
    std::vector<ForceVector<T>> f(link_num);

    Eigen::Vector3d g(0, 0, 9.8);
    v[0].setZero();
    a[0].setZero();
    a[0].segment(3, 3) = g;

    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 1; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        ik_result.joint_param[i] = calcJointParam(i, q, q_dot);
        JointParam<T> &param = ik_result.joint_param[i];

        int parent_idx = _skeleton->parent_link[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        // joint runtime transform * basic transform from prev joint to current joint
        ik_result.X[parent_idx][i] = param.XJ * XT[i];
        ik_result.X[i][parent_idx] = spatialTransformReverse<T>(ik_result.X[parent_idx][i]);
        if (parent_idx) {
            ik_result.X[0][i] = ik_result.X[parent_idx][i] * ik_result.X[0][parent_idx];
            ik_result.X[i][0] = spatialTransformReverse<T>(ik_result.X[0][i]);
        }
        v[i] = ik_result.X[parent_idx][i] * v[parent_idx] + param.vJ;
        a[i] = ik_result.X[parent_idx][i] * a[parent_idx] + param.S * q_dot_dot.segment(start_idx, dof) + param.cJ +
               spatialCross<T>(v[i]) * param.vJ;
        // calculate J and J_dot
        // v_{i} = X[parent][i] * v_{parent} + S_{i} * q_dot_{i}
        // x[3] = X[2][3]v[2] + S[3]*q[3]
        // x[3] = X[2][3]X[1][2]v[1] + X[2][3]*q[2]+S[3]*q[3];
        // x[3] = X[2][3]X[1][2]X[0][1]x[0] + X[1][3]*q[1]
        // v_{i} = J_{i} * q_dot
        // J_{i} = [.., X[parent][i] * S_{parent}, S_{i}, 0, 0]
        // J_dot_{i} = [..., dX[parent][i]/dt * S_{parent} +  X[parent][i] * v_{parent}xS_{parent), v[i]xS_{i}, 0, 0,
        // ...] dX[A][B]/dt = X[A][B]*v[A]x - v[B]xX[A][B]
        // J_dot[i].setZero();
        ik_result.Jacobi[i].block(0, start_idx, 6, dof) = param.S;
        // J_dot[i].block(0, start_idx, 6, dof) =
        //     (X[i][0] * spatialCross(v[i]) - spatialCross(v[0]) * X[i][0]) * joint_param[i].Si +
        //     X[i][0] * spatialCross(v[i]) * param.Si;
        while (parent_idx) {
            start_idx = joint_start_index[parent_idx];
            int parent_dof = _skeleton->getJoint(parent_idx)->degreeOfFreedom();
            ik_result.X[parent_idx][i] = ik_result.X[0][i] * ik_result.X[parent_idx][0];
            // Utils::println("{} to {}, X={}", parent_idx, i, ik_result.X[parent_idx][i]);
            ik_result.Jacobi[i].block(0, start_idx, 6, parent_dof) =
                ik_result.X[parent_idx][i] * ik_result.joint_param[parent_idx].S;
            // J_dot[i].block(0, start_idx, 6, parent_dof) =
            //     (X[parent_idx][0] * spatialCross(v[parent_idx]) - spatialCross(v[0]) * X[parent_idx][0]) *
            //         joint_param[parent_idx].S +
            //     X[parent_idx][0] * spatialCross(v[parent_idx]) * joint_param[parent_idx].S;
            parent_idx = _skeleton->parent_link[parent_idx];
        }
        // f = Ia + v x^* I v
        ForceVector<T> f_net = spatial_inertia[i] * a[i] + spatialCrossStar<T>(v[i]) * spatial_inertia[i] * v[i];
        // f[i] = f_net - spatialTransformStar<T>(X[0][i]) * external_force[i];
        f[i] = f_net;
    }

    for (int i = link_num - 1; i >= 1; --i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        JointParam<T> &param = ik_result.joint_param[i];
        int start_idx = joint_start_index[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        // \tau = S^T f
        ik_result.tau.segment(start_idx, dof) = param.S.transpose() * f[i];
        int parent_idx = _skeleton->parent_link[i];
        if (parent_idx) {
            f[parent_idx] += spatialTransformStar<T>(ik_result.X[i][parent_idx]) * f[i];
        }
    }
    return ik_result;
}

template <typename T>
Eigen::MatrixX<T>
MultibodyMinimalCoordinates<T>::calcInertiaTerm(const std::vector<std::vector<SpatialMatrix<T>>> &transform,
                                                const std::vector<JointParam<T>> &joint_param) {
    int DoF = _skeleton->degreeOfFreedom();
    Eigen::MatrixX<T> H(DoF, DoF);
    H.setZero();
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    int link_num = links.size();
    std::vector<SpatialMatrix<T>> Ic(link_num);
    for (int i = 1; i < link_num; ++i) {
        Ic[i] = spatial_inertia[i];
    }
    for (int i = link_num - 1; i >= 1; --i) {
        int parent_idx = _skeleton->parent_link[i];
        if (parent_idx) {
            Ic[parent_idx] =
                Ic[parent_idx] + spatialTransformStar<T>(transform[i][parent_idx]) * Ic[i] * transform[parent_idx][i];
        }
        const JointParam<T> &param = joint_param.at(i);
        Eigen::MatrixX<T> F = Ic[i] * param.S;
        int start_idx = joint_start_index[i];
        int dof = _skeleton->getJoint(i)->degreeOfFreedom();
        H.block(start_idx, start_idx, dof, dof) = param.S.transpose() * F;
        int j = i;
        parent_idx = _skeleton->parent_link[j];
        while (parent_idx) {
            F = spatialTransformStar<T>(transform[j][parent_idx]) * F;
            j = parent_idx;
            int j_start_idx = joint_start_index[j];
            int j_dof = _skeleton->getJoint(j)->degreeOfFreedom();
            H.block(start_idx, j_start_idx, dof, j_dof) = F.transpose() * joint_param.at(j).S;
            H.block(j_start_idx, start_idx, j_dof, dof) = H.block(start_idx, j_start_idx, dof, j_dof).transpose();
            parent_idx = _skeleton->parent_link[j];
        }
    }
    return H;
}

template <typename T>
FKResult<T> MultibodyMinimalCoordinates<T>::forwardKinematics(const Eigen::VectorX<T> &tau,
                                                              const Eigen::VectorX<T> &q_dot,
                                                              const Eigen::VectorX<T> &q) {
    int DoF = _skeleton->degreeOfFreedom();
    FKResult<T> fk_result;
    Eigen::VectorX<T> zero_q_dot_dot(DoF);
    zero_q_dot_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(zero_q_dot_dot, q_dot, q);
    fk_result.C_term = std::move(ik_result.tau);
    fk_result.inertia_term = calcInertiaTerm(ik_result.X, ik_result.joint_param);
    fk_result.q_dot_dot = fk_result.inertia_term.inverse() * (tau - fk_result.C_term);
    return fk_result;
}

// Both MinimumMap and FischerBurmeister are used to solve complement problem 0 <= a \bot b >= 0
class FischerBurmeister {
public:
    // \phi_{FB}(a, rb) = a + rb − \sqrt{a^2 + (rb)^2} = 0.
    static Eigen::VectorXd eval(const Eigen::VectorXd &a, const Eigen::VectorXd &b, const Eigen::VectorXd &r) {
        Eigen::VectorXd res(a.size());
        for (int i = 0; i < a.size(); ++i) {
            res(i) = a(i) + r(i) * b(i) - std::sqrt(a(i) * a(i) + r(i) * r(i) * b(i) * b(i));
        }
        return res;
    }
    static double eval(double a, double b, double r = 1) { return a + r * b - std::sqrt(a * a + r * r * b * b); }
    static Eigen::MatrixXd contactPartialQ(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                           const Eigen::MatrixXd &gradient, const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        int dof = gradient.cols();
        Eigen::MatrixXd partial_phi_partial_q(contact_num, dof);
        for (int i = 0; i < contact_num; ++i) {
            partial_phi_partial_q.block(i, 0, 1, dof) =
                (1.0 - Cn(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i))) *
                gradient.block(i, 0, 1, dof);
        }
        return partial_phi_partial_q;
    }
    static Eigen::VectorXd contactPartialLambda(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                                const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd partial_phi_partial_lambda(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            partial_phi_partial_lambda(i) =
                (1.0 - r(i) * lambda_n(i) / std::sqrt(Cn(i) * Cn(i) + r(i) * r(i) * lambda_n(i) * lambda_n(i))) * r(i);
        }
        return partial_phi_partial_lambda;
    }
    static Eigen::VectorXd evalfrictionW(const Eigen::VectorXd &Dq_dot, const Eigen::VectorXd &lambda_f,
                                         const Eigen::VectorXd &mu, const Eigen::VectorXd &lambda_n,
                                         const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd w(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            double scale_factor = r.segment(2 * i, 2).norm();
            double a = Dq_dot.segment(2 * i, 2).norm();
            double b = mu(i) * lambda_n(i) - lambda_f.segment(2 * i, 2).norm();
            double fb_val = FischerBurmeister::eval(a, b, scale_factor);
            double Dq_dot_next = a - fb_val;
            double lambda_f_next = lambda_f.segment(2 * i, 2).norm() + fb_val / scale_factor;
            w(i) = Dq_dot_next / lambda_f_next;
        }
        return w;
    }
};

class MinimumMap {
public:
    // \phi_{min}(a, rb) = min(a, rb) = 0.
    static Eigen::VectorXd eval(const Eigen::VectorXd &a, const Eigen::VectorXd &b, const Eigen::VectorXd &r) {
        Eigen::VectorXd res(a.size());
        for (int i = 0; i < a.size(); ++i) {
            res(i) = std::min(a(i), b(i));
        }
        return res;
    }
    static double eval(double a, double b, double r = 1) { return std::min(a, r * b); }
    static Eigen::MatrixXd contactPartialQ(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                           const Eigen::MatrixXd &gradient, const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        int dof = gradient.cols();
        Eigen::MatrixXd partial_phi_partial_q(contact_num, dof);
        partial_phi_partial_q.setZero();
        for (int i = 0; i < contact_num; ++i) {
            if (Cn(i) <= r(i) * lambda_n(i) + 1e-10) {
                partial_phi_partial_q.block(i, 0, 1, dof) = gradient.block(i, 0, 1, dof);
            }
        }
        return partial_phi_partial_q;
    }
    static Eigen::VectorXd contactPartialLambda(const Eigen::VectorXd &Cn, const Eigen::VectorXd &lambda_n,
                                                const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd partial_phi_partial_lambda(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            if (Cn(i) <= r(i) * lambda_n(i) + 1e-10) {
                partial_phi_partial_lambda(i) = 0;
            } else {
                partial_phi_partial_lambda(i) = r(i);
            }
        }
        return partial_phi_partial_lambda;
    }
    static Eigen::VectorXd evalfrictionW(const Eigen::VectorXd &Dq_dot, const Eigen::VectorXd &lambda_f,
                                         const Eigen::VectorXd &mu, const Eigen::VectorXd &lambda_n,
                                         const Eigen::VectorXd &r) {
        int contact_num = lambda_n.size();
        Eigen::VectorXd w(contact_num);
        for (int i = 0; i < contact_num; ++i) {
            double scale_factor = r.segment(2 * i, 2).norm();
            double left_hand = Dq_dot.segment(2 * i, 2).norm();
            double right_hand = scale_factor * (mu(i) * lambda_n(i) - lambda_f.segment(2 * i, 2).norm());
            if (left_hand <= right_hand + 1e-10) {
                w(i) = 0;
            } else {
                w(i) = (left_hand - right_hand) / (mu(i) * lambda_n(i));
            }
        }
        return w;
    }
};

void MultiBody::constraintDetect() {
    auto &links = _skeleton->getLinks();
    int link_num = links.size();
    int link_id = link_num - 1;

    Kinematics::Link *last_link = _skeleton->getLink(link_num - 1).get();
    Kinematics::Joint *last_joint = _skeleton->getJoint(link_num - 1).get();
    // contact and friction constraint
    if (last_link->frame().origin().z() < -1.8) {
        Utils::println("contact origin={}", last_link->frame().origin());
        Eigen::Vector3f contact_point(last_link->frame().origin().x(), last_link->frame().origin().y(),
                                      last_link->frame().origin().z());
        Utils::Frame3f contact_frame(contact_point, Eigen::Matrix3f::Identity());
        SpatialVectord contact_normal;
        contact_normal.setZero();
        SpatialTransform<float> helper(last_joint->frame(), contact_frame);
        SpatialMatrixd X = helper.motionSpatialTransformAtoB().cast<double>();
        Eigen::Vector3d contact_normal3d =
            last_joint->frame().mapFromWorldToLocalVector(Eigen::Vector3f(0, 0, 1)).cast<double>();
        Eigen::Vector3d contact_tangent1 =
            last_joint->frame().mapFromWorldToLocalVector(Eigen::Vector3f(1, 0, 0)).cast<double>();
        Eigen::Vector3d contact_tangent2 =
            last_joint->frame().mapFromWorldToLocalVector(Eigen::Vector3f(0, 1, 0)).cast<double>();
        contact_normal.segment(3, 3) = contact_normal3d;

        MotionVectord contact_v = X * spatial_velocity[link_id];
        // Utils::println("contact normal={}", contact_normal);
        double epsilon = 1e-10;
        if (contact_v.norm() > epsilon && contact_v.dot(contact_normal) > epsilon) {
            // velocity and normal is in the same direction which indicates it will detach soon
            Utils::println("v={}, will detach soon", contact_v);
            return;
        }
        ContactFrictionConstraint constraint;
        // J_n = n^T (J_a - J_b)
        // Utils::println("X={}", X);
        // Utils::println("J_n={}", Jacobi[link_id]);
        constraint.contact.jacobi = contact_normal.transpose() * X * Jacobi[link_id];
        constraint.contact.normal = contact_normal;
        constraint.contact.lambda.resize(1);

        Eigen::Matrix<double, 6, 2> contact_tangent;
        contact_tangent.setZero();
        contact_tangent.block(3, 0, 3, 1) = contact_tangent1;
        contact_tangent.block(3, 1, 3, 1) = contact_tangent2;
        constraint.friction.tangent = contact_tangent;
        // J_f = tangent^T (J_a - J_b)
        constraint.friction.jacobi = contact_tangent.transpose() * X * Jacobi[link_id];
        constraint.friction.lambda.resize(2);

        // set mu
        constraint.mu.resize(1);
        constraint.mu(0) = 0.5;

        constraints.appendConstraint<ContactFrictionConstraint>(constraint);
    }
    // TODO: check joint limit constraint
}

Eigen::VectorXd MultiBody::nonsmoothNewton(double delta_t) {
    int newton_iters = 20;
    int DoF = _skeleton->degreeOfFreedom();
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
    std::vector<Eigen::VectorXd> q_dot(newton_iters, Eigen::VectorXd(DoF));
    std::vector<Eigen::VectorXd> q(newton_iters, Eigen::VectorXd(DoF));
    lambda[0].setZero();
    q_dot[0].setZero();
    q[0].setZero();
    // q[0] = generalized_position;

    Eigen::VectorXd q_dot_minus = generalized_velocity;
    Eigen::VectorXd f = generalized_force - C_term;
    Eigen::VectorXd q_dot_dot(DoF);
    q_dot_dot.setZero();

    for (int i = 0; i < newton_iters - 1; ++i) {
        auto ik_result = inverseKinematics(q_dot_dot, q_dot[i], q[i]);
        Eigen::MatrixXd M = calcInertiaTerm(ik_result.X, ik_result.joint_param);
        Eigen::MatrixXd H = M;
        // double r = 1;
        Eigen::MatrixXd J(constraint_num, DoF);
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
                Eigen::VectorXd C_n(contact_num);
                C_n.setZero();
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
                J.block(begin_index, 0, contact_num, DoF) =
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
                J.block(begin_index, 0, 2 * contact_num, DoF) = friction_jacobi;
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
                    J.block(begin_index, 0, jt.lowerLimitNum(), DoF) = jt.jacobi_lower;
                    begin_index += jt.lowerLimitNum();
                }
                if (jt.upperLimitNum()) {
                    J.block(begin_index, 0, jt.upperLimitNum(), DoF) = jt.jacobi_upper;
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
            for (int k = 0; k < DoF; ++k) {
                double ck = -(g_cur(k) - g_prev(k) + (M * delta_q_dot)(k)) / (delta_q_dot(k));
                H(k, k) -= std::min(0.0, ck);
            }
        }
        // Utils::println("H={}", H);
        Eigen::VectorXd b = (J * H.inverse() * g - h) / delta_t;
        // Utils::println("b={}", b);
        double t = 0.75;
        Eigen::VectorXd delta_lambda = (J * H.inverse() * J.transpose() + C).lu().solve(b);
        // Utils::println("delta_lambda={}", delta_lambda);
        Eigen::VectorXd delta_q_dot = H.inverse() * (J.transpose() * delta_lambda * delta_t - g);
        // Utils::println("delta_q_dot={}", delta_q_dot);
        lambda[i + 1] = lambda[i] + t * delta_lambda;
        q_dot[i + 1] = q_dot[i] + t * delta_q_dot;
        // q[i + 1] = q[i] + delta_t * q_dot[i + 1];
    }
    // Utils::println("final q_dot={}", q_dot[newton_iters - 1]);
    // Utils::println("final q={}", q[newton_iters - 1]);
    generalized_velocity = q_dot[newton_iters - 1];
    // return q[newton_iters - 1];
    return generalized_position + delta_t * generalized_velocity;
}

void MultiBody::initializeState() { updateConfiguration(generalized_position); }

void MultiBody::updateConfiguration(const Eigen::VectorXd &q) {
    for (auto it = _skeleton->getJoints().begin(); it != _skeleton->getJoints().end(); ++it) {
        int j_id = it->second->joint_id;
        int start_idx = joint_start_index[j_id];
        if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
            joint->rotate(q(start_idx), joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
            joint->rotate(q(start_idx), joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
            joint->translate(q(start_idx) * joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
            Utils::println("planar");
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::FloatingJoint>(it->second)) {
            Eigen::Matrix4f general_trans = Eigen::Matrix4f::Identity();
            Eigen::Matrix3f rot = Utils::getRotation<float>(q.segment(start_idx, 3).cast<float>());
            general_trans.block(0, 0, 3, 3) = rot;
            general_trans.block(0, 3, 3, 1) = q.segment(start_idx + 3, 3).cast<float>();
            joint->homogeneousTransformInRefFrame(general_trans, joint->frame());
        }
    }
}

void MultiBody::step(double delta_t) {
    auto t1 = std::chrono::high_resolution_clock::now();
    updateCurrentState();
    // constraintDetect();
    Eigen::VectorXd delta_q;
    if (constraints.size()) {
        Eigen::VectorXd next_q = nonsmoothNewton(delta_t);
        delta_q = next_q - generalized_position;
        generalized_position = next_q;
        constraints.clear();
    } else {
        // pid test
        // int DoF = _skeleton->degreeOfFreedom();
        // Eigen::VectorXd state(2 * DoF);
        // state.segment(0, DoF) = generalized_position;
        // state.segment(DoF, DoF) = generalized_velocity;
        // generalized_force = pid->updateInput(state, delta_t);

        generalized_accelerate = inertia_term.inverse() * (generalized_force - C_term);
        Utils::println("q_dot_dot={}", generalized_accelerate);
        generalized_velocity += generalized_accelerate * delta_t;
        delta_q = generalized_velocity * delta_t;
        generalized_position += delta_q;
    }
    auto t2 = std::chrono::high_resolution_clock::now();
    Utils::println("sim time={}", (t2 - t1).count());
    updateConfiguration(delta_q);
    auto t3 = std::chrono::high_resolution_clock::now();
    Utils::println("update time={}", (t3 - t2).count());
}

} // namespace PhysicsEngine
} // namespace Vernon

template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<double>;
template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
