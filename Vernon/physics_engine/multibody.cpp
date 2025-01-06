#include "multibody.h"
#include "logger/logger.h"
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
        Eigen::Vector3d com = links[link_name]->relativeOrigin().cast<double>();
        spatial_inertia[i] = spatialInertia<double>(links[link_name]->inertia(), com, links[link_name]->mass());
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
        param.XJ.block(3, 0, 3, 3) = -E * Utils::euclideanCross(translate);
        param.S.setIdentity();
        param.vJ = q_dot.segment(start_idx, dof);
    }
    return param;
}

template <typename T> MultibodyMinimalCoordinates<T>::MultibodyMinimalCoordinates(Kinematics::Skeleton *skeleton) {
    setSkeleton(skeleton);
}

template <typename T> const MotionVector<T> &MultibodyMinimalCoordinates<T>::spatialVelocity(int link_id) const {
    return spatial_velocity[link_id];
}

template <typename T> const Eigen::MatrixX<T> &MultibodyMinimalCoordinates<T>::jacobian(int link_id) const {
    return Jacobi[link_id];
}

template <typename T> void MultibodyMinimalCoordinates<T>::updateCurrentStateImpl() {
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
        // fix: direct use current frame info
        // Utils::Frame3f prev_joint_coord;
        // if (parent_idx) {
        //     prev_joint_coord = _skeleton->getJoint(parent_idx)->frame();
        // }
        // SpatialTransform<float> helper(prev_joint_coord, joints[joint_name]->frame());
        // ik_result.X[parent_idx][i] = helper.motionSpatialTransformAtoB().cast<double>();
        // joint runtime transform * basic transform from prev joint to current joint
        // [R^T  0 ][B^T*A   0 ] = [(B*R)^T*A    0     ]
        // [ 0  R^T][  0  B^T*A]   [   0      (B*R)^T*A]
        // [R*B_x, R*B_y R*B_z] = R*B
        // because R and B are all rotation matrix with the same axis, so R*B = B*R
        /// FIXME: floating joint/ball joint may exist risk, the rotation matrix could rotate with any axis, but in most
        /// case B is Identity matrix, so R*B=B*R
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

MultiBody::MultiBody(Kinematics::Skeleton *skeleton)
    : MultibodyMinimalCoordinates<double>(skeleton), PhysicsMaterial(PhysicsMaterialType::MultiBody) {}

void MultiBody::reset() {
    // recursive reset frame to rest frame
    auto base_link = _skeleton->getLink(0);
    base_link->frame() = base_link->restFrame();
    auto base_joint = _skeleton->getJoint(1);
    recursiveResetFrame(base_joint.get());
    base_joint->updateSelfAndSubTreeFrame(Utils::FrameUpdateRule::KeepWorldFrame);
}

void MultiBody::recursiveResetFrame(Utils::Transform3f *obj) {
    obj->frame() = obj->restFrame();
    for (auto &child : obj->children()) {
        recursiveResetFrame(child);
    }
}

void MultiBody::updateConfiguration(const Eigen::VectorXd &q_dot, const Eigen::VectorXd &q) {
    generalized_velocity = q_dot;
    generalized_position = q;
    // reset to rest frame
    reset();
    // update frame only
    Utils::Transform3f::UpdateAction action = Utils::Transform3f::FrameUpdate | Utils::Transform3f::SubTreeUpdate;
    for (auto it = _skeleton->getJoints().begin(); it != _skeleton->getJoints().end(); ++it) {
        int j_id = it->second->joint_id;
        int start_idx = joint_start_index[j_id];
        Utils::Frame3f rest_frame = it->second->restFrame();
        if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
            joint->rotate(q(start_idx), joint->axis(), action);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
            joint->rotate(q(start_idx), joint->axis(), action);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
            joint->translate(q(start_idx) * joint->axis(), action);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
            Utils::println("planar");
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::FloatingJoint>(it->second)) {
            Eigen::Matrix4f general_trans = Eigen::Matrix4f::Identity();
            Eigen::Matrix3f rot = Utils::getRotation<float>(q.segment(start_idx, 3).cast<float>());
            general_trans.block(0, 0, 3, 3) = rot;
            general_trans.block(0, 3, 3, 1) = q.segment(start_idx + 3, 3).cast<float>();
            joint->homogeneousTransformInRefFrame(general_trans, joint->frame(), action);
        }
    }
}

void MultiBody::updateCurrentState() { MultibodyMinimalCoordinates<double>::updateCurrentStateImpl(); }

void MultiBody::step(double delta_t) {
    // pid test
    // int DoF = _skeleton->degreeOfFreedom();
    // Eigen::VectorXd state(2 * DoF);
    // state.segment(0, DoF) = generalized_position;
    // state.segment(DoF, DoF) = generalized_velocity;
    // generalized_force = pid->updateInput(state, delta_t);

    generalized_accelerate = inertia_term.inverse() * (generalized_force - C_term);
    Utils::println("q_dot_dot={}", generalized_accelerate);
    Eigen::VectorXd next_q_dot = generalized_velocity + generalized_accelerate * delta_t;
    Eigen::VectorXd next_q = generalized_position + next_q_dot * delta_t;
    // update transform
    updateConfiguration(next_q_dot, next_q);
}

} // namespace PhysicsEngine
} // namespace Vernon

template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<double>;
template class Vernon::PhysicsEngine::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
