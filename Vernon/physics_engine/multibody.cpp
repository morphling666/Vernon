#include "multibody.h"
#include "logger/logger.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include "utils/utils.h"
#include <memory>

namespace vernon {
namespace physics {

template <typename T> void MultibodyMinimalCoordinates<T>::setSkeleton(kinematics::Skeleton *skeleton) {
    _skeleton = skeleton;
    if (!_skeleton)
        return;
    int DoF = _skeleton->degreeOfFreedom();
    int config_lenth = _skeleton->configLength();

    configuration.resize(config_lenth);
    generalized_velocity.resize(DoF);
    generalized_accelerate.resize(DoF);
    generalized_force.resize(DoF);

    C_term.resize(DoF);
    // init to zero
    configuration.setZero();
    generalized_velocity.setZero();
    generalized_accelerate.setZero();
    generalized_force.setZero();

    auto &links = _skeleton->links();
    auto &joints = _skeleton->joints();

    int link_num = links.size();
    // external_force.resize(link_num);
    spatial_velocity.resize(link_num);
    spatial_accelerate.resize(link_num);
    spatial_inertia.resize(link_num);

    Jacobi.resize(link_num);
    // J_dot.resize(link_num);
    X.resize(link_num);
    XT.resize(link_num);
    rest_origin.resize(link_num);
    rest_orient.resize(link_num);

    for (int i = 0; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        Eigen::Vector3d com = links[link_name]->relativeOrigin().cast<double>();
        spatial_inertia[i] = spatialInertia<double>(links[link_name]->inertia(), com, links[link_name]->mass());
        utils::println("link: {}, id={}, intertia={}", link_name, i, spatial_inertia[i]);
        X[i].resize(link_num);
        Jacobi[i].resize(6, DoF);
        // J_dot[i].resize(6, DoF);
        spatial_velocity[i].setZero();
        spatial_accelerate[i].setZero();
        // external_force[i].setZero();
        if (i > 0) {
            int parent_idx = _skeleton->parent_link[i];
            utils::Frame3f parent_frame;
            if (parent_idx) {
                parent_frame = _skeleton->getJointById(parent_idx)->restFrame();
            }
            const utils::Frame3f &joint_frame = joints[joint_name]->restFrame();
            SpatialTransform<float> helper(parent_frame, joint_frame);
            XT[i] = helper.motionSpatialTransformAtoB().cast<double>();

            rest_origin[i] = parent_frame.mapFromWorldToLocalPosition(joint_frame.worldOrigin()).cast<double>();
            for (int dim = 0; dim < 3; ++dim) {
                rest_orient[i].col(dim) =
                    parent_frame.mapFromWorldToLocalVector(joint_frame.worldAxis(dim)).cast<double>();
            }
            // rest_origin[i] = joints[joint_name]->relativeOrigin().cast<double>();
            // rest_orient[i] = joints[joint_name]->relativeAxis().cast<double>();
        }
    }
    int idx = 0;
    int config_idx = 0;
    joint_start_index.resize(joints.size() + 1);
    joint_config_start_index.resize(joints.size() + 1);
    joint_start_index[0] = 0;
    joint_config_start_index[0] = 0;

    for (int i = 1; i <= joints.size(); ++i) {
        joint_start_index[i] = idx;
        joint_config_start_index[i] = config_idx;
        utils::println("joint name={}, id={}, dof={}", _skeleton->getJointById(i)->name(), i,
                       _skeleton->getJointById(i)->degreeOfFreedom());
        // joint dof
        idx += _skeleton->getJointById(i)->degreeOfFreedom();
        // joint config
        config_idx += _skeleton->getJointById(i)->configLength();
    }
}

template <typename T>
JointParam<T> MultibodyMinimalCoordinates<T>::calcJointParam(int joint_id, const Eigen::VectorX<T> &q,
                                                             const Eigen::VectorX<T> &gv) const {
    kinematics::Joint *joint = _skeleton->getJointById(joint_id);
    int start_idx = joint_start_index[joint_id];
    int config_idx = joint_config_start_index[joint_id];
    int dof = joint->degreeOfFreedom();
    JointParam<T> param(dof);
    if (auto jo = dynamic_cast<kinematics::ContinousJoint *>(joint)) {
        Eigen::Vector3<T> axis = jo->axis().cast<T>();
        param.S.block(0, 0, 3, 1) = axis;
        // Eigen::Matrix3<T> E = Eigen::AngleAxis<T>(q(start_idx), axis).toRotationMatrix().transpose();
        // param.XJ.block(0, 0, 3, 3) = E;
        // param.XJ.block(3, 3, 3, 3) = std::move(E);
        // new impl
        Eigen::Matrix3<T> R = Eigen::AngleAxis<T>(q(config_idx), axis).toRotationMatrix() * rest_orient[joint_id];
        Eigen::Matrix3<T> RT = R.transpose();
        param.XJ.block(0, 0, 3, 3) = RT;
        param.XJ.block(3, 3, 3, 3) = RT;
        param.XJ.block(3, 0, 3, 3) = -RT * utils::euclideanCross(rest_origin[joint_id]);

        param.vJ = param.S * gv(start_idx);
    } else if (auto jo = dynamic_cast<kinematics::RevoluteJoint *>(joint)) {
        Eigen::Vector3<T> axis = jo->axis().cast<T>();
        param.S.block(0, 0, 3, 1) = axis;
        // Eigen::Matrix3<T> E = Eigen::AngleAxis<T>(q(start_idx), axis).toRotationMatrix().transpose();
        // param.XJ.block(0, 0, 3, 3) = E;
        // param.XJ.block(3, 3, 3, 3) = E;
        // new impl
        Eigen::Matrix3<T> R = Eigen::AngleAxis<T>(q(config_idx), axis).toRotationMatrix() * rest_orient[joint_id];
        Eigen::Matrix3<T> RT = R.transpose();
        param.XJ.block(0, 0, 3, 3) = RT;
        param.XJ.block(3, 3, 3, 3) = RT;
        param.XJ.block(3, 0, 3, 3) = -RT * utils::euclideanCross(rest_origin[joint_id]);
        param.vJ = param.S * gv(start_idx);
    } else if (auto jo = dynamic_cast<kinematics::PrismaticJoint *>(joint)) {
        Eigen::Vector3<T> axis = jo->axis().cast<T>();
        param.S.block(3, 0, 3, 1) = axis;
        param.XJ.setIdentity();
        Eigen::Vector3<T> offset = q(config_idx) * axis;
        // param.XJ.block(3, 0, 3, 3) = -utils::euclideanCross(offset);
        // new impl
        Eigen::Matrix3<T> RT = rest_orient[joint_id].transpose();
        param.XJ.block(0, 0, 3, 3) = RT;
        param.XJ.block(3, 3, 3, 3) = RT;
        param.XJ.block(3, 0, 3, 3) =
            -RT * utils::euclideanCross<T>(rest_origin[joint_id] + rest_orient[joint_id] * offset);
        param.vJ = param.S * gv.segment(start_idx, dof);
    } else if (auto jo = dynamic_cast<kinematics::FixedJoint *>(joint)) {
        param.XJ.setIdentity();
        param.S_comp.setIdentity();
    } else if (auto jo = dynamic_cast<kinematics::SphericalJoint *>(joint)) {
        Eigen::Quaternion<T> orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
        Eigen::Matrix3<T> R = orient.toRotationMatrix() * rest_orient[joint_id];
        Eigen::Matrix3<T> RT = R.transpose();
        param.XJ.block(0, 0, 3, 3) = RT;
        param.XJ.block(3, 3, 3, 3) = RT;
        param.XJ.block(3, 0, 3, 3) = -RT * utils::euclideanCross(rest_origin[joint_id]);
        param.S.block(0, 0, 3, 3).setIdentity();
        param.vJ = param.S * gv.template segment<3>(start_idx);
    } else if (auto jo = dynamic_cast<kinematics::FloatingJoint *>(joint)) {
        Eigen::Quaternion<T> orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
        Eigen::Vector3<T> translate = q.template segment<3>(config_idx + 4);
        SpatialMatrix<T> rotation(SpatialMatrix<T>::Zero());
        // Eigen::Matrix3<T> E = orient.toRotationMatrix().transpose();
        // rotation.block(0, 0, 3, 3) = E;
        // rotation.block(3, 3, 3, 3) = E;
        // param.XJ.block(0, 0, 3, 3) = E;
        // param.XJ.block(3, 3, 3, 3) = std::move(E);
        // param.XJ.block(3, 0, 3, 3) = -E * utils::euclideanCross(translate);
        // new impl
        Eigen::Matrix3<T> R = orient.toRotationMatrix() * rest_orient[joint_id];
        Eigen::Matrix3<T> RT = R.transpose();
        rotation.block(0, 0, 3, 3) = RT;
        rotation.block(3, 3, 3, 3) = RT;

        param.XJ.block(0, 0, 3, 3) = RT;
        param.XJ.block(3, 3, 3, 3) = RT;
        param.XJ.block(3, 0, 3, 3) =
            -RT * utils::euclideanCross<T>(rest_origin[joint_id] + rest_orient[joint_id] * translate);
        // always make gv in identity frame
        // param.XJ.block(0, 0, 3, 3).setIdentity();
        // param.XJ.block(3, 3, 3, 3).setIdentity();
        // param.XJ.block(3, 0, 3, 3) = -utils::euclideanCross<T>(translate);

        param.S.setIdentity();
        param.vJ = gv.template segment<6>(start_idx);
    }
    return param;
}

template <typename T> MultibodyMinimalCoordinates<T>::MultibodyMinimalCoordinates(kinematics::Skeleton *skeleton) {
    setSkeleton(skeleton);
}

template <typename T>
void MultibodyMinimalCoordinates<T>::setJointGeneralizedForce(int jid, const Eigen::VectorX<T> &j_tau) {
    generalized_force.segment(joint_start_index[jid], _skeleton->getJointById(jid)->degreeOfFreedom()) = j_tau;
}

template <typename T> const MotionVector<T> &MultibodyMinimalCoordinates<T>::spatialVelocity(int link_id) const {
    return spatial_velocity[link_id];
}

template <typename T> const Eigen::MatrixX<T> &MultibodyMinimalCoordinates<T>::jacobian(int link_id) const {
    return Jacobi[link_id];
}

template <typename T>
const SpatialMatrix<T> &MultibodyMinimalCoordinates<T>::spatialTransform(int from_id, int to_id) const {
    return X[from_id][to_id];
}

template <typename T>
std::pair<int, int> MultibodyMinimalCoordinates<T>::stateOffset(const std::string &joint_name) const {
    const auto *joint = _skeleton->getJointByName(joint_name);
    return {joint_config_start_index[joint->joint_id], joint_start_index[joint->joint_id]};
}

template <typename T> void MultibodyMinimalCoordinates<T>::updateCurrentStateImpl() {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->links().size();
    const Eigen::VectorX<T> &q = configuration;
    const Eigen::VectorX<T> &gv = generalized_velocity;

    Eigen::VectorX<T> gv_dot(DoF);
    gv_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(gv_dot, gv, q);
    // update transform, jacobi, spatial_velocity, C_term and inertia_term
    X = std::move(ik_result.X);
    Jacobi = std::move(ik_result.Jacobi);
    spatial_velocity = std::move(ik_result.v);
    C_term = std::move(ik_result.tau);
    inertia_term = calcInertiaTerm(X, ik_result.joint_param, q);
}

template <typename T>
IKResult<T> MultibodyMinimalCoordinates<T>::inverseKinematics(const std::vector<SpatialMatrix<T>> &sp_inertia,
                                                              const Eigen::VectorX<T> &gv_dot,
                                                              const Eigen::VectorX<T> &gv,
                                                              const Eigen::VectorX<T> &q) const {

    int DoF = _skeleton->degreeOfFreedom();

    auto &links = _skeleton->links();
    auto &joints = _skeleton->joints();
    int link_num = links.size();
    // for (int i = 0; i < link_num; ++i) {
    //     fx[i].setZero();
    // }
    IKResult<T> ik_result(link_num, DoF);
    std::vector<MotionVector<T>> &v = ik_result.v;
    std::vector<MotionVector<T>> a(link_num);
    std::vector<ForceVector<T>> f(link_num);

    Eigen::Vector3<T> g(0, 0, -gravity_acc);
    v[0].setZero();
    a[0].setZero();
    a[0].template segment<3>(3) = -g;

    for (int i = 1; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        ik_result.joint_param[i] = calcJointParam(i, q, gv);
        JointParam<T> &param = ik_result.joint_param[i];

        int parent_idx = _skeleton->parent_link[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        // fix: direct use current frame info
        // utils::Frame3f prev_joint_coord;
        // if (parent_idx) {
        //     prev_joint_coord = _skeleton->getJoint(parent_idx)->frame();
        // }
        // SpatialTransform<float> helper(prev_joint_coord, joints[joint_name]->frame());
        // ik_result.X[parent_idx][i] = helper.motionSpatialTransformAtoB().cast<double>();
        // joint runtime transform * basic transform from prev joint to current joint
        // [][    B^T*A       0  ] [w]
        // [][-B^T*A*[rx]   B^T*A] [v]
        // [R^T  0 ][B^T*A   0 ] = [(B*R)^T*A    0     ]
        // [ 0  R^T][  0  B^T*A]   [   0      (B*R)^T*A]
        // [R*B_x, R*B_y R*B_z] = R*B
        // because R and B are all rotation matrix with the same axis, so R*B = B*R
        /// FIXME: floating joint/ball joint may exist risk, the rotation matrix could rotate with any axis, but in most
        /// case B is Identity matrix, so R*B=B*R
        ik_result.X[parent_idx][i] = param.XJ; // * XT[i];
        ik_result.X[i][parent_idx] = spatialTransformReverse<T>(ik_result.X[parent_idx][i]);
        if (parent_idx) {
            ik_result.X[0][i] = ik_result.X[parent_idx][i] * ik_result.X[0][parent_idx];
            ik_result.X[i][0] = spatialTransformReverse<T>(ik_result.X[0][i]);
        }
        v[i] = ik_result.X[parent_idx][i] * v[parent_idx] + param.vJ;
        a[i] = ik_result.X[parent_idx][i] * a[parent_idx] + param.S * gv_dot.segment(start_idx, dof) + param.cJ +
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
            int parent_dof = _skeleton->getJointById(parent_idx)->degreeOfFreedom();
            ik_result.X[parent_idx][i] = ik_result.X[0][i] * ik_result.X[parent_idx][0];
            // utils::println("{} to {}, X={}", parent_idx, i, ik_result.X[parent_idx][i]);
            ik_result.Jacobi[i].block(0, start_idx, 6, parent_dof) =
                ik_result.X[parent_idx][i] * ik_result.joint_param[parent_idx].S;
            // J_dot[i].block(0, start_idx, 6, parent_dof) =
            //     (X[parent_idx][0] * spatialCross(v[parent_idx]) - spatialCross(v[0]) * X[parent_idx][0]) *
            //         joint_param[parent_idx].S +
            //     X[parent_idx][0] * spatialCross(v[parent_idx]) * joint_param[parent_idx].S;
            parent_idx = _skeleton->parent_link[parent_idx];
        }
        // f = Ia + v x^* I v
        // [wx vx][I 0][w]=[wxI vxm][w]=[wxIw]
        // [0  wx][0 m][v] [0   wxm][v] [wxmv]
        // [wx  vx][I - mcxcx  mcx][w]=[wxI-mwxcxcx-mvxcx  mwxcx+mvx][w]=[wxIw-mwxcxcxw-mvxcxw+mwxcxv]
        // [0   wx][  -mcx       m][v] [-mwxcx             mwx      ][v]
        // ForceVector<T> f_net = sp_inertia * a[i] + spatialCrossStar<T>(v[i]) * sp_inertia * v[i];
        // if (std::dynamic_pointer_cast<kinematics::FloatingJoint>(_skeleton->getJoint(i))) {
        //     // torque = I * w_dot + w x I*w
        //     Eigen::Matrix3<T> I = sp_inertia.block(0, 0, 3, 3);
        //     Eigen::Vector3<T> angular_v = v[i].segment(0, 3);
        //     Eigen::Vector3<T> linear_v = v[i].segment(3, 3);
        //     f_net.segment(0, 3) = I * a[i].segment(0, 3) + utils::euclideanCross<T>(angular_v) * I * angular_v;
        //     Eigen::Matrix3<T> m = sp_inertia.block(3, 3, 3, 3);
        //     f_net.segment(3, 3) = m * a[i].segment(3, 3);
        // }
        ForceVector<T> f_net = sp_inertia[i] * a[i] + spatialCrossStar<T>(v[i]) * sp_inertia[i] * v[i];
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
IKResult<T> MultibodyMinimalCoordinates<T>::inverseKinematics(const Eigen::VectorX<T> &gv_dot,
                                                              const Eigen::VectorX<T> &gv,
                                                              const Eigen::VectorX<T> &q) const {
    return inverseKinematics(spatial_inertia, gv_dot, gv, q);
}

template <typename T>
Eigen::MatrixX<T>
MultibodyMinimalCoordinates<T>::calcInertiaTerm(const std::vector<std::vector<SpatialMatrix<T>>> &transform,
                                                const std::vector<JointParam<T>> &joint_param,
                                                const Eigen::VectorX<T> &q) const {
    int DoF = _skeleton->degreeOfFreedom();
    Eigen::MatrixX<T> H(DoF, DoF);
    H.setZero();
    auto &links = _skeleton->links();
    auto &joints = _skeleton->joints();
    int link_num = links.size();
    std::vector<SpatialMatrix<T>> Ic(link_num);
    for (int i = 1; i < link_num; ++i) {
        // Ic[i] = calcSpatialInertia(i, q);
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
        int dof = _skeleton->getJointById(i)->degreeOfFreedom();
        H.block(start_idx, start_idx, dof, dof) = param.S.transpose() * F;
        int j = i;
        parent_idx = _skeleton->parent_link[j];
        while (parent_idx) {
            F = spatialTransformStar<T>(transform[j][parent_idx]) * F;
            j = parent_idx;
            int j_start_idx = joint_start_index[j];
            int j_dof = _skeleton->getJointById(j)->degreeOfFreedom();
            H.block(start_idx, j_start_idx, dof, j_dof) = F.transpose() * joint_param.at(j).S;
            H.block(j_start_idx, start_idx, j_dof, dof) = H.block(start_idx, j_start_idx, dof, j_dof).transpose();
            parent_idx = _skeleton->parent_link[j];
        }
    }
    return H;
}

template <typename T>
FKResult<T> MultibodyMinimalCoordinates<T>::forwardKinematics(const Eigen::VectorX<T> &tau, const Eigen::VectorX<T> &gv,
                                                              const Eigen::VectorX<T> &q) const {
    int DoF = _skeleton->degreeOfFreedom();
    FKResult<T> fk_result;
    Eigen::VectorX<T> zero_gv_dot(DoF);
    zero_gv_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(zero_gv_dot, gv, q);
    fk_result.C_term = std::move(ik_result.tau);
    fk_result.inertia_term = calcInertiaTerm(ik_result.X, ik_result.joint_param, q);
    fk_result.gv_dot = fk_result.inertia_term.inverse() * (tau - fk_result.C_term);
    return fk_result;
}

MultiBody::MultiBody(kinematics::Skeleton *skeleton)
    : MultibodyMinimalCoordinates<double>(skeleton), PhysicsBody(PhysicsBodyType::MultiBody) {}

void MultiBody::reset() {
    // recursive reset frame to rest frame
    kinematics::Link *base_link = _skeleton->getLinkById(0);
    base_link->frame() = base_link->restFrame();
    kinematics::Joint *base_joint = _skeleton->getJointById(1);
    recursiveResetFrame(base_joint);
    base_joint->updateSelfAndSubTreeFrame(utils::FrameUpdateRule::KeepWorldFrame);
}

double MultiBody::mass() const {
    double m = 0;
    for (auto &link : _skeleton->links()) {
        m += link.second->mass();
    }
    return m;
}

Eigen::Matrix3d MultiBody::inertia() const {
    Eigen::Matrix3d I(Eigen::Matrix3d::Zero());
    Eigen::Vector3d com = centerOfMass();
    for (auto &link : _skeleton->links()) {
        double m = link.second->mass();
        Eigen::Vector3d d = link.second->frame().worldOrigin().cast<double>() - com;
        Eigen::Matrix3d orient = link.second->frame().worldAxis().cast<double>();
        I += orient * link.second->inertia() * orient.transpose() +
             m * (d.dot(d) * Eigen::Matrix3d::Identity() - d * d.transpose());
    }
    return I;
}

Eigen::Vector3d MultiBody::centerOfMass() const {
    Eigen::Vector3d com(0, 0, 0);
    for (auto &link : _skeleton->links()) {
        com += link.second->mass() * link.second->frame().worldOrigin().cast<double>();
    }
    return com / mass();
}

void MultiBody::recursiveResetFrame(utils::Transform3f *obj) {
    obj->frame() = obj->restFrame();
    for (auto &child : obj->children()) {
        recursiveResetFrame(child);
    }
}

void MultiBody::updateConfiguration(const Eigen::VectorXd &gv, const Eigen::VectorXd &q) {
    generalized_velocity = gv;
    configuration = q;
    // reset to rest frame
    reset();
    // update frame only
    for (auto it = _skeleton->joints().begin(); it != _skeleton->joints().end(); ++it) {
        int j_id = it->second->joint_id;
        int config_idx = joint_config_start_index[j_id];
        const auto &jt = it->second;
        if (auto joint = std::dynamic_pointer_cast<physics::kinematics::RevoluteJoint>(jt)) {
            joint->rotate(q(config_idx), joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<physics::kinematics::ContinousJoint>(jt)) {
            joint->rotate(q(config_idx), joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<physics::kinematics::PrismaticJoint>(jt)) {
            joint->translate(q(config_idx) * joint->axis());
        } else if (auto joint = std::dynamic_pointer_cast<physics::kinematics::PlanarJoint>(jt)) {
            utils::println("planar");
        } else if (auto joint = std::dynamic_pointer_cast<physics::kinematics::SphericalJoint>(jt)) {
            Eigen::Quaternionf orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            joint->rotate(orient.toRotationMatrix());
        } else if (auto joint = std::dynamic_pointer_cast<physics::kinematics::FloatingJoint>(jt)) {
            Eigen::Quaternionf orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix4f general_trans = Eigen::Matrix4f::Identity();
            general_trans.block(0, 0, 3, 3) = orient.toRotationMatrix();
            general_trans.block(0, 3, 3, 1) = q.segment<3>(config_idx + 4).cast<float>();
            joint->homogeneousTransform(general_trans);
        }
    }
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> MultiBody::integration(const Eigen::VectorXd &q, const Eigen::VectorXd &gv,
                                                                   const Eigen::VectorXd &delta_gv,
                                                                   double delta_t) const {
    Eigen::VectorXd next_configuration = q;
    Eigen::VectorXd next_gv = gv;
    for (auto it = _skeleton->joints().begin(); it != _skeleton->joints().end(); ++it) {
        int j_id = it->second->joint_id;
        int start_idx = joint_start_index[j_id];
        int config_idx = joint_config_start_index[j_id];
        const auto &jt = it->second;
        if (auto joint = std::dynamic_pointer_cast<kinematics::SphericalJoint>(jt)) {
            Eigen::Vector3d delta_w = delta_gv.segment<3>(start_idx);
            Eigen::Quaterniond orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix3d cur_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) += delta_w;
            Eigen::Vector3d angular_velocity = cur_rot * next_gv.segment<3>(start_idx);
            Eigen::Quaterniond omega(0, angular_velocity.x(), angular_velocity.y(), angular_velocity.z());
            Eigen::Quaterniond orient_dot(0.5 * (omega * orient).coeffs());
            orient.coeffs() += delta_t * orient_dot.coeffs();
            orient.normalize();

            next_configuration(config_idx) = orient.w();
            next_configuration(config_idx + 1) = orient.x();
            next_configuration(config_idx + 2) = orient.y();
            next_configuration(config_idx + 3) = orient.z();
            Eigen::Matrix3d new_rot = orient.toRotationMatrix();
            next_gv.segment<3>(start_idx) = new_rot.transpose() * angular_velocity;
        } else if (auto joint = std::dynamic_pointer_cast<kinematics::FloatingJoint>(jt)) {
            // w and v in current frame
            Eigen::Vector3d delta_w = delta_gv.segment<3>(start_idx);
            Eigen::Vector3d delta_v = delta_gv.segment<3>(start_idx + 3);
            Eigen::Quaterniond orient(q(config_idx), q(config_idx + 1), q(config_idx + 2), q(config_idx + 3));
            Eigen::Matrix3d cur_rot = orient.toRotationMatrix();
            // intergrate on generalized velocity
            next_gv.segment<3>(start_idx) += delta_w;
            next_gv.segment<3>(start_idx + 3) += delta_v;
            // next w and v in current frame
            Eigen::Vector3d angular_velocity = cur_rot * next_gv.segment<3>(start_idx);
            Eigen::Vector3d linear_velocity = cur_rot * next_gv.segment<3>(start_idx + 3);
            // orient_dot = omega*orient/2
            Eigen::Quaterniond omega(0, angular_velocity.x(), angular_velocity.y(), angular_velocity.z());
            Eigen::Quaterniond orient_dot(0.5 * (omega * orient).coeffs());
            orient.coeffs() += delta_t * orient_dot.coeffs();
            orient.normalize();

            next_configuration(config_idx) = orient.w();
            next_configuration(config_idx + 1) = orient.x();
            next_configuration(config_idx + 2) = orient.y();
            next_configuration(config_idx + 3) = orient.z();
            Eigen::Matrix3d new_rot = orient.toRotationMatrix();
            // update w and v in new orient
            next_gv.segment<3>(start_idx) = new_rot.transpose() * angular_velocity;
            next_gv.segment<3>(start_idx + 3) = new_rot.transpose() * linear_velocity;
            // update translate
            next_configuration.segment<3>(config_idx + 4) += (linear_velocity * delta_t);
        } else {
            int dof = jt->degreeOfFreedom();
            next_gv.segment(start_idx, dof) += delta_gv.segment(start_idx, dof);
            next_configuration.segment(config_idx, dof) += next_gv.segment(start_idx, dof) * delta_t;
        }
    }
    return {next_gv, next_configuration};
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> MultiBody::integration(const Eigen::VectorXd &delta_gv, double delta_t) {
    return integration(configuration, generalized_velocity, delta_gv, delta_t);
}

void MultiBody::updateCurrentState() { MultibodyMinimalCoordinates<double>::updateCurrentStateImpl(); }

void MultiBody::step(double delta_t) {
    // pid test
    // int DoF = _skeleton->degreeOfFreedom();
    // Eigen::VectorXd state(2 * DoF);
    // state.segment(0, DoF) = generalized_position;
    // state.segment(DoF, DoF) = generalized_velocity;
    // generalized_force = pid->updateInput(state, delta_t);
    // utils::println("inertia_term={}", inertia_term);
    // utils::println("inertia_term inverse={}", inertia_term.inverse());
    // utils::println("generalized_force={}", generalized_force);
    // utils::println("C_term={}", C_term);
    // [  q_dot  ] = [  q_dot ]
    // [q_dot_dot]   [M-1(f-C)]
    // x_dot = f(x, u)
    // x(n) + delta_x = x(n) + hf(x(n) + delta_x) = x(n) + h(f(x) + delta_x*df(n)/dx)
    // (I - hdf(x(n))/dx) = hf(x)
    generalized_accelerate = inertia_term.inverse() * (generalized_force - C_term);
    utils::println("gv_dot={}", generalized_accelerate);
    // update transform
    auto [next_gv, next_configuration] = integration(generalized_accelerate * delta_t, delta_t);
    updateConfiguration(next_gv, next_configuration);
}

} // namespace physics
} // namespace vernon

template class vernon::physics::MultibodyMinimalCoordinates<double>;
template class vernon::physics::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
