#include "multibody.h"
#include "logger/logger.h"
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
    configuration = _skeleton->kinematicGraph().restConfiguration().template cast<T>();
    generalized_velocity.setZero();
    generalized_accelerate.setZero();
    generalized_force.setZero();

    int link_num = static_cast<int>(_skeleton->links().size());
    spatial_velocity.resize(link_num);
    spatial_accelerate.resize(link_num);
    spatial_inertia.resize(link_num);

    Jacobi.resize(link_num);
    X.resize(link_num);

    for (int i = 0; i < link_num; ++i) {
        kinematics::Link *link = _skeleton->getLinkById(i);
        Eigen::Vector3d com = link->relativeOrigin().cast<double>();
        spatial_inertia[i] = spatialInertia<double>(link->inertia(), com, link->mass());

        X[i].resize(link_num);
        Jacobi[i].resize(6, DoF);
        spatial_velocity[i].setZero();
        spatial_accelerate[i].setZero();
    }
    int idx = 0;
    int config_idx = 0;
    joint_start_index.resize(link_num);
    joint_config_start_index.resize(link_num);
    joint_start_index[0] = 0;
    joint_config_start_index[0] = 0;

    for (int i = 1; i < link_num; ++i) {
        joint_start_index[i] = idx;
        joint_config_start_index[i] = config_idx;
        const kinematics::Joint *joint = _skeleton->getJointById(i);
        idx += joint->degreeOfFreedom();
        config_idx += joint->configLength();
    }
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
    int link_num = static_cast<int>(_skeleton->links().size());
    const Eigen::VectorX<T> &q = configuration;
    const Eigen::VectorX<T> &gv = generalized_velocity;

    Eigen::VectorX<T> gv_dot(DoF);
    gv_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(gv_dot, gv, q);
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
    int link_num = static_cast<int>(_skeleton->links().size());

    IKResult<T> ik_result(link_num, DoF);
    std::vector<MotionVector<T>> &v = ik_result.v;
    std::vector<MotionVector<T>> a(link_num);
    std::vector<ForceVector<T>> f(link_num);

    Eigen::Vector3<T> g(0, 0, -gravity_acc);
    v[0].setZero();
    a[0].setZero();
    a[0].template segment<3>(3) = -g;
    const auto &kinematic_graph = _skeleton->kinematicGraph();
    for (int i = 1; i < link_num; ++i) {
        int start_idx = joint_start_index[i];
        ik_result.joint_param[i] = kinematic_graph.calcJointKinematics<T>(i, q, gv);
        JointKinematics<T> &param = ik_result.joint_param[i];

        int parent_idx = _skeleton->parentLink(i);
        int dof = _skeleton->getJointById(i)->degreeOfFreedom();

        // Featherstone: X[λ(i)][i] = XJ(q_i) * XT(i)
        ik_result.X[parent_idx][i] = param.XJ * kinematic_graph.treeTransform<T>(i);
        ik_result.X[i][parent_idx] = spatialTransformReverse<T>(ik_result.X[parent_idx][i]);
        if (parent_idx) {
            ik_result.X[0][i] = ik_result.X[parent_idx][i] * ik_result.X[0][parent_idx];
            ik_result.X[i][0] = spatialTransformReverse<T>(ik_result.X[0][i]);
        }
        v[i] = ik_result.X[parent_idx][i] * v[parent_idx] + param.vJ;
        a[i] = ik_result.X[parent_idx][i] * a[parent_idx] + param.S * gv_dot.segment(start_idx, dof) + param.cJ +
               spatialCross<T>(v[i]) * param.vJ;
        // calculate Jacobian
        // v_{i} = X[parent][i] * v_{parent} + S_{i} * q_dot_{i}
        // x[3] = X[2][3]v[2] + S[3]*q[3]
        // x[3] = X[2][3]X[1][2]v[1] + X[2][3]*q[2]+S[3]*q[3];
        // x[3] = X[2][3]X[1][2]X[0][1]x[0] + X[1][3]*q[1]
        // v_{i} = J_{i} * q_dot
        // J_{i} = [.., X[parent][i] * S_{parent}, S_{i}, 0, 0]
        ik_result.Jacobi[i].block(0, start_idx, 6, dof) = param.S;
        int p = parent_idx;
        while (p) {
            int p_start = joint_start_index[p];
            int parent_dof = _skeleton->getJointById(p)->degreeOfFreedom();
            ik_result.X[p][i] = ik_result.X[0][i] * ik_result.X[p][0];
            ik_result.Jacobi[i].block(0, p_start, 6, parent_dof) = ik_result.X[p][i] * ik_result.joint_param[p].S;
            p = _skeleton->parentLink(p);
        }
        ForceVector<T> f_net = sp_inertia[i] * a[i] + spatialCrossStar<T>(v[i]) * sp_inertia[i] * v[i];
        f[i] = f_net;
    }

    for (int i = link_num - 1; i >= 1; --i) {
        JointKinematics<T> &param = ik_result.joint_param[i];
        int start_idx = joint_start_index[i];
        int dof = _skeleton->getJointById(i)->degreeOfFreedom();
        // \tau = S^T f
        ik_result.tau.segment(start_idx, dof) = param.S.transpose() * f[i];
        int parent_idx = _skeleton->parentLink(i);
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
                                                const std::vector<JointKinematics<T>> &joint_param,
                                                const Eigen::VectorX<T> &q) const {
    int DoF = _skeleton->degreeOfFreedom();
    Eigen::MatrixX<T> H(DoF, DoF);
    H.setZero();
    int link_num = static_cast<int>(_skeleton->links().size());
    std::vector<SpatialMatrix<T>> Ic(link_num);
    for (int i = 1; i < link_num; ++i) {
        Ic[i] = spatial_inertia[i];
    }
    for (int i = link_num - 1; i >= 1; --i) {
        int parent_idx = _skeleton->parentLink(i);
        if (parent_idx) {
            Ic[parent_idx] =
                Ic[parent_idx] + spatialTransformStar<T>(transform[i][parent_idx]) * Ic[i] * transform[parent_idx][i];
        }
        const JointKinematics<T> &param = joint_param.at(i);
        Eigen::MatrixX<T> F = Ic[i] * param.S;
        int start_idx = joint_start_index[i];
        int dof = _skeleton->getJointById(i)->degreeOfFreedom();
        H.block(start_idx, start_idx, dof, dof) = param.S.transpose() * F;
        int j = i;
        int p = _skeleton->parentLink(j);
        while (p) {
            F = spatialTransformStar<T>(transform[j][p]) * F;
            j = p;
            int j_start_idx = joint_start_index[j];
            int j_dof = _skeleton->getJointById(j)->degreeOfFreedom();
            H.block(start_idx, j_start_idx, dof, j_dof) = F.transpose() * joint_param.at(j).S;
            H.block(j_start_idx, start_idx, j_dof, dof) = H.block(start_idx, j_start_idx, dof, j_dof).transpose();
            p = _skeleton->parentLink(j);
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

void MultiBody::reset() { _skeleton->pose(_skeleton->kinematicGraph().restConfiguration()); }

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
    double total_mass = 0;
    for (auto &link : _skeleton->links()) {
        com += link.second->mass() * link.second->frame().worldOrigin().cast<double>();
        total_mass += link.second->mass();
    }
    if (total_mass > 0)
        return com / total_mass;
    return com;
}

void MultiBody::updateConfiguration(const Eigen::VectorXd &gv, const Eigen::VectorXd &q) {
    generalized_velocity = gv;
    configuration = q;
    _skeleton->pose(q);
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> MultiBody::integration(const Eigen::VectorXd &q, const Eigen::VectorXd &gv,
                                                                   const Eigen::VectorXd &delta_gv,
                                                                   double delta_t) const {
    return _skeleton->kinematicGraph().integration(q, gv, delta_gv, delta_t);
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> MultiBody::integration(const Eigen::VectorXd &delta_gv, double delta_t) {
    return integration(configuration, generalized_velocity, delta_gv, delta_t);
}

void MultiBody::updateCurrentState() { MultibodyMinimalCoordinates<double>::updateCurrentStateImpl(); }

void MultiBody::step(double delta_t) {
    generalized_accelerate = inertia_term.inverse() * (generalized_force - C_term);
    utils::println("gv_dot={}", generalized_accelerate);
    auto [next_gv, next_configuration] = integration(generalized_accelerate * delta_t, delta_t);
    updateConfiguration(next_gv, next_configuration);
}

} // namespace physics
} // namespace vernon

template class vernon::physics::MultibodyMinimalCoordinates<double>;
template class vernon::physics::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
