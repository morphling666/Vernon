#include "multibody.h"
#include "physics_material.h"

namespace vernon {
namespace physics {

template <typename T> void MultibodyMinimalCoordinates<T>::setSkeleton(const kinematics::LinkTree *skeleton) {
    _skeleton = skeleton;
    spatial_inertia.clear();
    if (!_skeleton)
        return;
    const kinematics::KinematicGraph &graph = _skeleton->kinematicGraph();
    spatial_inertia.resize(graph.boneCount());
    for (int i = 0; i < graph.boneCount(); ++i) {
        const BodyInertia &inertia = _skeleton->boneInertia(i);
        spatial_inertia[i] = spatialInertia<double>(inertia.rotational, graph.boneOrigin(i), inertia.mass);
    }
}

template <typename T>
MultibodyMinimalCoordinates<T>::MultibodyMinimalCoordinates(const kinematics::LinkTree *skeleton) {
    setSkeleton(skeleton);
}

template <typename T>
std::pair<int, int> MultibodyMinimalCoordinates<T>::stateOffset(const std::string &joint_name) const {
    return graph().stateOffset(graph().getJointId(joint_name));
}

template <typename T>
IKResult<T> MultibodyMinimalCoordinates<T>::inverseKinematics(const std::vector<SpatialMatrix<T>> &sp_inertia,
                                                              const Eigen::VectorX<T> &gv_dot,
                                                              const Eigen::VectorX<T> &gv,
                                                              const Eigen::VectorX<T> &q) const {
    int DoF = graph().degreeOfFreedom();
    int link_num = graph().boneCount();

    IKResult<T> ik_result(link_num, DoF);
    std::vector<MotionVector<T>> &v = ik_result.v;
    std::vector<MotionVector<T>> a(link_num);
    std::vector<ForceVector<T>> f(link_num);

    Eigen::Vector3<T> g(0, 0, -gravity_acc);
    v[0].setZero();
    a[0].setZero();
    a[0].template segment<3>(3) = -g;
    for (int i = 1; i < link_num; ++i) {
        int start_idx = velocityStart(i);
        ik_result.joint_param[i] = graph().template calcJointKinematics<T>(i, q, gv);
        JointKinematics<T> &param = ik_result.joint_param[i];

        int parent_idx = graph().parentBone(i);
        int dof = jointDof(i);

        // Featherstone: X[λ(i)][i] = XJ(q_i) * XT(i)
        ik_result.X[parent_idx][i] = param.XJ * graph().template treeTransform<T>(i);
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
            int p_start = velocityStart(p);
            int parent_dof = jointDof(p);
            ik_result.X[p][i] = ik_result.X[0][i] * ik_result.X[p][0];
            ik_result.Jacobi[i].block(0, p_start, 6, parent_dof) = ik_result.X[p][i] * ik_result.joint_param[p].S;
            p = graph().parentBone(p);
        }
        ForceVector<T> f_net = sp_inertia[i] * a[i] + spatialCrossStar<T>(v[i]) * sp_inertia[i] * v[i];
        f[i] = f_net;
    }

    for (int i = link_num - 1; i >= 1; --i) {
        JointKinematics<T> &param = ik_result.joint_param[i];
        int start_idx = velocityStart(i);
        int dof = jointDof(i);
        // \tau = S^T f
        ik_result.tau.segment(start_idx, dof) = param.S.transpose() * f[i];
        int parent_idx = graph().parentBone(i);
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
    int DoF = graph().degreeOfFreedom();
    Eigen::MatrixX<T> H(DoF, DoF);
    H.setZero();
    int link_num = graph().boneCount();
    std::vector<SpatialMatrix<T>> Ic(link_num);
    for (int i = 1; i < link_num; ++i) {
        Ic[i] = spatial_inertia[i];
    }
    for (int i = link_num - 1; i >= 1; --i) {
        int parent_idx = graph().parentBone(i);
        if (parent_idx) {
            Ic[parent_idx] =
                Ic[parent_idx] + spatialTransformStar<T>(transform[i][parent_idx]) * Ic[i] * transform[parent_idx][i];
        }
        const JointKinematics<T> &param = joint_param.at(i);
        Eigen::MatrixX<T> F = Ic[i] * param.S;
        int start_idx = velocityStart(i);
        int dof = jointDof(i);
        H.block(start_idx, start_idx, dof, dof) = param.S.transpose() * F;
        int j = i;
        int p = graph().parentBone(j);
        while (p) {
            F = spatialTransformStar<T>(transform[j][p]) * F;
            j = p;
            int j_start_idx = velocityStart(j);
            int j_dof = jointDof(j);
            H.block(start_idx, j_start_idx, dof, j_dof) = F.transpose() * joint_param.at(j).S;
            H.block(j_start_idx, start_idx, j_dof, dof) = H.block(start_idx, j_start_idx, dof, j_dof).transpose();
            p = graph().parentBone(j);
        }
    }
    return H;
}

template <typename T>
FKResult<T> MultibodyMinimalCoordinates<T>::forwardKinematics(const Eigen::VectorX<T> &tau, const Eigen::VectorX<T> &gv,
                                                              const Eigen::VectorX<T> &q) const {
    int DoF = graph().degreeOfFreedom();
    FKResult<T> fk_result;
    Eigen::VectorX<T> zero_gv_dot(DoF);
    zero_gv_dot.setZero();
    IKResult<T> ik_result = inverseKinematics(zero_gv_dot, gv, q);
    fk_result.C_term = std::move(ik_result.tau);
    fk_result.inertia_term = calcInertiaTerm(ik_result.X, ik_result.joint_param, q);
    fk_result.gv_dot = fk_result.inertia_term.inverse() * (tau - fk_result.C_term);
    return fk_result;
}

} // namespace physics
} // namespace vernon

template class vernon::physics::MultibodyMinimalCoordinates<double>;
template class vernon::physics::MultibodyMinimalCoordinates<Eigen::AutoDiffScalar<Eigen::VectorXd>>;
