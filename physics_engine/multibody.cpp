#include "multibody.h"
#include "geometry/algorithm/GJK.h"
#include "render/draw.h"
#include "utils/utils.h"
// #include "math/symbolic/symbolic.h"

namespace Vernon {
namespace PhysicsEngine {

// template <typename T, int Rows, int Cols>
// void convertMatrix(Eigen::Matrix<Symbolic::Expression, Rows, Cols> &dst, const Eigen::Matrix<T, Rows, Cols> &src) {
//     for (int i = 0; i < Rows; ++i) {
//         for (int j = 0; j < Cols; ++j) {
//             dst(i, j) = src(i, j);
//         }
//     }
// }

// template <typename T> void convertMatrix(Eigen::MatrixX<Symbolic::Expression> &dst, const Eigen::MatrixX<T> &src) {
//     for (int i = 0; i < src.rows(); ++i) {
//         for (int j = 0; j < src.cols(); ++j) {
//             dst(i, j) = src(i, j);
//         }
//     }
// }

// void convertTransform(Symbolic::Transform<Symbolic::Expression> &dst, const Utils::Transform &src) {
//     convertMatrix(dst.origin, src.origin);
//     convertMatrix(dst.axis_x, src.axis_x);
//     convertMatrix(dst.axis_y, src.axis_y);
//     convertMatrix(dst.axis_z, src.axis_z);
//     convertMatrix(dst.local_axis_x, src.local_axis_x);
//     convertMatrix(dst.local_axis_y, src.local_axis_y);
//     convertMatrix(dst.local_axis_z, src.local_axis_z);
// }

// V x
template <typename T> Eigen::Matrix<T, 6, 6> spatialCross(const Eigen::Vector<T, 6> &v) {
    Eigen::Matrix<T, 6, 6> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = Utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(3, 0, 3, 3) = Utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return std::move(tmp);
}

// V x*
template <typename T> Eigen::Matrix<T, 6, 6> spatialCrossStar(const Eigen::Vector<T, 6> &v) {
    Eigen::Matrix<T, 6, 6> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = Utils::euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(0, 3, 3, 3) = Utils::euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return std::move(tmp);
}

template <typename T> struct SpatialTransformHelper {
    SpatialTransformHelper(const Utils::Transformf &A, const Utils::Transformf &B) : _A(A), _B(B) {
        // r: origin of B in coordinate A
        r = _A.mapFromWorldToLocalPosition(B.origin());
        E = _B.getWorldRotation().transpose() * _A.getWorldRotation();
    }
    // motion vector Pl¨ucker transform from A to B
    Eigen::Matrix<T, 6, 6> motionSpatialTransformAtoB() {
        Eigen::Matrix<T, 6, 6> X_A_to_B;
        X_A_to_B.setZero();
        X_A_to_B.block(0, 0, 3, 3) = E;
        X_A_to_B.block(3, 0, 3, 3) = -E * Utils::euclideanCross(r);
        X_A_to_B.block(3, 3, 3, 3) = E;
        return std::move(X_A_to_B);
    }
    // motion vector Pl¨ucker transform from B to A
    Eigen::Matrix<T, 6, 6> motionSpatialTransformBtoA() {
        Eigen::Matrix<T, 6, 6> X_B_to_A;
        X_B_to_A.setZero();
        X_B_to_A.block(0, 0, 3, 3) = E.transpose();
        X_B_to_A.block(3, 0, 3, 3) = euclideanCross(r) * E.transpose();
        X_B_to_A.block(3, 3, 3, 3) = E.transpose();
        return std::move(X_B_to_A);
    }
    // force vector Pl¨ucker transform from B to A
    Eigen::Matrix<T, 6, 6> forceSpatialTransformAtoB() {
        Eigen::Matrix<T, 6, 6> X_A_to_B_star;
        X_A_to_B_star.setZero();
        X_A_to_B_star.block(0, 0, 3, 3) = E;
        X_A_to_B_star.block(0, 3, 3, 3) = -E * euclideanCross(r);
        X_A_to_B_star.block(3, 3, 3, 3) = E;
        return std::move(X_A_to_B_star);
    }
    // Pl¨ucker transform from B to A
    Eigen::Matrix<T, 6, 6> forceSpatialTransformBtoA() {
        Eigen::Matrix<T, 6, 6> X_B_to_A_star;
        X_B_to_A_star.setZero();
        X_B_to_A_star.block(0, 0, 3, 3) = E.transpose();
        X_B_to_A_star.block(0, 3, 3, 3) = euclideanCross(r) * E.transpose();
        X_B_to_A_star.block(3, 3, 3, 3) = E.transpose();
        return std::move(X_B_to_A_star);
    }

private:
    // r define in coordinate A
    Eigen::Vector3<T> r;
    // rotation matrix from A to B
    Eigen::Matrix3<T> E;
    const Utils::Transformf &_A;
    const Utils::Transformf &_B;
};

template <typename T>
Eigen::Matrix<T, 6, 6> spatialInertia(const Eigen::Matrix3<T> &Ic, const Eigen::Vector3<T> &c, T mass) {
    Eigen::Matrix<T, 6, 6> tmp;
    Eigen::Matrix3<T> cx = Utils::euclideanCross(c);
    tmp.block(0, 0, 3, 3) = Ic - mass * cx * cx;
    tmp.block(0, 3, 3, 3) = mass * cx;
    tmp.block(3, 0, 3, 3) = -mass * cx;
    tmp.block(3, 3, 3, 3) = mass * Eigen::Matrix3<T>::Identity();
    return std::move(tmp);
}

template <typename T> Eigen::Matrix<T, 6, 6> spatialTransformStar(const Eigen::Matrix<T, 6, 6> &X) {
    Eigen::Matrix<T, 6, 6> X_star;
    X_star.block(0, 0, 3, 3) = X.block(0, 0, 3, 3);
    X_star.block(0, 3, 3, 3) = X.block(3, 0, 3, 3);
    X_star.block(3, 0, 3, 3) = X.block(0, 3, 3, 3);
    X_star.block(3, 3, 3, 3) = X.block(3, 3, 3, 3);
    return std::move(X_star);
}

template <typename T> Eigen::Matrix<T, 6, 6> spatialTransformReverse(const Eigen::Matrix<T, 6, 6> &X) {
    Eigen::Matrix<T, 6, 6> X_reverse;
    X_reverse.block(0, 0, 3, 3) = X.block(0, 0, 3, 3).transpose();
    X_reverse.block(0, 3, 3, 3) = X.block(0, 3, 3, 3).transpose();
    X_reverse.block(3, 0, 3, 3) = X.block(3, 0, 3, 3).transpose();
    X_reverse.block(3, 3, 3, 3) = X.block(3, 3, 3, 3).transpose();
    return std::move(X_reverse);
}

void MultiBody::setSkeleton(Kinematics::Skeleton *skeleton) {
    _skeleton = skeleton;
    if (!_skeleton)
        return;
    int DoF = _skeleton->degreeOfFreedom();
    joint_position.resize(DoF);
    joint_velocity.resize(DoF);
    joint_accelerate.resize(DoF);
    joint_force.resize(DoF);
    // init to zero
    joint_position.setZero();
    joint_velocity.setZero();
    joint_accelerate.setZero();
    joint_force.setZero();
    int link_num = _skeleton->getLinks().size();
    external_force.resize(link_num);
    joint_acc.resize(link_num);
    joint_vel.resize(link_num);
    J.resize(link_num);
    J_dot.resize(link_num);
    I.resize(link_num);
    X.resize(link_num);
    XT.resize(link_num);
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 0; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        Eigen::Vector3f &com = links[link_name]->shape()->transform.localOrigin();
        I[i] = spatialInertia<float>(links[link_name]->inertia(), com, links[link_name]->mass());
        std::cout << "link:" << i << ", intertia=" << I[i] << std::endl;
        X[i].resize(link_num);
        J[i].resize(6, DoF);
        J_dot[i].resize(6, DoF);
        joint_acc[i].setZero();
        joint_vel[i].setZero();
        external_force[i].setZero();
        origin_link_transform[i] = _skeleton->getLink(i)->shape()->transform;
    }
    int idx = 0;
    joint_start_index.resize(joints.size() + 1);
    joint_start_index[0] = 0;
    std::cout << "DOF=" << DoF << std::endl;
    for (int i = 1; i <= joints.size(); ++i) {
        joint_start_index[i] = idx;
        std::cout << "jid=" << i << ",name=" << _skeleton->getJoint(i)->name() << std::endl;
        std::cout << "dof=" << _skeleton->getJoint(i)->degreeOfFreedom() << std::endl;
        idx += _skeleton->getJoint(i)->degreeOfFreedom();
        origin_joint_transform[i] = _skeleton->getJoint(i)->shape()->transform;
    }
    // initialize multibody parameters
    // articulatedBodyForwardKinematics(joint_force, joint_velocity, joint_position);
}

void MultiBody::initializeState() {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->getLinks().size();
    std::vector<Eigen::Vector<float, 6>> &v = joint_vel;
    std::vector<Eigen::Vector<float, 6>> &a = joint_acc;
    const Eigen::VectorXf &q = joint_position;
    // q_dot
    const Eigen::VectorXf &q_dot = joint_velocity;
    // q_dot_dot
    const Eigen::VectorXf &q_dot_dot = joint_accelerate;
    float g = 9.8;
    v[0].setZero();
    a[0].setZero();
    a[0](5) = g;
    std::unordered_map<int, JointParam> joint_param;
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 1; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        JointParam param = calcJointParam(i, q, q_dot);
        joint_param[i] = param;
        int parent_idx = _skeleton->parent_link[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        Utils::Transformf prev_joint_coord;
        if (parent_idx) {
            prev_joint_coord = origin_joint_transform[parent_idx];
        }
        SpatialTransformHelper<float> helper(prev_joint_coord, origin_joint_transform[i]);
        XT[i] = helper.motionSpatialTransformAtoB();
        X[parent_idx][i] = param.Xj * XT[i];
        X[i][parent_idx] = spatialTransformReverse<float>(X[parent_idx][i]);
        if (parent_idx) {
            X[0][i] = X[parent_idx][i] * X[0][parent_idx];
            X[i][0] = spatialTransformReverse<float>(X[0][i]);
        }
        v[i] = X[parent_idx][i] * v[parent_idx] + param.vj;
        a[i] = X[parent_idx][i] * a[parent_idx] + param.Si * q_dot_dot.block(start_idx, 0, dof, 1) + param.cj +
               spatialCross<float>(v[i]) * param.vj;
        // calculate J and J_dot
        // v_{i} = X[parent][i] * v_{parent} + S_{i} * q_dot_{i}
        // x[3] = X[2][3]v[2] + S[3]*q[3]
        // x[3] = X[2][3]X[1][2]v[1] + X[2][3]*q[2]+S[3]*q[3];
        // x[3] = X[2][3]X[1][2]X[0][1]x[0] + X[1][3]*q[1]
        // v_{i} = J_{i} * q_dot
        // J_{i} = [.., X[parent][i] * S_{parent}, S_{i}, 0, 0]
        // J_dot_{i} = [..., dX[parent][i]/dt * S_{parent} +  X[parent][i] * v_{parent}xS_{parent), v[i]xS_{i}, 0, 0,
        // ...] dX[A][B]/dt = X[A][B]*v[A]x - v[B]xX[A][B]
        J[i].setZero();
        J_dot[i].setZero();
        J[i].block(0, start_idx, 6, dof) = X[i][0] * param.Si;
        J_dot[i].block(0, start_idx, 6, dof) =
            (X[i][0] * spatialCross(v[i]) - spatialCross(v[0]) * X[i][0]) * joint_param[i].Si +
            X[i][0] * spatialCross(v[i]) * param.Si;
        std::cout << "start idx=" << start_idx << ",dof=" << dof << std::endl;
        while (parent_idx) {
            start_idx = joint_start_index[parent_idx];
            int parent_dof = _skeleton->getJoint(parent_idx)->degreeOfFreedom();
            std::cout << "parent idx=" << parent_idx << std::endl;
            std::cout << "parent start idx=" << start_idx << ",parent dof=" << parent_dof << std::endl;
            X[parent_idx][i] = X[0][i] * X[parent_idx][0];
            J[i].block(0, start_idx, 6, parent_dof) = X[parent_idx][0] * joint_param[parent_idx].Si;
            std::cout << "X=" << X[parent_idx][i] << std::endl;
            J_dot[i].block(0, start_idx, 6, parent_dof) =
                (X[parent_idx][0] * spatialCross(v[parent_idx]) - spatialCross(v[0]) * X[parent_idx][0]) *
                    joint_param[parent_idx].Si +
                X[parent_idx][0] * spatialCross(v[parent_idx]) * joint_param[parent_idx].Si;
            parent_idx = _skeleton->parent_link[parent_idx];
        }
        std::cout << "link_name=" << link_name << std::endl;
        std::cout << "J=" << J[i] << std::endl;
        std::cout << "J_dot=" << J_dot[i] << std::endl;
    }
}

// MultiBody::MultiBody(Kinematics::Skeleton *skeleton): render_pass("multibody_pass") {
//     setSkeleton(skeleton);
//     render_pass.render_func = [](Scene *scene) {};
// }

MultiBody::MultiBody(Kinematics::Skeleton *skeleton) { setSkeleton(skeleton); }

JointParam MultiBody::calcJointParam(int joint_id, const Eigen::VectorXf &q, const Eigen::VectorXf &q_dot) {
    std::shared_ptr<Kinematics::Joint> &joint = _skeleton->getJoint(joint_id);
    int start_idx = joint_start_index[joint_id];
    JointParam param(joint->degreeOfFreedom());
    if (auto jo = std::dynamic_pointer_cast<Kinematics::ContinousJoint>(joint)) {
        param.Si.block(0, 0, 3, 1) = jo->axis();
        Eigen::Matrix3f E = Eigen::AngleAxisf(q(start_idx), jo->axis()).toRotationMatrix().transpose();
        param.Xj.block(0, 0, 3, 3) = E;
        param.Xj.block(3, 3, 3, 3) = E;
        param.vj = param.Si * q_dot(start_idx);
    } else if (auto jo = std::dynamic_pointer_cast<Kinematics::RevolauteJoint>(joint)) {
        param.Si.block(0, 0, 3, 1) = jo->axis();
        Eigen::Matrix3f E = Eigen::AngleAxisf(q(start_idx), jo->axis()).toRotationMatrix().transpose();
        param.Xj.block(0, 0, 3, 3) = E;
        param.Xj.block(3, 3, 3, 3) = E;
        param.vj = param.Si * q_dot(start_idx);
    } else if (auto jo = std::dynamic_pointer_cast<Kinematics::PrismaticJoint>(joint)) {
        param.Si.block(3, 0, 3, 1) = jo->axis();
        param.Xj.setIdentity();
        Eigen::Vector3f offset = q(start_idx) * jo->axis();
        param.Xj.block(3, 0, 3, 3) = -Utils::euclideanCross(offset);
        param.vj = param.Si * q_dot(start_idx);
    } else if (auto jo = std::dynamic_pointer_cast<Kinematics::FixedJoint>(joint)) {
        param.Xj.setIdentity();
        param.Ti.setIdentity();
    } else if (auto jo = std::dynamic_pointer_cast<Kinematics::FloatingJoint>(joint)) {
        param.Si.setIdentity();
        param.vj = q_dot.block(start_idx, 0, 6, 1);
        // std::cout << "not suppport floating" << std::endl;
    }
    return param;
}

Eigen::VectorXf MultiBody::inverseKinematics(const Eigen::VectorXf &q_dot_dot, const Eigen::VectorXf &q_dot,
                                             const Eigen::VectorXf &q) {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->getLinks().size();
    std::vector<Eigen::Vector<float, 6>> &v = joint_vel;
    std::vector<Eigen::Vector<float, 6>> &a = joint_acc;
    std::vector<Eigen::Vector<float, 6>> f(link_num);
    // extern force
    std::vector<Eigen::Vector<float, 6>> &fx = external_force;
    float g = 9.8;
    // for (int i = 0; i < link_num; ++i) {
    //     fx[i].setZero();
    // }
    v[0].setZero();
    a[0].setZero();
    a[0](5) = g;
    std::unordered_map<int, JointParam> joint_param;
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 1; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        JointParam param = calcJointParam(i, q, q_dot);
        joint_param[i] = param;
        int parent_idx = _skeleton->parent_link[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        Utils::Transformf prev_joint_coord;
        if (parent_idx) {
            prev_joint_coord = origin_joint_transform[parent_idx];
        }
        SpatialTransformHelper<float> helper(prev_joint_coord, origin_joint_transform[i]);
        XT[i] = helper.motionSpatialTransformAtoB();
        X[parent_idx][i] = param.Xj * XT[i];
        X[i][parent_idx] = spatialTransformReverse<float>(X[parent_idx][i]);
        if (parent_idx) {
            X[0][i] = X[parent_idx][i] * X[0][parent_idx];
            X[i][0] = spatialTransformReverse<float>(X[0][i]);
        }
        v[i] = X[parent_idx][i] * v[parent_idx] + param.vj;
        a[i] = X[parent_idx][i] * a[parent_idx] + param.Si * q_dot_dot.block(start_idx, 0, dof, 1) + param.cj +
               spatialCross<float>(v[i]) * param.vj;
        // calculate J and J_dot
        // v_{i} = X[parent][i] * v_{parent} + S_{i} * q_dot_{i}
        // x[3] = X[2][3]v[2] + S[3]*q[3]
        // x[3] = X[2][3]X[1][2]v[1] + X[2][3]*q[2]+S[3]*q[3];
        // x[3] = X[2][3]X[1][2]X[0][1]x[0] + X[1][3]*q[1]
        // v_{i} = J_{i} * q_dot
        // J_{i} = [.., X[parent][i] * S_{parent}, S_{i}, 0, 0]
        // J_dot_{i} = [..., dX[parent][i]/dt * S_{parent} +  X[parent][i] * v_{parent}xS_{parent), v[i]xS_{i}, 0, 0,
        // ...] dX[A][B]/dt = X[A][B]*v[A]x - v[B]xX[A][B]
        J[i].setZero();
        J_dot[i].setZero();
        J[i].block(0, start_idx, 6, dof) = X[i][0] * param.Si;
        J_dot[i].block(0, start_idx, 6, dof) =
            (X[i][0] * spatialCross(v[i]) - spatialCross(v[0]) * X[i][0]) * joint_param[i].Si +
            X[i][0] * spatialCross(v[i]) * param.Si;
        std::cout << "start idx=" << start_idx << ",dof=" << dof << std::endl;
        while (parent_idx) {
            start_idx = joint_start_index[parent_idx];
            int parent_dof = _skeleton->getJoint(parent_idx)->degreeOfFreedom();
            std::cout << "parent idx=" << parent_idx << std::endl;
            std::cout << "parent start idx=" << start_idx << ",parent dof=" << parent_dof << std::endl;
            X[parent_idx][i] = X[0][i] * X[parent_idx][0];
            J[i].block(0, start_idx, 6, parent_dof) = X[parent_idx][0] * joint_param[parent_idx].Si;
            std::cout << "X=" << X[parent_idx][i] << std::endl;
            J_dot[i].block(0, start_idx, 6, parent_dof) =
                (X[parent_idx][0] * spatialCross(v[parent_idx]) - spatialCross(v[0]) * X[parent_idx][0]) *
                    joint_param[parent_idx].Si +
                X[parent_idx][0] * spatialCross(v[parent_idx]) * joint_param[parent_idx].Si;
            parent_idx = _skeleton->parent_link[parent_idx];
        }
        std::cout << "link_name=" << link_name << std::endl;
        std::cout << "J=" << J[i] << std::endl;
        std::cout << "J_dot=" << J_dot[i] << std::endl;
        // std::cout<<"X_p_i="<<X[parent_idx][i]<<std::endl;
        // std::cout<<"cross="<<spatialCross<float>(v[i])<<std::endl;
        // std::cout<<"vi="<<v[i]<<std::endl;
        // std::cout<<"ai="<<a[i]<<std::endl;
        f[i] = I[i] * a[i] + spatialCrossStar<float>(v[i]) * I[i] * v[i] - spatialTransformStar<float>(X[0][i]) * fx[i];
        // std::cout<<"fi="<<f[i]<<std::endl;
    }
    Eigen::VectorXf tau(DoF);
    for (int i = link_num - 1; i >= 1; --i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        JointParam param = joint_param[i];
        int start_idx = joint_start_index[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        tau.block(start_idx, 0, dof, 1) = param.Si.transpose() * f[i];
        int parent_idx = _skeleton->parent_link[i];
        if (parent_idx) {
            f[parent_idx] += spatialTransformStar<float>(X[i][parent_idx]) * f[i];
            // std::cout<<"Xi_to_p="<<spatialTransformStar<float>(X[i][parent_idx])<<std::endl;
            // std::cout<<"add="<<spatialTransformStar<float>(X[i][parent_idx]) * f[i]<<std::endl;
        }
    }
    return std::move(tau);
}

Eigen::MatrixXf MultiBody::calcH(const Eigen::VectorXf &q_dot, const Eigen::VectorXf &q) {
    int DoF = _skeleton->degreeOfFreedom();
    Eigen::MatrixXf H(DoF, DoF);
    H.setZero();
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    int link_num = links.size();
    std::vector<Eigen::Matrix<float, 6, 6>> Ic(link_num);
    for (int i = 1; i < link_num; ++i) {
        Ic[i] = I[i];
    }
    for (int i = link_num - 1; i >= 1; --i) {
        int parent_idx = _skeleton->parent_link[i];
        if (parent_idx) {
            Ic[parent_idx] = Ic[parent_idx] + spatialTransformStar<float>(X[i][parent_idx]) * Ic[i] * X[parent_idx][i];
        }
        JointParam param = calcJointParam(i, q, q_dot);
        Eigen::MatrixXf F = Ic[i] * param.Si;
        int start_idx = joint_start_index[i];
        int dof = _skeleton->getJoint(i)->degreeOfFreedom();
        H.block(start_idx, start_idx, dof, dof) = param.Si.transpose() * F;
        int j = i;
        parent_idx = _skeleton->parent_link[j];
        while (parent_idx) {
            F = spatialTransformStar<float>(X[j][parent_idx]) * F;
            j = parent_idx;
            param = calcJointParam(j, q, q_dot);
            int j_start_idx = joint_start_index[j];
            int j_dof = _skeleton->getJoint(j)->degreeOfFreedom();
            H.block(start_idx, j_start_idx, dof, j_dof) = F.transpose() * param.Si;
            H.block(j_start_idx, start_idx, j_dof, dof) = H.block(start_idx, j_start_idx, dof, j_dof).transpose();
            parent_idx = _skeleton->parent_link[j];
        }
    }
    return std::move(H);
}
void cartPoleCH(Eigen::VectorXf &real_C, Eigen::MatrixXf &real_H, const Eigen::VectorXf &q_dot,
                const Eigen::VectorXf &q) {
    real_H(0, 0) = 11;
    real_H(1, 1) = 0.25;
    real_H(0, 1) = 0.5 * std::cos(q(1));
    real_H(1, 0) = real_H(0, 1);
    real_C(0) = -0.5 * q_dot(1) * std::sin(q(1)) * q_dot(1);
    real_C(1) = 0.5 * 9.8 * std::sin(q(1));
}

void doublePendulumCH(Eigen::VectorXf &real_C, Eigen::MatrixXf &real_H, const Eigen::VectorXf &q_dot,
                      const Eigen::VectorXf &q) {
    real_H(0, 0) = 1 + 2 * std::cos(q(1));
    real_H(1, 1) = 0;
    real_H(0, 1) = std::cos(q(1));
    real_H(1, 0) = real_H(0, 1);
    float tg_0 = -9.8 * std::sin(q(0)) - 9.8 * (std::sin(q(0)) + std::sin(q(0) + q(1)));
    float tg_1 = -9.8 * std::sin(q(0) + q(1));
    real_C(0) = -2 * std::sin(q(1)) * q_dot(1) * q_dot(0) - std::sin(q(1)) * q_dot(1) * q_dot(1) - tg_0;
    real_C(1) = std::sin(q(1)) * q_dot(0) * q_dot(0) - tg_1;
}

Eigen::VectorXf MultiBody::forwardKinematics(const Eigen::VectorXf &tau, const Eigen::VectorXf &q_dot,
                                             const Eigen::VectorXf &q) {
    int DoF = _skeleton->degreeOfFreedom();
    Eigen::VectorXf zero_q_dot_dot(DoF);
    zero_q_dot_dot.setZero();
    Eigen::VectorXf C = inverseKinematics(zero_q_dot_dot, q_dot, q);
    Eigen::MatrixXf H = calcH(q_dot, q);
    // Eigen::VectorXf real_C = C;
    // Eigen::MatrixXf real_H = H;
    // cartPoleCH(real_C, real_H, q_dot, q);
    // doublePendulumCH(real_C, real_H, q_dot, q);
    // std::cout << "gap C=" << real_C - C << std::endl;
    // std::cout << "gap H=" << real_H - H << std::endl;
    // std::cout << "real_C=" << real_C << std::endl;
    // std::cout << "real_H=" << real_H << std::endl;
    // std::cout << "C=" << C << std::endl;
    // std::cout << "H=" << H << std::endl;
    return H.inverse() * (tau - C);
}

Eigen::VectorXf MultiBody::articulatedBodyForwardKinematics(const Eigen::VectorXf &tau, const Eigen::VectorXf &q_dot,
                                                            const Eigen::VectorXf &q) {
    int DoF = _skeleton->degreeOfFreedom();
    int link_num = _skeleton->getLinks().size();
    bool floating_base = false;
    std::vector<Eigen::Vector<float, 6>> &v = joint_vel;
    std::vector<Eigen::Vector<float, 6>> c(link_num);
    std::vector<Eigen::Vector<float, 6>> &a = joint_acc;
    // force offset
    std::vector<Eigen::Vector<float, 6>> pA(link_num);
    // extern force
    std::vector<Eigen::Vector<float, 6>> &fx = external_force;
    // ariculated body inertia
    std::vector<Eigen::Matrix<float, 6, 6>> IA(link_num);
    std::vector<Eigen::MatrixXf> U(link_num);
    std::vector<Eigen::MatrixXf> D(link_num);
    float g = 9.8;
    // for (int i = 0; i < link_num; ++i) {
    //     fx[i].setZero();
    // }
    v[0].setZero();
    a[0].setZero();
    a[0](5) = g;
    std::unordered_map<int, JointParam> joint_param;
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 1; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        JointParam param = calcJointParam(i, q, q_dot);
        joint_param[i] = param;
        int parent_idx = _skeleton->parent_link[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        if (i == 1 && dof == 6) {
            floating_base = true;
            continue;
        }
        Utils::Transformf prev_joint_coord;
        if (parent_idx) {
            prev_joint_coord = origin_joint_transform[parent_idx];
        }
        SpatialTransformHelper<float> helper(prev_joint_coord, origin_joint_transform[i]);
        XT[i] = helper.motionSpatialTransformAtoB();
        X[parent_idx][i] = param.Xj * XT[i];
        X[i][parent_idx] = spatialTransformReverse<float>(X[parent_idx][i]);
        if (parent_idx) {
            X[0][i] = X[parent_idx][i] * X[0][parent_idx];
            X[i][0] = spatialTransformReverse<float>(X[0][i]);
        }
        v[i] = X[parent_idx][i] * v[parent_idx] + param.vj;
        // calculate J and J_dot
        // v_{i} = X[parent][i] * v_{parent} + S_{i} * q_dot_{i}
        // x[3] = X[2][3]v[2] + S[3]*q[3]
        // x[3] = X[2][3]X[1][2]v[1] + X[2][3]*q[2]+S[3]*q[3];
        // x[3] = X[2][3]X[1][2]X[0][1]x[0] + X[1][3]*q[1]
        // v_{i} = J_{i} * q_dot
        // J_{i} = [.., X[parent][i] * S_{parent}, S_{i}, 0, 0]
        // J_dot_{i} = [..., dX[parent][i]/dt * S_{parent} +  X[parent][i] * v_{parent}xS_{parent), v[i]xS_{i}, 0, 0,
        // ...] dX[A][B]/dt = X[A][B]*v[A]x - v[B]xX[A][B]
        J[i].setZero();
        J_dot[i].setZero();
        J[i].block(0, start_idx, 6, dof) = X[i][0] * param.Si;
        J_dot[i].block(0, start_idx, 6, dof) =
            (X[i][0] * spatialCross(v[i]) - spatialCross(v[0]) * X[i][0]) * joint_param[i].Si +
            spatialCross(v[i]) * param.Si;
        std::cout << "start idx=" << start_idx << ",dof=" << dof << std::endl;
        while (parent_idx) {
            start_idx = joint_start_index[parent_idx];
            int parent_dof = _skeleton->getJoint(parent_idx)->degreeOfFreedom();
            std::cout << "parent idx=" << parent_idx << std::endl;
            std::cout << "parent start idx=" << start_idx << ",parent dof=" << parent_dof << std::endl;
            X[parent_idx][i] = X[0][i] * X[parent_idx][0];
            J[i].block(0, start_idx, 6, parent_dof) = X[parent_idx][0] * joint_param[parent_idx].Si;
            std::cout << "X=" << X[parent_idx][i] << std::endl;
            J_dot[i].block(0, start_idx, 6, parent_dof) =
                (X[parent_idx][0] * spatialCross(v[parent_idx]) - spatialCross(v[0]) * X[parent_idx][0]) *
                    joint_param[parent_idx].Si +
                spatialCross(v[parent_idx]) * joint_param[parent_idx].Si;
            parent_idx = _skeleton->parent_link[parent_idx];
        }
        std::cout << "link_name=" << link_name << std::endl;
        std::cout << "J=" << J[i] << std::endl;
        std::cout << "J_dot=" << J_dot[i] << std::endl;
        U[i].resize(6, dof);
        D[i].resize(dof, dof);
        c[i] = param.cj + spatialCross<float>(v[i]) * param.vj;
        IA[i] = I[i];
        pA[i] = spatialCrossStar<float>(v[i]) * I[i] * v[i] - spatialTransformStar<float>(X[0][i]) * fx[i];
    }
    if (floating_base) {
        IA[1] = I[1];
        pA[1] = spatialCrossStar<float>(v[1]) * I[1] * v[1] - fx[1];
    }
    Eigen::VectorXf miu(DoF);
    for (int i = link_num - 1; i >= 1; --i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        int start_idx = joint_start_index[i];
        int dof = joints[joint_name]->degreeOfFreedom();
        if (i == 1 && dof == 6) {
            break;
        }
        JointParam param = joint_param[i];
        U[i] = IA[i] * param.Si;
        D[i] = param.Si.transpose() * U[i];
        miu.block(start_idx, 0, dof, 1) = tau.block(start_idx, 0, dof, 1) - param.Si.transpose() * pA[i];
        int parent_idx = _skeleton->parent_link[i];
        if (parent_idx) {
            Eigen::Matrix<float, 6, 6> Ia = IA[i] - U[i] * D[i].inverse() * U[i].transpose();
            Eigen::Vector<float, 6> pa = pA[i] + Ia * c[i] + U[i] * D[i].inverse() * miu.block(start_idx, 0, dof, 1);
            IA[parent_idx] += spatialTransformStar<float>(X[i][parent_idx]) * Ia * X[parent_idx][i];
            pA[parent_idx] += spatialTransformStar<float>(X[i][parent_idx]) * pa;
        }
    }
    if (floating_base) {
        a[1] = -IA[1].inverse() * pA[1];
    }
    Eigen::VectorXf q_dot_dot(DoF);
    for (int i = 1; i < link_num; ++i) {
        int start_idx = joint_start_index[i];
        int dof = _skeleton->getJoint(i)->degreeOfFreedom();
        int parent_idx = _skeleton->parent_link[i];
        if (i == 1 && dof == 6) {
            continue;
        }
        Eigen::Vector<float, 6> a_skim = X[parent_idx][i] * a[parent_idx] + c[i];
        q_dot_dot.block(start_idx, 0, dof, 1) =
            D[i].inverse() * (miu.block(start_idx, 0, dof, 1) - U[i].transpose() * a_skim);
        a[i] = a_skim + joint_param[i].Si * q_dot_dot.block(start_idx, 0, dof, 1);
    }
    if (floating_base) {
        Eigen::Vector<float, 6> ag(0, 0, 0, 0, 0, -g);
        a[1] += ag;
        q_dot_dot.block(0, 0, 6, 1) = a[1];
    }
    return std::move(q_dot_dot);
}

void MultiBody::setForce(const std::string &joint_name, const Eigen::VectorXf &force) {
    auto &joint = _skeleton->getJoints()[joint_name];
    int j_id = joint->joint_id;
    int start_idx = joint_start_index[j_id];
    int dof = joint->degreeOfFreedom();
    joint_force.block(start_idx, 0, dof, 1) = force;
}

void MultiBody::updateConfiguration(const Eigen::VectorXf &q) {
    // Eigen::VectorXf static_force = inverseKinematics(joint_accelerate, joint_velocity, joint_position);
    // std::cout<<"static_force="<<static_force<<std::endl;
    // std::cout<<"joint_accelerate="<<joint_accelerate<<std::endl;
    // std::cout<<"joint_velocity="<<joint_velocity<<std::endl;
    // std::cout<<"joint_position="<<joint_position<<std::endl;
    // joint_force = static_force;
    for (auto it = _skeleton->getJoints().begin(); it != _skeleton->getJoints().end(); ++it) {
        int j_id = it->second->joint_id;
        int start_idx = joint_start_index[j_id];
        if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
            // std::cout << "cotinuous" << std::endl;
            joint->shape()->transform.rotateWithRefCoord(q(start_idx), joint->axis(), joint->shape()->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
            // std::cout << "revolute" << std::endl;
            joint->shape()->transform.rotateWithRefCoord(q(start_idx), joint->axis(), joint->shape()->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
            // std::cout << "prismatic" << std::endl;
            joint->shape()->transform.translateWithRefCoord(q(start_idx) * joint->axis(), joint->shape()->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
            // std::cout << "planar" << std::endl;
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::FloatingJoint>(it->second)) {
            // std::cout << "floating" << std::endl;
            Eigen::Matrix4f general_trans = Eigen::Matrix4f::Identity();
            Eigen::Matrix3f rot = Utils::getRotation<float>(q.block(start_idx, 0, 3, 1));
            general_trans.block(0, 0, 3, 3) = rot;
            general_trans.block(0, 3, 3, 1) = q.block(start_idx + 3, 0, 3, 1);
            joint->shape()->transform.generalTransformWithRefCoord(general_trans, joint->shape()->transform);
        }
    }
}

struct CollisionPair {
    Geometry::CollsionResult result;
    Eigen::Vector<float, 6> contact_normal;
    Eigen::Vector<float, 6> tangent_normal;
    std::string link_a;
    std::string link_b;
};

std::vector<CollisionPair> cld_pairs;

void MultiBody::collisionDetection() {
    cld_pairs.clear();
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    std::string fixed_base_name;
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        if (std::dynamic_pointer_cast<Kinematics::FixedJoint>(it->second)) {
            fixed_base_name = it->second->childLinkName();
            break;
        }
    }
    std::shared_ptr<Geometry::PolygonMesh> gnd = links[fixed_base_name]->getCollider()[0];
    std::cout << "gnd=" << fixed_base_name << std::endl;
    std::unordered_map<int, Eigen::Vector3f> contact_map;
    Eigen::Vector3f contact_normal = gnd->transform.axis(Utils::AXIS_Z);
    // Eigen::Vector3f tangent_normal = (gnd->transform.axis_x + gnd->transform.axis_y).normalized();
    Eigen::Vector3f tangent_normal = gnd->transform.axis(Utils::AXIS_X);
    Eigen::Vector<float, 6> contact_n6;
    Eigen::Vector<float, 6> tangent_n6;
    contact_n6.setZero();
    tangent_n6.setZero();
    contact_n6.block(3, 0, 3, 1) = contact_normal;
    tangent_n6.block(3, 0, 3, 1) = tangent_normal;
    std::cout << "contact normal=" << contact_n6 << std::endl;
    std::cout << "tangent_normal=" << tangent_n6 << std::endl;
    // float tolerance = 1e-2;
    for (auto it = links.begin(); it != links.end(); ++it) {
        external_force[it->second->link_id].setZero();
        if (it->first != fixed_base_name) {
            for (auto &cld : it->second->getCollider()) {
                Geometry::GJK gjk(cld->getVertices().begin(), cld->getVertices().end(), gnd->getVertices().begin(),
                                  gnd->getVertices().end(), [](auto vert) {
                                      Eigen::Vector3f &pos = vert->second->position;
                                      return Eigen::Vector3d(pos.x(), pos.y(), pos.z());
                                  });
                Geometry::CollsionResult res = gjk.convexDistance();
                if (res.collide) {
                    cld_pairs.emplace_back(CollisionPair{res, contact_n6, tangent_n6, it->first, fixed_base_name});
                }
            }
        }
    }
}
void MultiBody::collisionResponse(const Eigen::VectorXf &q_dot_dot, const Eigen::VectorXf &q_dot,
                                  const Eigen::VectorXf &q) {
    // compilance model for collision force not work yet
    float Kn = 10000;
    float Dn = 100;
    float Kt = 40;
    float Dt = 2;
    float miu = 10;
    joint_force.setZero();
    std::unordered_map<int, Eigen::Vector3f> contact_map;
    // resting contact force
    int dof = _skeleton->degreeOfFreedom();
    int nc = cld_pairs.size();
    Eigen::VectorXf separate_acc;
    std::vector<Eigen::VectorXf> t;
    std::vector<Eigen::VectorXf> t_dot;
    float tolerance = 1e-6;
    for (int i = 0; i < cld_pairs.size(); ++i) {
        auto &cld = cld_pairs[i];
        std::shared_ptr<Kinematics::Link> link_a = _skeleton->getLinks()[cld.link_a];
        std::shared_ptr<Kinematics::Link> link_b = _skeleton->getLinks()[cld.link_b];
        Eigen::Vector3d depth = cld.result.witness_b - cld.result.witness_a;
        Eigen::Vector3d contact_point = (cld.result.witness_b + cld.result.witness_a) / 2;
        std::cout << "contact point=" << contact_point << std::endl;
        contact_map[link_a->link_id] = contact_point.cast<float>();
        Eigen::Vector<float, 6> world_a_v = X[link_a->link_id][0] * joint_vel[link_a->link_id];
        Eigen::Vector<float, 6> world_b_v = X[link_b->link_id][0] * joint_vel[link_b->link_id];
        std::cout << "v_a=" << world_a_v << std::endl;
        std::cout << "v_b=" << world_b_v << std::endl;
        float separate_velocity = (world_a_v - world_b_v).dot(cld.contact_normal);
        if (std::abs(separate_velocity) < tolerance) {
            // resting contact
            Eigen::MatrixXf J_sc = J[link_a->link_id];
            Eigen::Vector3f r_sc =
                contact_point.cast<float>() - _skeleton->getJoint(link_a->link_id)->shape()->transform.origin();
            // r_sc = Eigen::Vector3f(std::sin(-joint_position(2)), 0, -std::cos(-joint_position(2)));
            J_sc.block(3, 0, 3, dof) =
                J_sc.block(3, 0, 3, dof) - Utils::euclideanCross(r_sc) * J_sc.block(0, 0, 3, dof);
            std::cout << "r_sc=" << r_sc << std::endl;
            Eigen::MatrixXf J_pc = J[link_b->link_id];
            Eigen::Vector3f r_pc =
                contact_point.cast<float>() - _skeleton->getJoint(link_b->link_id)->shape()->transform.origin();
            std::cout << "r_pc=" << r_pc << std::endl;
            J_pc.block(3, 0, 3, dof) =
                J_pc.block(3, 0, 3, dof) - Utils::euclideanCross(r_pc) * J_pc.block(0, 0, 3, dof);
            // ti = (J_sc(i).T - J_pc(i).T)n;
            t.emplace_back((J_sc.transpose() - J_pc.transpose()) * cld.contact_normal);
            // t.emplace_back((J[link_a->link_id].transpose() - J[link_b->link_id].transpose()) * cld.contact_normal);
            // t_dot_i = (J_dot_sc(i).T - J_dot_pc(i).T)n + (J_sc(i).T - J_pc(i).T)n_dot;
            // n_dot = v x n; in this case equal to 0
            t_dot.emplace_back((J_dot[link_a->link_id].transpose() - J_dot[link_b->link_id].transpose()) *
                               cld.contact_normal);
            std::cout << "link_a=" << link_a->name() << ",link_b=" << link_b->name() << std::endl;
            std::cout << "t=" << t[i] << std::endl;
            std::cout << "t_dot=" << t_dot[i] << std::endl;
        } else if (separate_velocity >= tolerance) {
            // will separte
        } else {
            // impluse
            // Eigen::Vector3f vel = (X[link_a->link_id][0] * joint_vel[link_a->link_id]).block(3, 0, 3, 1);
            // Eigen::Vector3f w = (X[link_a->link_id][0] * joint_vel[link_a->link_id]).block(0, 0, 3, 1);
            // vel += w.cross(contact_point.cast<float>() - _skeleton->getJoint(link_a->link_id)->transform.origin);
            // Eigen::Vector3f contact_normal = cld.contact_normal.block(3, 0, 3, 1);
            // Eigen::Vector3f tangent_normal = cld.tangent_normal.block(3, 0, 3, 1);
            // float z =  depth.cast<float>().dot(contact_normal);
            // float p_dot = contact_normal.dot(vel);
            // float fn = std::max(0.f, Kn * z + Dn * p_dot);
            // std::cout<<"z="<<z<<",p_dot="<<p_dot<<std::endl;
            // std::cout<<"fn="<<fn<<std::endl;
            // float x = depth.cast<float>().dot(tangent_normal);
            // float v = vel.dot(tangent_normal);
            // float f_stick = Kt * x + Dt * v;
            // std::cout<<"x="<<x<<",v="<<v<<std::endl;
            // float ft = f_stick;
            // if (f_stick < -miu * fn)
            //     ft = -miu * fn;
            // else if (f_stick > miu * fn)
            //     ft = miu * fn;
            // std::cout<<"ft="<<ft<<std::endl;
            // Eigen::Vector3f r = contact_point.cast<float>() - link_a->transform.origin;
            // std::cout<<"r="<<r<<std::endl;
            // Eigen::Vector3f force = fn * contact_normal;
            // Eigen::Vector3f torque = r.cross(force);
            // external_force[link_a->link_id].block(0, 0, 3, 1) += torque;
            // external_force[link_a->link_id].block(3, 0, 3, 1) += force;
            // std::cout<<"externel force="<<external_force[link_a->link_id]<<std::endl;
        }
    }
    std::unordered_map<int, Eigen::Vector3f> support_force;
    if (t.size()) {
        // resting contact point
        int contact_size = t.size();
        Eigen::VectorXf lambda(contact_size);
        Eigen::MatrixXf T(dof, contact_size);
        Eigen::MatrixXf T_dot(dof, contact_size);
        for (int i = 0; i < contact_size; ++i) {
            T.block(0, i, dof, 1) = t[i];
            T_dot.block(0, i, dof, 1) = t_dot[i];
        }
        Eigen::MatrixXf M(contact_size, contact_size);
        Eigen::VectorXf d(contact_size);
        Eigen::VectorXf zero_q_dot_dot(dof);
        zero_q_dot_dot.setZero();
        Eigen::VectorXf C = inverseKinematics(zero_q_dot_dot, q_dot, q);
        Eigen::MatrixXf H = calcH(q_dot, q);
        M = T.transpose() * H.inverse() * T;
        // d = T.transpose() * q_dot_dot + T_dot.transpose() * joint_velocity;
        d = T.transpose() * H.inverse() * (joint_force - C) + T_dot.transpose() * joint_velocity;
        std::cout << "H=" << H << std::endl;
        std::cout << "M=" << M << std::endl;
        std::cout << "d=" << d << std::endl;
        std::cout << "C=" << C << std::endl;
        std::cout << "T=" << T * T.transpose() << std::endl;
        separate_acc.resize(contact_size);
        separate_acc.setZero();
        std::cout << "separate_acc=" << separate_acc << std::endl;
        // separate_acc = M * lambda + d, separate_acc>=0, lambda>=0, separate_acc.T * lambda = 0;
        Eigen::JacobiSVD<Eigen::MatrixXf> jaco = M.jacobiSvd(Eigen::ComputeThinU | Eigen::ComputeThinV);
        lambda = jaco.solve(separate_acc - d);
        std::cout << "lambda=" << lambda << std::endl;
        std::cout << "joint force=" << T * lambda << std::endl;
        joint_force += T * lambda;
        // for (int i = 0; i < contact_size; ++i) {
        //     auto &cld = cld_pairs[i];
        //     std::shared_ptr<Kinematics::Link> link_a = _skeleton->getLinks()[cld.link_a];
        //     support_force[link_a->link_id] = lambda(i) * cld.contact_normal.block(3, 0, 3, 1);
        // }
    }
    // render_pass.render_func = [contact_map, support_force, this](Scene *scene) {
    //     VernonOpenGLBackend.glClear(GL_DEPTH_BUFFER_BIT);
    //     for (auto it = _skeleton->getLinks().begin(); it != _skeleton->getLinks().end(); ++it) {
    //         if (support_force.count(it->second->link_id)) {
    //             drawArrow(contact_map.at(it->second->link_id), support_force.at(it->second->link_id),
    //             Eigen::Vector3f(1, 0, 0), scene);
    //         }
    //     }
    // };
}

void MultiBody::step(float delta_t) {
    collisionDetection();
    collisionResponse(joint_accelerate, joint_velocity, joint_position);
    joint_accelerate = forwardKinematics(joint_force, joint_velocity, joint_position);
    // joint_accelerate = articulatedBodyForwardKinematics(joint_force, joint_velocity, joint_position);
    std::cout << "q_dot_dot=" << joint_accelerate << std::endl;
    // collisionDetection();
    // collisionResponse(joint_accelerate, joint_velocity, joint_position);
    // auto &links =_skeleton->getLinks();
    // for (int i = 1; i < links.size(); ++i) {
    //     std::cout<<"link name="<<_skeleton->getLink(i)->_name<<std::endl;
    //     std::cout <<"vi=" << X[i][0] * joint_vel[i] << std::endl;
    //     std::cout <<"J*q=" << J[i] * joint_velocity << std::endl;
    // }
    joint_velocity += joint_accelerate * delta_t;
    Eigen::VectorXf delta_q = joint_velocity * delta_t;
    updateConfiguration(delta_q);
    joint_position += delta_q;
}

} // namespace PhysicsEngine
} // namespace Vernon