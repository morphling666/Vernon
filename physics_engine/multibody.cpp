#include "multibody.h"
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

template <typename T> Eigen::Matrix3<T> euclideanCross(const Eigen::Vector3<T> &r) {
    Eigen::Matrix3<T> res;
    res << 0, -r[2], r[1], r[2], 0, -r[0], -r[1], r[0], 0;
    return std::move(res);
}

// V x
template <typename T> Eigen::Matrix<T, 6, 6> spatialCross(const Eigen::Vector<T, 6> &v) {
    Eigen::Matrix<T, 6, 6> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(3, 0, 3, 3) = euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return std::move(tmp);
}

// V x*
template <typename T> Eigen::Matrix<T, 6, 6> spatialCrossStar(const Eigen::Vector<T, 6> &v) {
    Eigen::Matrix<T, 6, 6> tmp;
    tmp.setZero();
    Eigen::Matrix3<T> wx = euclideanCross<T>(v.block(0, 0, 3, 1));
    tmp.block(0, 0, 3, 3) = wx;
    tmp.block(0, 3, 3, 3) = euclideanCross<T>(v.block(3, 0, 3, 1));
    tmp.block(3, 3, 3, 3) = wx;
    return std::move(tmp);
}

template <typename T> struct SpatialTransformHelper {
    SpatialTransformHelper(const Utils::Transform &A, const Utils::Transform &B) : _A(A), _B(B) {
        // r: origin of B in coordinate A
        r = _A.mapFromWorldToLocalPosition(B.origin);
        E = _B.getWorldRotation().transpose() * _A.getWorldRotation();
    }
    // motion vector Pl¨ucker transform from A to B
    Eigen::Matrix<T, 6, 6> motionSpatialTransformAtoB() {
        Eigen::Matrix<T, 6, 6> X_A_to_B;
        X_A_to_B.setZero();
        X_A_to_B.block(0, 0, 3, 3) = E;
        X_A_to_B.block(3, 0, 3, 3) = -E * euclideanCross(r);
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
    const Utils::Transform &_A;
    const Utils::Transform &_B;
};

template <typename T>
Eigen::Matrix<T, 6, 6> spatialInertia(const Eigen::Matrix3<T> &Ic, const Eigen::Vector3<T> &c, T mass) {
    Eigen::Matrix<T, 6, 6> tmp;
    Eigen::Matrix3<T> cx = euclideanCross(c);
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
    I.resize(link_num);
    X.resize(link_num);
    XT.resize(link_num);
    auto &links = _skeleton->getLinks();
    auto &joints = _skeleton->getJoints();
    for (int i = 0; i < link_num; ++i) {
        std::string &link_name = _skeleton->link_index[i];
        std::string &joint_name = _skeleton->joint_index[i];
        // Eigen::Vector3f com =
        //     joints[joint_name]->transform.mapFromWorldToLocalPosition(links[link_name]->transform.origin);
        Eigen::Vector3f &com = links[link_name]->transform.local_origin;
        I[i] = spatialInertia<float>(links[link_name]->inertia(), com, links[link_name]->mass());
        std::cout << "link:" << i << ", intertia=" << I[i] << std::endl;
        X[i].resize(link_num);
        origin_link_transform[i] = _skeleton->getLink(i)->transform;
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
        origin_joint_transform[i] = _skeleton->getJoint(i)->transform;
    }
    // joint_position(1) = M_PI / 3;
    // std::cout << "inverse kinematic" << std::endl;
    // joint_force = inverseKinematics(joint_accelerate, joint_velocity, joint_position);
    // for (int i = 1; i < link_num; ++i) {
    //     std::cout << "link id=" << i << std::endl;
    //     std::cout << "I=" << I[i] << std::endl;
    // }
    // std::cout << "joint force=" << joint_force << std::endl;
    // std::cout << "forward kinematic" << std::endl;
    // joint_accelerate = forwardKinematics(joint_force, joint_velocity, joint_position);
    // std::cout << "joint acc=" << joint_accelerate << std::endl;
    /* Symbolic::SymEnv::initialize();
    int DoF = _skeleton->degreeOfFreedom();
    Symbolic::TransformTreeSystem<Symbolic::Expression> system;
    Eigen::VectorXs q = Symbolic::makeVectorSymbol("q", DoF);
    Symbolic::Symbol t("t");
    Symbolic::addDepend(q, t);
    for (int i = 0; i < DoF; ++i) {
        std::cout << "q" << q(i) << std::endl;
    }
    Eigen::VectorXe q_dot = Symbolic::diff<Symbolic::Symbol>(q, t);
    Eigen::VectorXe q_dot_dot = Symbolic::diff<Symbolic::Expression>(q_dot, t);
    Eigen::VectorXe tau(DoF);
    for (int i = 0; i < DoF; ++i) {
        std::cout << "q_dot" << q_dot(i) << std::endl;
        std::cout << "q_dot_dot" << q_dot_dot(i) << std::endl;
    }
    convertMatrix(tau, Symbolic::makeVectorSymbol("tau", DoF));
    std::cout << "DoF=" << DoF << std::endl;
    int index = 0;
    std::unordered_map<std::string, int> index_map;
    for (auto &joint : _skeleton->getJoints()) {
        Symbolic::Transform<Symbolic::Expression> transform;
        convertTransform(transform, joint.second->transform);
        system.addNode(joint.first, transform);
    }
    for (auto &link : _skeleton->getLinks()) {
        Symbolic::Transform<Symbolic::Expression> transform;
        convertTransform(transform, link.second->transform);
        system.addNode(link.first, transform);
    }
    for (auto &joint : _skeleton->getJoints()) {
        std::string parent_name = joint.second->parentLinkName();
        std::string child_name = joint.second->childLinkName();
        system.setParentChild(joint.first, child_name);
        if (_skeleton->jointLinkGraph().pred(parent_name).size()) {
            auto parent_it = _skeleton->jointLinkGraph().pred(parent_name).begin();
            system.setParentChild(parent_it->first, joint.first);
        }
    }
    system.printHierarchy();
    std::unordered_map<std::string, std::shared_ptr<Kinematics::VernonJoint>> &joints = _skeleton->getJoints();
    for (auto it = joints.begin(); it != joints.end(); ++it) {
        index_map[it->first] = index;
        std::cout << "joint name:" << it->second->name() << std::endl;
        if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
            std::cout << "cotinuous" << std::endl;
            Eigen::Vector3e axis;
            convertMatrix(axis, joint->axis());
            std::cout << "axis=" << axis << std::endl;
            system.rotate(joint->_name, q[index++], axis);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
            std::cout << "revolute" << std::endl;
            Eigen::Vector3e axis;
            convertMatrix(axis, joint->axis());
            std::cout << "axis=" << axis << std::endl;
            system.rotate(joint->_name, q[index++], axis);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
            std::cout << "prismatic" << std::endl;
            Eigen::Vector3e axis;
            convertMatrix(axis, joint->axis());
            Eigen::Vector3e offset = q[index++] * axis;
            system.translate(joint->_name, offset);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
            std::cout << "planar" << std::endl;
        } else {
            std::cout << "unknow" << std::endl;
        }
    }
    Eigen::MatrixXe M(DoF, DoF);
    Eigen::MatrixXe C(DoF, DoF);
    M.setZero();
    C.setZero();
    for (auto &link : _skeleton->getLinks()) {
        std::string name = link.second->name();
        std::shared_ptr<Kinematics::VernonJoint> joint;
        if (_skeleton->jointLinkGraph().pred(name).size()) {
            auto parent_it = _skeleton->jointLinkGraph().pred(name).begin();
            joint = _skeleton->getJoints()[parent_it->first];
        }
        Eigen::MatrixXe Mc(6, 6);
        Eigen::Matrix3e I0;
        Eigen::MatrixXe omega_flow(6, 6);
        omega_flow.setZero();
        std::cout << "link name=" << name << std::endl;
        convertMatrix(I0, link.second->inertia());
        std::cout << "I0=" << I0 << std::endl;
        Mc.setIdentity();
        Mc *= link.second->mass();
        Eigen::Matrix3e R = system.node(link.first).getWorldRotation();
        Mc.block(3, 3, 3, 3) = R * I0 * R.transpose();
        std::cout << "Mc=" << Mc << std::endl;
        Eigen::MatrixXe J(6, DoF);
        if (!joint) { // root link
            continue;
        } else if (auto pris_joint = std::dynamic_pointer_cast<Kinematics::PrismaticJoint>(joint)) {
            Eigen::Vector3e com = system.node(link.first).origin;
            Eigen::MatrixXe Jv = Symbolic::diff(com, q);
            std::cout << "Jv=" << Jv << std::endl;
            Eigen::MatrixXe Jw(3, DoF);
            Jw.setZero();
            std::cout << "Jw=" << Jw << std::endl;
            J.block(0, 0, Jv.rows(), Jv.cols()) = Jv;
            J.block(Jv.rows(), 0, Jw.rows(), Jw.cols()) = Jw;
        } else if (auto rev_joint = std::dynamic_pointer_cast<Kinematics::ContinousJoint>(joint)) {
            Eigen::Vector3e com = system.node(link.first).origin;
            Eigen::MatrixXe Jv = Symbolic::diff(com, q);
            std::cout << "Jv=" << Jv << std::endl;
            Eigen::Vector3e axis;
            convertMatrix(axis, rev_joint->axis());
            Eigen::Vector3e w = system.mapFromLocalToWorldVector(joint->name(), axis) * q_dot(index_map[joint->name()]);
            std::cout << "angular velocity=" << w << std::endl;
            omega_flow.block(3, 3, 3, 3) = Star(w);
            Eigen::MatrixXe Jw(3, DoF);
            Jw.setZero();
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < DoF; ++j) {
                    Jw(i, j) = w(i).coeff(q_dot(j));
                }
            }
            std::cout << "Jw=" << Jw << std::endl;
            J.block(0, 0, Jv.rows(), Jv.cols()) = Jv;
            J.block(Jv.rows(), 0, Jw.rows(), Jw.cols()) = Jw;
        } else if (auto rev_joint = std::dynamic_pointer_cast<Kinematics::RevolauteJoint>(joint)) {
            Eigen::Vector3e com = system.node(link.first).origin;
            Eigen::MatrixXe Jv = Symbolic::diff(com, q);
            std::cout << "Jv=" << Jv << std::endl;
            Eigen::Vector3e axis;
            convertMatrix(axis, rev_joint->axis());
            Eigen::Vector3e w = system.mapFromLocalToWorldVector(joint->name(), axis) * q_dot[index_map[joint->name()]];
            std::cout << "angular velocity=" << w << std::endl;
            omega_flow.block(3, 3, 3, 3) = Star(w);
            Eigen::MatrixXe Jw(3, DoF);
            Jw.setZero();
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < DoF; ++j) {
                    Jw(i, j) = w(i).coeff(q_dot(j));
                }
            }
            std::cout << "Jw=" << Jw << std::endl;
            J.block(0, 0, Jv.rows(), Jv.cols()) = Jv;
            J.block(Jv.rows(), 0, Jw.rows(), Jw.cols()) = Jw;
        } else {
            continue;
        }
        std::cout << "J=" << J << std::endl;
        std::cout << "dJ/dt=" << Symbolic::diff(J, t) << std::endl;
        M += J.transpose() * Mc * J;
        C += J.transpose() * Mc * Symbolic::diff(J, t) + J.transpose() * omega_flow * Mc * J;
    }
    std::cout << "M=" << Symbolic::simplify(M) << std::endl;
    std::cout << "C=" << Symbolic::simplify(C) << std::endl;*/
    // Symbolic::Latex latex("multibody.tex");
}

MultiBody::MultiBody(Kinematics::Skeleton *skeleton) { setSkeleton(skeleton); }

JointParam MultiBody::calcJointParam(int joint_id, const Eigen::VectorXf &q, const Eigen::VectorXf &q_dot) {
    std::shared_ptr<Kinematics::VernonJoint> &joint = _skeleton->getJoint(joint_id);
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
        param.Xj.block(3, 0, 3, 3) = -euclideanCross(offset);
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
    std::vector<Eigen::Vector<float, 6>> v(link_num);
    std::vector<Eigen::Vector<float, 6>> a(link_num);
    std::vector<Eigen::Vector<float, 6>> f(link_num);
    // extern force
    std::vector<Eigen::Vector<float, 6>> fx(link_num);
    float g = 9.8;
    for (int i = 0; i < link_num; ++i) {
        fx[i].setZero();
    }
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
        Utils::Transform prev_joint_coord;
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
    Eigen::VectorXf real_C = C;
    Eigen::MatrixXf real_H = H;
    cartPoleCH(real_C, real_H, q_dot, q);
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
    std::vector<Eigen::Vector<float, 6>> v(link_num);
    std::vector<Eigen::Vector<float, 6>> c(link_num);
    std::vector<Eigen::Vector<float, 6>> a(link_num);
    // force offset
    std::vector<Eigen::Vector<float, 6>> pA(link_num);
    // extern force
    std::vector<Eigen::Vector<float, 6>> fx(link_num);
    // ariculated body inertia
    std::vector<Eigen::Matrix<float, 6, 6>> IA(link_num);
    std::vector<Eigen::MatrixXf> U(link_num);
    std::vector<Eigen::MatrixXf> D(link_num);
    float g = 9.8;
    for (int i = 0; i < link_num; ++i) {
        fx[i].setZero();
    }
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
        Utils::Transform prev_joint_coord;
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
    for (auto it = _skeleton->getJoints().begin(); it != _skeleton->getJoints().end(); ++it) {
        int j_id = it->second->joint_id;
        int start_idx = joint_start_index[j_id];
        if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::ContinousJoint>(it->second)) {
            // std::cout << "cotinuous" << std::endl;
            _skeleton->getTransformSystem().rotateWithRefCoord(joint->_name, q(start_idx), joint->axis(),
                                                               joint->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::RevolauteJoint>(it->second)) {
            // std::cout << "revolute" << std::endl;
            _skeleton->getTransformSystem().rotateWithRefCoord(joint->_name, q(start_idx), joint->axis(),
                                                               joint->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PrismaticJoint>(it->second)) {
            // std::cout << "prismatic" << std::endl;
            _skeleton->getTransformSystem().translateWithRefCoord(joint->_name, q(start_idx) * joint->axis(),
                                                                  joint->transform);
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::PlanarJoint>(it->second)) {
            // std::cout << "planar" << std::endl;
        } else if (auto joint = std::dynamic_pointer_cast<PhysicsEngine::Kinematics::FloatingJoint>(it->second)) {
            // std::cout << "floating" << std::endl;
            Eigen::Matrix4f general_trans = Eigen::Matrix4f::Identity();
            Eigen::Matrix3f rot = Utils::getRotation<float>(q.block(start_idx, 0, 3, 1));
            general_trans.block(0, 0, 3, 3) = rot;
            general_trans.block(0, 3, 3, 1) = q.block(start_idx + 3, 0, 3, 1);
            _skeleton->getTransformSystem().generalTransformWithRefCoord(joint->_name, general_trans, joint->transform);
        }
    }
}

void MultiBody::step(float delta_t) {
    // joint_accelerate = forwardKinematics(joint_force, joint_velocity, joint_position);
    joint_accelerate = articulatedBodyForwardKinematics(joint_force, joint_velocity, joint_position);
    // std::cout << "q_dot_dot=" << joint_accelerate << std::endl;
    joint_velocity += joint_accelerate * delta_t;
    Eigen::VectorXf delta_q = joint_velocity * delta_t;
    updateConfiguration(delta_q);
    joint_position += delta_q;
}

} // namespace PhysicsEngine
} // namespace Vernon