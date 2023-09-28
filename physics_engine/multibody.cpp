#include "multibody.h"
#include "math/symbolic/symbolic.h"

namespace Vernon {
namespace PhysicsEngine {

template <typename T, int Rows, int Cols>
void convertMatrix(Eigen::Matrix<Symbolic::Expression, Rows, Cols> &dst, const Eigen::Matrix<T, Rows, Cols> &src) {
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            dst(i, j) = src(i, j);
        }
    }
}

template <typename T> void convertMatrix(Eigen::MatrixX<Symbolic::Expression> &dst, const Eigen::MatrixX<T> &src) {
    for (int i = 0; i < src.rows(); ++i) {
        for (int j = 0; j < src.cols(); ++j) {
            dst(i, j) = src(i, j);
        }
    }
}

void convertTransform(Symbolic::Transform<Symbolic::Expression> &dst, const Utils::Transform &src) {
    convertMatrix(dst.origin, src.origin);
    convertMatrix(dst.axis_x, src.axis_x);
    convertMatrix(dst.axis_y, src.axis_y);
    convertMatrix(dst.axis_z, src.axis_z);
    convertMatrix(dst.local_axis_x, src.local_axis_x);
    convertMatrix(dst.local_axis_y, src.local_axis_y);
    convertMatrix(dst.local_axis_z, src.local_axis_z);
}

template <typename T> Eigen::Matrix3<T> Star(Eigen::Vector3<T> &a) {
    Eigen::Matrix3<T> res;
    res << 0.0, -a[2], a[1], a[2], 0.0, -a[0], -a[1], a[0], 0.0;
    return res;
}

MultiBody::MultiBody(Kinematics::Skeleton *skeleton) : _skeleton(skeleton) {
    Symbolic::SymEnv::initialize();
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
    // Symbolic::Expression L = kinematic_energy - potential_energy;
    // Symbolic::Expression lhs = L.diff(q_dot).diff(t) - L.diff(q);
    // Symbolic::Expression M = lhs.coeff(q_dot_dot);
    // Symbolic::Expression C = lhs - M * q_dot_dot;
    std::cout << "M=" << Symbolic::simplify(M) << std::endl;
    std::cout << "C=" << Symbolic::simplify(C) << std::endl;
    // Symbolic::Latex latex("multibody.tex");
    // latex << M << std::endl;
    // latex << C << std::endl;
}

void MultiBody::setForce(const std::string &joint_name, const Eigen::Vector3f &force) {}

void MultiBody::setTorque(const std::string &joint_name, const Eigen::Vector3f &torque) {}

void MultiBody::step(float delta_t) {}

} // namespace PhysicsEngine
} // namespace Vernon