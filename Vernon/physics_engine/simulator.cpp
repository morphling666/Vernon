#include "simulator.h"
#include "particle.h"
#include "rigid_body.h"
#include "scene/scene.h"
#include <chrono>

namespace Vernon {
namespace PhysicsEngine {

void PhysicsSimulator::setScene(Scene *sc) { scene = sc; }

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

void PhysicsSimulator::handleCollision() {}

void PhysicsSimulator::collisionDetection() {}

void PhysicsSimulator::collisionResponse(CollisionEvent &event) {}

void PhysicsSimulator::update() {
    for (auto &multibody : multibodys)
        multibody->step(_time_step / 1000.0);
    // ECS::EntityManager *manager = World::currentWorld()->manager();
    // collisionDetection();
    // while (!collision_events.empty()) {
    //     CollisionEvent &event = collision_events.front();
    //     collisionResponse(event);
    // }
    // _time_stamp += _time_step;
    // manager->hasAnyComponent<Particle, RigidBody>(entities.begin(), entities.end(), [this, manager](ECS::Entity
    // entity) {
    //     if (manager->hasComponent<Particle>(entity)) {
    //         manager->getComponent<Particle>(entity).step(_time_step / 1000.0);
    //     } else if (manager->hasComponent<RigidBody>(entity)) {
    //         manager->getComponent<RigidBody>(entity).preprocessStatus(_time_step / 1000.0);
    //     }
    // });
}

Eigen::MatrixXd PhysicsSimulator::constraintJacobi(Kinematics::Joint *joint, Geometry::Object *parent, Geometry::Object *child) const {
    Eigen::MatrixXd jacobi(joint->degreeOfFreedom(), u.size());
    Eigen::Vector3d anchor = joint->frame().origin().cast<double>();
    Eigen::Vector3d parent_centroid = parent->frame().origin().cast<double>();
    Eigen::Vector3d child_centroid = child->frame().origin().cast<double>();
    int poffset = 0;
    int coffset = 0;
    switch (joint->jointType()) {
    case Kinematics::JointType::FixedJoint:
        break;
    case Kinematics::JointType::RevolauteJoint:
        break;
    case Kinematics::JointType::ContinousJoint:
        break;
    case Kinematics::JointType::PrismaticJoint:
        break;
    case Kinematics::JointType::PlanarJoint:
        break;
    case Kinematics::JointType::CylindricalJoint:
        break;
    case Kinematics::JointType::UniversalJoint:
        break;
    case Kinematics::JointType::SphericalJoint:
        jacobi.block(0, poffset, 3, 3) = Eigen::Matrix3d::Identity();
        if (auto rigid = parent->physicsMaterial<RigidBody>()) {
            Eigen::Vector3d r = anchor - parent_centroid;
            jacobi.block(0, poffset + 3, 3, 3) = -parent->frame().getWorldRotation().cast<double>() * Utils::euclideanCross<double>(r);
        }
        jacobi.block(0, coffset, 3, 3) = -Eigen::Matrix3d::Identity();
        if (auto rigid = child->physicsMaterial<RigidBody>()) {
            Eigen::Vector3d r = anchor - child_centroid;
            jacobi.block(0, coffset + 3, 3, 3) = parent->frame().getWorldRotation().cast<double>() * Utils::euclideanCross<double>(r);
        }
        break;
    case Kinematics::JointType::FloatingJoint:
        break;
    default:
        break;
    }
    return jacobi;
}

void PhysicsSimulator::step() {
    // addContactConstrain();
    int link_size = objects.size();
    for (auto &joint: joints) {
        auto plink = scene->getObjectByName(joint->parentLinkName());
        auto clink = scene->getObjectByName(joint->childLinkName());
        joint_force[joint].jacobi = constraintJacobi(joint, clink.get(), plink.get());
        Eigen::MatrixXd &J = joint_force[joint].jacobi;
        // force add lambda * J
        joint_force[joint].lambda.resize(J.rows());
        H.block(0, 6 * link_size, 6 * link_size, J.rows()) = -J.transpose();
        H.block(6 * link_size, 0, 6 * link_size, 6 * link_size) = J;
    }
    // for (int i = 0; i < objects.size(); ++i) {
    //     if (auto rigid = objects[i]->physicsMaterial<RigidBody>()) {
    //         Eigen::Matrix3d R = objects[i]->frame().getWorldRotation().cast<double>();
    //         Eigen::Matrix3d I_c = R * rigid->inertia().cast<double>() * R.transpose();
    //         H.block(pos_offset[i], pos_offset[i], 3, 3) = rigid->mass() * Eigen::Matrix3d::Identity();
    //         H.block(pos_offset[i] + 3, pos_offset[i] + 3, 3, 3) = I_c;
    //         C.block(pos_offset[i], 0, 3, 1).setZero();
    //         // w x I_c w
    //         C.block(pos_offset[i] + 3, 0, 3, 1) = rigid->angularVelocity().cross(I_c * rigid->angularVelocity());
    //     } else if (auto particle = objects[i]->physicsMaterial<Particle>()) {
    //         H.block(pos_offset[i], pos_offset[i], 3, 3) = particle->mass() * Eigen::Matrix3d::Identity();
    //         C.block(pos_offset[i], 0, 3, 1).setZero();
    //     }
    // }

}

} // namespace PhysicsEngine
} // namespace Vernon