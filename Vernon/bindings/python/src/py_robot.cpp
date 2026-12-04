#include "py_robot.h"
#include "asset/asset_service.h"
#include "model/model_assets.h"
#include "model/prefab_physics.h"
#include "py_allowed.h"
#include "py_world.h"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"
#include <stdexcept>

namespace vernon {

PyRobot::PyRobot(const VernonEngineWorld *world) {
    if (world != nullptr) {
        world_ = &worldOf(*world);
        return;
    }
    own_world_ = std::make_unique<world::World>();
    own_world_->addDerivation<TransformHierarchy>();
    world_ = own_world_.get();
}

PyRobot::~PyRobot() {
    if (robot_ != nullptr && own_world_ == nullptr) {
        const world::Entity root = robot_->root();
        robot_.reset();
        world_->destroy(root).expect("a robot's root lives until the robot goes");
    }
}

void PyRobot::loadPrefab(const std::string &asset_id) {
    if (robot_) {
        throw std::runtime_error("the robot is already loaded");
    }
    requireAllowed(world::checkStructural(*world_));
    const asset::AssetId id(asset_id);
    if (auto valid = id.validate(); !valid) {
        throw std::runtime_error(valid.unwrap_err());
    }
    auto prefab = asset::AssetService::load<PrefabAsset>(id);
    if (!prefab) {
        throw std::runtime_error("cannot load robot prefab '" + asset_id + "': " + prefab.unwrap_err());
    }
    auto spawned = physics::spawnSimulated(*world_, *prefab.unwrap());
    if (!spawned) {
        throw std::runtime_error("cannot spawn robot prefab '" + asset_id + "': " + spawned.unwrap_err());
    }
    const world::Entity root = spawned.unwrap().nodes.front();
    for (const auto *records : {&spawned.unwrap().resources.meshes, &spawned.unwrap().resources.materials}) {
        for (const auto &[rec_id, record] : *records) {
            world_->set(record, world::OwnedBy{root}).expect("a robot's records and root are alive");
        }
    }
    robot_ = std::make_unique<robotics::Robot>(*world_, root);
}

robotics::Robot &PyRobot::robot() {
    if (!robot_) {
        throw std::runtime_error("no robot is loaded");
    }
    return *robot_;
}

Eigen::MatrixXd PyRobot::computeJointTorqueRegressor(const Eigen::Ref<const Eigen::VectorXd> &q,
                                                     const Eigen::Ref<const Eigen::VectorXd> &v,
                                                     const Eigen::Ref<const Eigen::VectorXd> &vdot) {
    return robot().computeJointTorqueRegressor(q, v, vdot);
}

} // namespace vernon
