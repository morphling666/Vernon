#include "robot.h"
#include "math/autodiff.h"
#include "utils/format.hpp"
#include "world/name.h"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"

#include <vector>

using namespace vernon::physics;

namespace vernon {
namespace robotics {

Robot::Robot(world::World &world, world::Entity root) : world_(&world), root_(root) {
    VERNON_EXPECT(world.has<Articulation>(root), "a robot's root {} is the root of an articulation",
                  world::describe(root));
    skeleton_ = articulation().model;
    model_.setSkeleton(skeleton_.get());
    autodiff_model_ = std::make_unique<MultiBodyAutoDiff>(skeleton_.get());
}

const Articulation &Robot::articulation() const { return world_->get<Articulation>(root_)->get(); }

void Robot::setStateVector(const Eigen::VectorXd &configuration, const Eigen::VectorXd &gv) {
    Articulation &state = world_->write<Articulation>(root_)->get();
    state.q = configuration;
    state.v = gv;
    poseLinks(*world_, root_).expect("a robot's articulation places its links");
}

void Robot::setInputForce(const Eigen::VectorXd &input) { world_->write<Articulation>(root_)->get().tau = input; }

Eigen::VectorXd Robot::getStateVector() const {
    const Articulation &state = articulation();
    Eigen::VectorXd state_vector(state.q.size() + state.v.size());
    state_vector << state.q, state.v;
    return state_vector;
}

std::array<Eigen::MatrixXd, 2> Robot::linearize(const Eigen::VectorXd &state, const Eigen::VectorXd &input) const {
    return ForwardDiff::jacobian(
        [this](const AutoDiffVectord &state, const AutoDiffVectord &u) {
            int dof = degreeOfFreedom();
            int config_len = configLength();
            // note: composed with [gv, gv_dot] instead of [q_dot, gv_dot]
            AutoDiffVectord result(dof + dof);
            result.segment(0, dof) = state.segment(config_len, dof);
            /// TODO: consider the actuator number
            result.segment(dof, dof) =
                autodiff_model_->forwardKinematics(u, state.segment(config_len, dof), state.segment(0, config_len))
                    .gv_dot;
            return result;
        },
        state, input);
}

RobotDynamics Robot::dynamics() const {
    const Articulation &state = articulation();
    IKResult<f64> kinematics = model_.inverseKinematics(Eigen::VectorXd::Zero(state.v.size()), state.v, state.q);
    Eigen::MatrixXd mass = model_.calcInertiaTerm(kinematics.X, kinematics.joint_param, state.q);
    return {std::move(kinematics), std::move(mass)};
}

std::pair<int, int> Robot::stateOffset(const std::string &joint_name) const { return model_.stateOffset(joint_name); }

int Robot::jointBone(const std::string &joint_name) const {
    const kinematics::KinematicGraph &graph = skeleton().kinematicGraph();
    return graph.succBoneOfJoint(graph.getJointId(joint_name));
}

std::vector<world::Entity> Robot::parts() const {
    std::vector<world::Entity> found;
    std::vector<world::Entity> owners{root_};
    for (usize next = 0; next < owners.size(); ++next) {
        for (const world::Entity owned : world_->sources<world::OwnedBy>(owners[next])) {
            found.push_back(owned);
            owners.push_back(owned);
        }
    }
    return found;
}

Option<world::Entity> Robot::part(const std::string &name) const {
    for (const world::Entity owned : parts()) {
        const auto owned_name = world_->get<world::Name>(owned);
        if (owned_name && owned_name->get().value == name) {
            return owned;
        }
    }
    return none;
}

Option<int> Robot::boneOf(world::Entity part) const {
    const std::vector<world::Entity> &links = articulation().links;
    for (world::Entity entity = part; world_->alive(entity);) {
        if (const auto found = std::find(links.begin(), links.end(), entity); found != links.end()) {
            return static_cast<int>(found - links.begin());
        }
        const auto local = world_->get<ParentFromLocal>(entity);
        if (!local) {
            break;
        }
        entity = local->get().parent;
    }
    return none;
}

Option<LinkPose> Robot::worldPose(world::Entity entity) const {
    const auto world_from_local = world_->get<WorldFromLocal>(entity);
    if (!world_from_local) {
        return none;
    }
    const auto pose = transformAs<LinkPose>(world_from_local->get().transform);
    if (!pose) {
        return none;
    }
    return pose->get();
}

LinkPose Robot::linkPose(int bone) const {
    return worldPose(articulation().links.at(bone)).expect("a robot's links are placed by rigid transforms");
}

Eigen::MatrixXd Robot::computeJointTorqueRegressor(const Eigen::VectorXd &q, const Eigen::VectorXd &v,
                                                   const Eigen::VectorXd &v_dot) {
    int link_num = skeleton().kinematicGraph().boneCount();
    constexpr int param_num = 10;
    // [m, m*c_x, m*c_y, m*c_z, I_xx, I_yy, I_zz, I_xy, I_xz, I_yz]
    int total_param_num = (link_num - 1) * param_num;
    Eigen::VectorXd theta = Eigen::VectorXd::Ones(total_param_num);
    for (int i = 1; i < link_num; ++i) {
        int base_idx = (i - 1) * param_num;
        theta.segment<3>(base_idx + 7) = Eigen::Vector3d::Zero();
    }
    // M(q) + C(q, v) = tau = Y(q, v, v_dot) * theta
    auto result = ForwardDiff::jacobian(
        [this, param_num, link_num, &q, &v, &v_dot](const AutoDiffVectord &param) {
            std::vector<SpatialMatrix<AutoDiffXd>> sp_inertia(link_num);
            for (int i = 1; i < link_num; ++i) {
                Eigen::Matrix3<AutoDiffXd> inertia;
                int base_idx = (i - 1) * param_num;
                inertia(0, 0) = param(base_idx + 4);
                inertia(0, 1) = param(base_idx + 7);
                inertia(0, 2) = param(base_idx + 8);
                inertia(1, 0) = inertia(0, 1);
                inertia(1, 1) = param(base_idx + 5);
                inertia(1, 2) = param(base_idx + 9);
                inertia(2, 0) = inertia(0, 2);
                inertia(2, 1) = inertia(1, 2);
                inertia(2, 2) = param(base_idx + 6);
                // I - m*[c]*[c] = param[4: 10]
                Eigen::Matrix3<AutoDiffXd> hx = utils::euclideanCross<AutoDiffXd>(param.segment<3>(base_idx + 1));
                sp_inertia[i].block(0, 0, 3, 3) = inertia;
                sp_inertia[i].block(0, 3, 3, 3) = hx;
                sp_inertia[i].block(3, 0, 3, 3) = -hx;
                sp_inertia[i].block(3, 3, 3, 3) = param(base_idx) * Eigen::Matrix3<AutoDiffXd>::Identity();
            }
            auto ik_result = autodiff_model_->inverseKinematics(sp_inertia, v_dot, v, q);
            return ik_result.tau;
        },
        theta);
    return result[0];
}

double Robot::mass() const {
    double m = 0;
    for (int bone = 1; bone < skeleton().kinematicGraph().boneCount(); ++bone) {
        m += skeleton().boneInertia(bone).mass;
    }
    return m;
}

Eigen::Matrix3d Robot::inertia() const {
    Eigen::Matrix3d I(Eigen::Matrix3d::Zero());
    const Eigen::Vector3d com = centerOfMass();
    for (int bone = 1; bone < skeleton().kinematicGraph().boneCount(); ++bone) {
        const BodyInertia &link = skeleton().boneInertia(bone);
        const LinkPose pose = linkPose(bone);
        const Eigen::Vector3d d = pose.mapPoint(link.center) - com;
        const Eigen::Matrix3d orient = pose.linear();
        I += orient * link.rotational * orient.transpose() +
             link.mass * (d.dot(d) * Eigen::Matrix3d::Identity() - d * d.transpose());
    }
    return I;
}

Eigen::Vector3d Robot::centerOfMass() const {
    Eigen::Vector3d com(0, 0, 0);
    double total_mass = 0;
    for (int bone = 1; bone < skeleton().kinematicGraph().boneCount(); ++bone) {
        const BodyInertia &link = skeleton().boneInertia(bone);
        com += link.mass * linkPose(bone).mapPoint(link.center);
        total_mass += link.mass;
    }
    if (total_mass > 0)
        return com / total_mass;
    return com;
}

} // namespace robotics
} // namespace vernon
