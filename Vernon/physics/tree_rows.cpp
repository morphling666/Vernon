#include "physics/tree_rows.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <tuple>

namespace vernon::physics {
namespace {

using kinematics::JointParamType;
using kinematics::JointPose;

i32 configWidth(i32 type) {
    switch (type) {
    case tree::revolute:
    case tree::prismatic:
        return 1;
    case tree::ball:
        return 4;
    case tree::free:
        return 7;
    default:
        return 0;
    }
}

i32 dofWidth(i32 type) {
    switch (type) {
    case tree::revolute:
    case tree::prismatic:
        return 1;
    case tree::ball:
        return 3;
    case tree::free:
        return 6;
    default:
        return 0;
    }
}

Eigen::Quaterniond quaternionAt(const f64 *wxyz) { return {wxyz[0], wxyz[1], wxyz[2], wxyz[3]}; }

/// The rotation a ball or free joint's velocity turns by between the model's axes and the row's at configuration `q`.
Eigen::Matrix3d rowFromModel(const TreeRow::Link &link, const Eigen::VectorXd &q) {
    const Eigen::Quaterniond turn = quaternionAt(q.data() + link.model_config).normalized();
    if (link.type == tree::free) {
        return Eigen::Quaterniond(link.base.linear()) * turn.toRotationMatrix();
    }
    return turn.toRotationMatrix();
}

std::vector<f64> rowMotion(const TreeRow &row, const Eigen::VectorXd &q, const Eigen::VectorXd &motion) {
    std::vector<f64> mapped(row.dofs, 0.0);
    for (const TreeRow::Link &link : row.links) {
        const i32 width = dofWidth(link.type);
        if (link.type == tree::ball || link.type == tree::free) {
            const Eigen::Matrix3d turn = rowFromModel(link, q);
            for (i32 part = 0; part < width; part += 3) {
                const Eigen::Vector3d turned = turn * motion.segment<3>(link.model_dof + part);
                std::copy(turned.data(), turned.data() + 3, mapped.begin() + link.dof + part);
            }
            continue;
        }
        for (i32 k = 0; k < width; ++k) {
            mapped[link.dof + k] = motion(link.model_dof + k);
        }
    }
    return mapped;
}

} // namespace

u32 TreeLayout::rowCount() const {
    u32 rows = 0;
    for (const TreeClass &type : classes) {
        rows += type.rows;
    }
    return rows;
}

std::pair<std::vector<f64>, std::vector<f64>> TreeRow::state(const Eigen::VectorXd &q, const Eigen::VectorXd &v) const {
    std::vector<f64> configuration(configs, 0.0);
    for (const Link &link : links) {
        if (link.type != tree::free) {
            std::copy_n(q.data() + link.model_config, configWidth(link.type), configuration.begin() + link.config);
            continue;
        }
        const Eigen::Quaterniond turn =
            Eigen::Quaterniond(link.base.linear()) * quaternionAt(q.data() + link.model_config).normalized();
        const Eigen::Vector3d origin = link.base.mapPoint(q.segment<3>(link.model_config + 4));
        const std::array<f64, 7> pose{turn.w(), turn.x(), turn.y(), turn.z(), origin.x(), origin.y(), origin.z()};
        std::copy(pose.begin(), pose.end(), configuration.begin() + link.config);
    }
    return {std::move(configuration), rowMotion(*this, q, v)};
}

std::vector<f64> TreeRow::forces(const Eigen::VectorXd &q, const Eigen::VectorXd &tau) const {
    return rowMotion(*this, q, tau);
}

std::pair<Eigen::VectorXd, Eigen::VectorXd> TreeRow::modelState(const std::vector<f64> &q, const std::vector<f64> &v,
                                                                const Eigen::VectorXd &model_q) const {
    Eigen::VectorXd configuration = model_q;
    Eigen::VectorXd velocity = Eigen::VectorXd::Zero(dofs);
    for (const Link &link : links) {
        if (link.type == tree::free) {
            const Eigen::Quaterniond turn =
                Eigen::Quaterniond(link.base.linear()).conjugate() * quaternionAt(q.data() + link.config);
            const Eigen::Vector3d origin = link.base.inverse().mapPoint(
                Eigen::Vector3d(q[link.config + 4], q[link.config + 5], q[link.config + 6]));
            configuration.segment<7>(link.model_config) << turn.w(), turn.x(), turn.y(), turn.z(), origin.x(),
                origin.y(), origin.z();
        } else {
            for (i32 k = 0; k < configWidth(link.type); ++k) {
                configuration(link.model_config + k) = q[link.config + k];
            }
        }
        const i32 width = dofWidth(link.type);
        if (link.type == tree::ball || link.type == tree::free) {
            const Eigen::Matrix3d turn = rowFromModel(link, configuration).transpose();
            for (i32 part = 0; part < width; part += 3) {
                velocity.segment<3>(link.model_dof + part) =
                    turn * Eigen::Vector3d(v[link.dof + part], v[link.dof + part + 1], v[link.dof + part + 2]);
            }
            continue;
        }
        for (i32 k = 0; k < width; ++k) {
            velocity(link.model_dof + k) = v[link.dof + k];
        }
    }
    return {std::move(configuration), std::move(velocity)};
}

Result<TreeRow, std::string> buildTreeRow(const Articulation &articulation, const std::vector<BoneDrive> &drives,
                                          const JointPose &base) {
    const kinematics::LinkTree &model = *articulation.model;
    const kinematics::KinematicGraph &graph = model.kinematicGraph();
    const int bones = graph.boneCount();
    // Depth-first from the base, so that each link's subtree follows it: the rows' spans assume this order.
    std::vector<std::vector<int>> children(bones);
    for (int bone = 1; bone < bones; ++bone) {
        children.at(graph.parentBone(bone)).push_back(bone);
    }
    std::vector<int> order;
    std::vector<int> index(bones, -1);
    std::vector<int> pending(children[0].rbegin(), children[0].rend());
    while (!pending.empty()) {
        const int bone = pending.back();
        pending.pop_back();
        index[bone] = static_cast<int>(order.size());
        order.push_back(bone);
        pending.insert(pending.end(), children[bone].rbegin(), children[bone].rend());
    }

    const std::vector<JointPose> rests = graph.localPoses(graph.restConfiguration());
    TreeRow row;
    std::vector<i32> roots(order.size());
    for (usize k = 0; k < order.size(); ++k) {
        const int bone = order[k];
        const kinematics::JointParam &param = *graph.getJointParamById(bone);
        const std::string joint = "the joint into link " + graph.boneName(bone);
        const int parent = graph.parentBone(bone);
        TreeRow::Link link;
        link.bone = bone;
        std::tie(link.model_config, link.model_dof) = graph.stateOffset(bone);
        Eigen::Vector3f axis = Eigen::Vector3f::UnitZ();
        Option<kinematics::JointLimit> limit;
        switch (param.type()) {
        case JointParamType::Fixed:
            link.type = tree::fixed;
            break;
        case JointParamType::Revolute:
            link.type = tree::revolute;
            axis = param.as<kinematics::RevoluteJointParam>()->axis();
            limit = param.as<kinematics::RevoluteJointParam>()->limit();
            break;
        case JointParamType::Continuous:
            link.type = tree::revolute;
            axis = param.as<kinematics::ContinuousJointParam>()->axis();
            break;
        case JointParamType::Prismatic:
            link.type = tree::prismatic;
            axis = param.as<kinematics::PrismaticJointParam>()->axis();
            limit = param.as<kinematics::PrismaticJointParam>()->limit();
            break;
        case JointParamType::Spherical:
            link.type = tree::ball;
            break;
        case JointParamType::Floating:
            if (parent != 0) {
                return Err(joint + " floats below another link, which the articulation rows do not take");
            }
            link.type = tree::free;
            break;
        case JointParamType::Planar:
            return Err(joint + " is planar, which the articulation rows do not take");
        }
        JointPose rest = parent == 0 ? base * rests[bone] : rests[bone];
        if (link.type == tree::free) {
            link.base = rest;
            rest = JointPose{};
        }
        link.config = static_cast<i32>(row.configs);
        link.dof = static_cast<i32>(row.dofs);
        row.configs += static_cast<u32>(configWidth(link.type));
        row.dofs += static_cast<u32>(dofWidth(link.type));
        roots[k] = parent == 0 ? static_cast<i32>(k) : roots[index[parent]];
        row.joints.insert(row.joints.end(),
                          {parent == 0 ? -1 : index[parent], link.type, link.dof, link.config, roots[k]});
        const Eigen::Quaterniond turn(rest.linear());
        const Eigen::Vector3d &at = rest.translation();
        row.frames.insert(row.frames.end(), {axis.x(), axis.y(), axis.z(), at.x(), at.y(), at.z(), turn.w(), turn.x(),
                                             turn.y(), turn.z()});
        const BodyInertia &inertia = model.boneInertia(bone);
        const Eigen::Matrix3d &i = inertia.rotational;
        const Eigen::Vector3d &c = inertia.center;
        row.inertia.insert(row.inertia.end(),
                           {inertia.mass, c.x(), c.y(), c.z(), i(0, 0), i(1, 1), i(2, 2), i(0, 1), i(0, 2), i(1, 2)});

        const BoneDrive &drive = drives.at(bone);
        const Actuator *actuator = drive.actuator;
        const JointDynamics &passive = drive.dynamics;
        if (!(passive.damping >= 0.0) || !(passive.frictionloss >= 0.0) || !(passive.stiffness >= 0.0) ||
            !(passive.armature >= 0.0) || !std::isfinite(passive.springref)) {
            return Err(joint + " has a negative or undefined damping, friction, stiffness or armature");
        }
        if ((actuator != nullptr || passive.stiffness != 0.0) && dofWidth(link.type) != 1) {
            return Err(joint + " has a spring or an actuator but not one degree of freedom");
        }
        if (actuator != nullptr) {
            if (auto valid = actuator->motor.validate(); !valid) {
                return Err(joint + "'s actuator: " + std::move(valid).unwrap_err());
            }
        }
        for (i32 dof = 0; dof < dofWidth(link.type); ++dof) {
            std::array<f64, tree::dof_fields> fields{};
            fields[tree::dof_armature] = drive.dynamics.armature;
            fields[tree::dof_damping] = drive.dynamics.damping;
            fields[tree::dof_frictionloss] = drive.dynamics.frictionloss;
            fields[tree::dof_stiffness] = drive.dynamics.stiffness;
            fields[tree::dof_springref] = drive.dynamics.springref;
            if (limit && limit->hasLowerUpperLimit()) {
                fields[tree::dof_lower] = limit->lower;
                fields[tree::dof_upper] = limit->upper;
                fields[tree::dof_limited] = 1.0;
            }
            row.dof_parameters.insert(row.dof_parameters.end(), fields.begin(), fields.end());
            std::array<f64, tree::act_fields> drives_row{};
            f64 command = 0.0;
            if (actuator != nullptr) {
                const MotorAsset &motor = actuator->motor;
                i32 flags = 0;
                drives_row[tree::act_control] = motor.control == MotorControl::Torque     ? tree::torque
                                                : motor.control == MotorControl::Position ? tree::position
                                                                                          : tree::velocity;
                drives_row[tree::act_gear] = actuator->gear;
                drives_row[tree::act_kp] = motor.kp;
                drives_row[tree::act_kv] = motor.kv;
                drives_row[tree::act_effort] = std::min(motor.effort_limit, 1e30);
                if (motor.dc) {
                    drives_row[tree::act_saturation] = motor.dc->saturation_effort;
                    drives_row[tree::act_velocity_limit] = motor.dc->velocity_limit;
                    flags |= tree::act_has_dc;
                }
                if (actuator->control_range) {
                    drives_row[tree::act_low] = actuator->control_range->lower;
                    drives_row[tree::act_high] = actuator->control_range->upper;
                    flags |= tree::act_has_range;
                }
                drives_row[tree::act_flags] = flags;
                command = actuator->control;
                link.actuator = drive.actuator_entity;
                link.gear = actuator->gear;
            }
            row.actuators.insert(row.actuators.end(), drives_row.begin(), drives_row.end());
            row.command.push_back(command);
            row.dof_links.push_back(static_cast<i32>(k));
        }
        row.links.push_back(link);
        row.entities.push_back(articulation.links.at(bone));
    }
    row.spans.assign(order.size(), 1);
    for (usize k = order.size(); k-- > 0;) {
        const i32 parent = row.joints[(k * tree::joint_fields)];
        if (parent >= 0) {
            row.spans[parent] += row.spans[k];
        }
    }
    return Ok(std::move(row));
}

TreeRows::TreeRows(TreeLayout layout) : layout_(std::move(layout)), owners_(layout_.rowCount()) {}

Option<u32> TreeRows::row(world::Entity root) const {
    const auto found = rows_.find(root);
    return found == rows_.end() ? Option<u32>(none) : Option<u32>(found->second);
}

usize TreeRows::classOf(u32 row) const {
    for (usize type = 0; type < layout_.classes.size(); ++type) {
        const TreeClass &entry = layout_.classes[type];
        if (row >= entry.start && row < entry.start + entry.rows) {
            return type;
        }
    }
    return layout_.classes.size();
}

Result<Unit, std::string> TreeRows::assign(const std::vector<std::pair<world::Entity, u32>> &wanted) {
    std::unordered_map<world::Entity, u32> widths;
    for (const auto &[root, width] : wanted) {
        widths.emplace(root, width);
    }
    std::vector<world::Entity> owners = owners_;
    std::unordered_map<world::Entity, u32> rows = rows_;
    for (auto held = rows.begin(); held != rows.end();) {
        const auto width = widths.find(held->first);
        if (width == widths.end() || width->second > layout_.classes[classOf(held->second)].lanes) {
            owners[held->second] = world::Entity{};
            held = rows.erase(held);
        } else {
            ++held;
        }
    }
    for (const auto &[root, width] : wanted) {
        if (rows.count(root) != 0) {
            continue;
        }
        Option<u32> taken;
        for (const TreeClass &type : layout_.classes) {
            if (type.lanes < width) {
                continue;
            }
            for (u32 row = type.start; row < type.start + type.rows && !taken; ++row) {
                if (!owners[row].valid()) {
                    taken = row;
                }
            }
            if (taken) {
                break;
            }
        }
        if (!taken) {
            return Err("no free articulation row takes " + std::to_string(width) + " links and dofs");
        }
        owners[*taken] = root;
        rows.emplace(root, *taken);
    }
    owners_ = std::move(owners);
    rows_ = std::move(rows);
    widths_ = std::move(widths);
    return Ok(unit);
}

bool TreeRows::fits(const std::vector<std::pair<world::Entity, u32>> &wanted) const {
    TreeRows trial = *this;
    return trial.assign(wanted).is_ok();
}

Result<Unit, std::string> TreeRows::validate() const {
    u32 start = 0;
    u32 lanes = 0;
    for (const TreeClass &type : layout_.classes) {
        if (type.start != start || type.rows == 0 || type.lanes <= lanes || type.lanes > layout_.links ||
            type.lanes > layout_.dofs) {
            return Err(std::string("the articulation classes are not contiguous with ascending lanes in the extents"));
        }
        start += type.rows;
        lanes = type.lanes;
    }
    if (owners_.size() != layout_.rowCount()) {
        return Err(std::string("the articulation owners do not span the rows"));
    }
    usize held = 0;
    for (u32 row = 0; row < owners_.size(); ++row) {
        if (!owners_[row].valid()) {
            continue;
        }
        ++held;
        const auto found = rows_.find(owners_[row]);
        if (found == rows_.end() || found->second != row) {
            return Err("articulation row " + std::to_string(row) + " is not its owner's row");
        }
        const auto width = widths_.find(owners_[row]);
        if (width == widths_.end() || width->second > layout_.classes[classOf(row)].lanes) {
            return Err("articulation row " + std::to_string(row) + " is narrower than its articulation");
        }
    }
    if (held != rows_.size()) {
        return Err(std::string("the articulation row map holds a root no row is owned by"));
    }
    return Ok(unit);
}

} // namespace vernon::physics
