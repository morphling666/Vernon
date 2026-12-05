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

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return m;
}

/// `A^-1` at the row's reference configuration (every coordinate 0, every rotation the identity) with the armature on
/// A, and per link MuJoCo's `body_invweight0`s into `row.weights`, as reference.py `reference_weights` computes them:
/// spatial vectors (angular, linear) along world axes about each link's tree root.
Result<Eigen::MatrixXd, std::string> weigh(TreeRow &row) {
    const usize links = row.linkCount();
    const auto joint = [&](usize link, usize field) { return row.joints[(link * tree::joint_fields) + field]; };
    std::vector<Eigen::Matrix3d> rotations(links);
    std::vector<Eigen::Vector3d> positions(links);
    Eigen::MatrixXd columns = Eigen::MatrixXd::Zero(6, row.dofs);
    for (usize k = 0; k < links; ++k) {
        const i32 parent = joint(k, 0);
        const f64 *frame = row.frames.data() + (k * tree::frame_fields);
        const Eigen::Matrix3d parent_rotation =
            parent >= 0 ? rotations[static_cast<usize>(parent)] : Eigen::Matrix3d::Identity();
        const Eigen::Vector3d parent_position =
            parent >= 0 ? positions[static_cast<usize>(parent)] : Eigen::Vector3d::Zero();
        rotations[k] = parent_rotation * quaternionAt(frame + 6).normalized().toRotationMatrix();
        positions[k] = parent_position + (parent_rotation * Eigen::Vector3d(frame[3], frame[4], frame[5]));
        const Eigen::Vector3d arm = positions[k] - positions[static_cast<usize>(joint(k, 4))];
        const Eigen::Vector3d axis = rotations[k] * Eigen::Vector3d(frame[0], frame[1], frame[2]);
        const i32 dof = joint(k, 2);
        switch (joint(k, 1)) {
        case tree::revolute:
            columns.col(dof) << axis, arm.cross(axis);
            break;
        case tree::prismatic:
            columns.col(dof) << Eigen::Vector3d::Zero(), axis;
            break;
        case tree::ball:
        case tree::free:
            for (i32 j = 0; j < 3; ++j) {
                const Eigen::Vector3d turn = rotations[k].col(j);
                columns.col(dof + j) << turn, arm.cross(turn);
                if (joint(k, 1) == tree::free) {
                    columns.col(dof + 3 + j) << Eigen::Vector3d::Zero(), Eigen::Vector3d::Unit(j);
                }
            }
            break;
        default:
            break;
        }
    }
    const auto center = [&](usize k) {
        const f64 *inertia = row.inertia.data() + (k * tree::inertia_fields);
        return Eigen::Vector3d(positions[k] + (rotations[k] * Eigen::Vector3d(inertia[1], inertia[2], inertia[3])));
    };
    std::vector<Eigen::Matrix<f64, 6, 6>> composite(links);
    for (usize k = 0; k < links; ++k) {
        const f64 *inertia = row.inertia.data() + (k * tree::inertia_fields);
        const f64 mass = inertia[0];
        Eigen::Matrix3d local;
        local << inertia[4], inertia[7], inertia[8], inertia[7], inertia[5], inertia[9], inertia[8], inertia[9],
            inertia[6];
        const Eigen::Vector3d c = center(k) - positions[static_cast<usize>(joint(k, 4))];
        Eigen::Matrix<f64, 6, 6> spatial;
        spatial.topLeftCorner<3, 3>() = (rotations[k] * local * rotations[k].transpose()) +
                                        (mass * ((c.dot(c) * Eigen::Matrix3d::Identity()) - (c * c.transpose())));
        spatial.topRightCorner<3, 3>() = mass * skew(c);
        spatial.bottomLeftCorner<3, 3>() = -mass * skew(c);
        spatial.bottomRightCorner<3, 3>() = mass * Eigen::Matrix3d::Identity();
        composite[k] = spatial;
    }
    for (usize k = links; k-- > 0;) {
        if (const i32 parent = joint(k, 0); parent >= 0) {
            composite[static_cast<usize>(parent)] += composite[k];
        }
    }
    const auto ancestorDofs = [&](usize link, const auto &visit) {
        for (i32 at = static_cast<i32>(link); at >= 0; at = joint(static_cast<usize>(at), 0)) {
            const i32 start = joint(static_cast<usize>(at), 2);
            for (i32 e = start; e < start + dofWidth(joint(static_cast<usize>(at), 1)); ++e) {
                visit(e);
            }
        }
    };
    Eigen::MatrixXd mass = Eigen::MatrixXd::Zero(row.dofs, row.dofs);
    for (u32 d = 0; d < row.dofs; ++d) {
        const auto link = static_cast<usize>(row.dof_links[d]);
        const Eigen::Matrix<f64, 6, 1> force = composite[link] * columns.col(d);
        ancestorDofs(link, [&](i32 e) { mass(d, e) = mass(e, d) = columns.col(e).dot(force); });
        mass(d, d) += row.dof_parameters[(d * tree::dof_fields) + tree::dof_armature];
    }
    const Eigen::LLT<Eigen::MatrixXd> factor(mass);
    if (row.dofs > 0 && factor.info() != Eigen::Success) {
        return Err(std::string("its mass matrix is singular at the reference configuration"));
    }
    const Eigen::MatrixXd inverse =
        row.dofs > 0 ? Eigen::MatrixXd(factor.solve(Eigen::MatrixXd::Identity(row.dofs, row.dofs))) : mass;
    row.weights.assign(links * tree::weight_fields, 0.0);
    for (usize k = 0; k < links; ++k) {
        const Eigen::Vector3d arm = center(k) - positions[static_cast<usize>(joint(k, 4))];
        Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, row.dofs);
        ancestorDofs(k, [&](i32 e) {
            const Eigen::Vector3d spin = columns.col(e).head<3>();
            jacobian.col(e) << spin, columns.col(e).tail<3>() + spin.cross(arm);
        });
        const Eigen::VectorXd weighed = (jacobian * inverse * jacobian.transpose()).diagonal();
        row.weights[(k * tree::weight_fields) + 0] = weighed.tail<3>().mean();
        row.weights[(k * tree::weight_fields) + 1] = weighed.head<3>().mean();
    }
    return Ok(inverse);
}

std::array<f64, tree::soft_fields> softFields(const Option<SoftConstraint> &softness) {
    std::array<f64, tree::soft_fields> fields{};
    if (softness) {
        std::copy(softness->solref.begin(), softness->solref.end(), fields.begin());
        std::copy(softness->solimp.begin(), softness->solimp.end(), fields.begin() + 2);
    }
    return fields;
}

Result<Unit, std::string> checkSoftness(const Option<SoftConstraint> &softness, const std::string &described) {
    if (softness && (!softness->validReference() || !softness->validImpedance())) {
        return Err(described + " has a solref or solimp outside MuJoCo's ranges");
    }
    return Ok(unit);
}

/// The row's loops, tendons and couplings from `constraints`, its links and joints by name; `index` maps a bone to its
/// link in the row, `base` the root's pose in the world.
Result<Unit, std::string> packConstraints(TreeRow &row, const kinematics::KinematicGraph &graph,
                                          const std::vector<int> &index, const JointPose &base,
                                          const ArticulationConstraints &constraints) {
    const auto link = [&](const std::string &name) -> Option<i32> {
        for (int bone = 1; bone < graph.boneCount(); ++bone) {
            if (graph.boneName(bone) == name && index[bone] >= 0) {
                return index[bone];
            }
        }
        return none;
    };
    // A one-dof joint's dof in the row.
    const auto dof = [&](const std::string &name) -> Option<i32> {
        for (int bone = 1; bone < graph.boneCount(); ++bone) {
            if (graph.jointName(bone) == name && index[bone] >= 0) {
                const TreeRow::Link &found = row.links[static_cast<usize>(index[bone])];
                if (found.type == tree::revolute || found.type == tree::prismatic) {
                    return found.dof;
                }
            }
        }
        return none;
    };
    const auto put = [](const JointPose &pose, std::vector<f64> &out) {
        const Eigen::Quaterniond turn(pose.linear());
        const Eigen::Vector3d &at = pose.translation();
        out.insert(out.end(), {at.x(), at.y(), at.z(), turn.w(), turn.x(), turn.y(), turn.z()});
    };
    for (const LoopConstraint &loop : constraints.loops) {
        const std::string described = "the loop from link " + loop.link_a;
        const Option<i32> a = link(loop.link_a);
        const Option<i32> b = loop.link_b ? link(*loop.link_b) : Option<i32>(-1);
        if (!a || !b || *a == *b) {
            return Err(described + " names a link the articulation does not have, or holds a link to itself");
        }
        if (auto checked = checkSoftness(loop.softness, described); !checked) {
            return checked;
        }
        row.loops.insert(row.loops.end(), {static_cast<i32>(loop.kind), *a, *b});
        put(loop.frame_a, row.loop_frames);
        put(loop.link_b ? loop.frame_b : base * loop.frame_b, row.loop_frames);
        const auto soft = softFields(loop.softness);
        row.loop_frames.insert(row.loop_frames.end(), soft.begin(), soft.end());
    }
    std::vector<std::string> tendon_names;
    for (const FixedTendon &tendon : constraints.tendons) {
        const std::string described = "tendon " + tendon.name;
        std::vector<f64> coefficients(row.dofs, 0.0);
        for (const auto &[joint, coefficient] : tendon.joints) {
            const Option<i32> at = dof(joint);
            if (!at || !std::isfinite(coefficient)) {
                return Err(described + " runs along " + joint +
                           ", no one-dof joint of the articulation, or by an "
                           "undefined coefficient");
            }
            coefficients[static_cast<usize>(*at)] += coefficient;
        }
        if (!(tendon.stiffness >= 0.0) || !(tendon.damping >= 0.0) || !(tendon.frictionloss >= 0.0) ||
            !tendon.spring.finiteAndOrdered() || (tendon.range && !tendon.range->finiteAndOrdered())) {
            return Err(described + " has a negative stiffness, damping or friction, or a spring band or range that is "
                                   "not ordered");
        }
        if (auto checked = checkSoftness(tendon.softness, described); !checked) {
            return checked;
        }
        std::array<f64, tree::tendon_fields> fields{};
        fields[tree::tendon_stiffness] = tendon.stiffness;
        fields[tree::tendon_spring_low] = tendon.spring.lower;
        fields[tree::tendon_spring_high] = tendon.spring.upper;
        fields[tree::tendon_damping] = tendon.damping;
        fields[tree::tendon_frictionloss] = tendon.frictionloss;
        if (tendon.range) {
            fields[tree::tendon_limited] = 1.0;
            fields[tree::tendon_lower] = tendon.range->lower;
            fields[tree::tendon_upper] = tendon.range->upper;
        }
        const auto soft = softFields(tendon.softness);
        std::copy(soft.begin(), soft.end(), fields.begin() + tree::tendon_soft);
        row.tendons.insert(row.tendons.end(), coefficients.begin(), coefficients.end());
        row.tendon_fields.insert(row.tendon_fields.end(), fields.begin(), fields.end());
        tendon_names.push_back(tendon.name);
    }
    for (const Coupling &coupling : constraints.couplings) {
        const std::string described = "the coupling of " + coupling.first;
        std::vector<f64> sides(2 * static_cast<usize>(row.dofs), 0.0);
        const auto side = [&](const std::string &name, usize at) -> bool {
            if (coupling.kind == Coupling::Kind::Joint) {
                const Option<i32> found = dof(name);
                if (found) {
                    sides[(at * row.dofs) + static_cast<usize>(*found)] = 1.0;
                }
                return found.has_value();
            }
            const auto found = std::find(tendon_names.begin(), tendon_names.end(), name);
            if (found == tendon_names.end()) {
                return false;
            }
            const auto t = static_cast<usize>(found - tendon_names.begin());
            std::copy_n(row.tendons.begin() + static_cast<std::ptrdiff_t>(t * row.dofs), row.dofs,
                        sides.begin() + static_cast<std::ptrdiff_t>(at * row.dofs));
            return true;
        };
        if (!side(coupling.first, 0) || (coupling.second && !side(*coupling.second, 1))) {
            return Err(described + " names a one-dof joint or tendon the articulation does not have");
        }
        if (!std::all_of(coupling.polynomial.begin(), coupling.polynomial.end(),
                         [](f64 value) { return std::isfinite(value); })) {
            return Err(described + " has an undefined polynomial");
        }
        if (auto checked = checkSoftness(coupling.softness, described); !checked) {
            return checked;
        }
        std::array<f64, tree::coupling_fields> fields{};
        std::copy(coupling.polynomial.begin(), coupling.polynomial.end(), fields.begin());
        if (!coupling.second) {
            std::fill(fields.begin() + 1, fields.begin() + 5, 0.0);
        }
        const auto soft = softFields(coupling.softness);
        std::copy(soft.begin(), soft.end(), fields.begin() + tree::coupling_soft);
        row.couplings.insert(row.couplings.end(), sides.begin(), sides.end());
        row.coupling_fields.insert(row.coupling_fields.end(), fields.begin(), fields.end());
    }
    return Ok(unit);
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
                                          const JointPose &base, const ArticulationConstraints *constraints) {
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
    if (constraints != nullptr) {
        if (auto packed = packConstraints(row, graph, index, base, *constraints); !packed) {
            return Err(std::move(packed).unwrap_err());
        }
    }
    auto inverse = weigh(row);
    if (!inverse) {
        return Err(std::move(inverse).unwrap_err());
    }
    const Eigen::MatrixXd &weights = inverse.unwrap();
    const auto weight = [&](const f64 *coefficients) {
        const Eigen::Map<const Eigen::VectorXd> c(coefficients, row.dofs);
        return c.dot(weights * c);
    };
    for (u32 t = 0; t < row.tendonCount(); ++t) {
        row.tendon_fields[(t * tree::tendon_fields) + tree::tendon_weight] =
            weight(row.tendons.data() + (static_cast<usize>(t) * row.dofs));
    }
    for (u32 c = 0; c < row.couplingCount(); ++c) {
        const f64 *sides = row.couplings.data() + (2 * static_cast<usize>(c) * row.dofs);
        row.coupling_fields[(c * tree::coupling_fields) + tree::coupling_weight] =
            weight(sides) + weight(sides + row.dofs);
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
