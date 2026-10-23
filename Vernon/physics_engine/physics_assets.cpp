#include "physics_assets.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>

namespace vernon {
namespace physics {
namespace {

constexpr i64 physics_document_version = 1;

constexpr std::array<std::pair<std::string_view, ContactMaterial::CombineMode>, 4> combine_names{{
    {"average", ContactMaterial::Average},
    {"min", ContactMaterial::Min},
    {"max", ContactMaterial::Max},
    {"multiply", ContactMaterial::Multiply},
}};

constexpr std::array<std::pair<std::string_view, MotorControl>, 3> control_names{{
    {"torque", MotorControl::Torque},
    {"position", MotorControl::Position},
    {"velocity", MotorControl::Velocity},
}};

/// Leaves `value` as it is when `json` has no `key`.
Result<Unit, std::string> takeNumber(const nlohmann::json &json, const char *key, f64 &value) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(unit);
    }
    if (!found->is_number()) {
        return Err(std::string(key) + " must be a number");
    }
    value = found->get<f64>();
    return Ok(unit);
}

template <typename Enum, usize Size>
Result<Unit, std::string> takeName(const nlohmann::json &json, const char *key,
                                   const std::array<std::pair<std::string_view, Enum>, Size> &names, Enum &value) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(unit);
    }
    if (found->is_string()) {
        for (const auto &[name, item] : names) {
            if (name == found->get_ref<const std::string &>()) {
                value = item;
                return Ok(unit);
            }
        }
    }
    std::string message = std::string(key) + " must be one of";
    for (const auto &[name, item] : names) {
        message += " '" + std::string(name) + "'";
    }
    return Err(std::move(message));
}

bool nonNegative(f64 value) { return std::isfinite(value) && value >= 0.0; }

Result<Unit, std::string> validateShape(const ColliderShape &shape) {
    const bool valid = std::visit(
        [](const auto &value) {
            using Shape = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                return std::isfinite(value.radius()) && value.radius() > 0.0F && value.center().allFinite();
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                return value.size().allFinite() && (value.size().array() > 0.0F).all() && value.center().allFinite() &&
                       value.orient().allFinite();
            } else {
                return std::isfinite(value.radius()) && value.radius() > 0.0F && value.startPoint().allFinite() &&
                       value.endPoint().allFinite();
            }
        },
        shape);
    if (!valid) {
        return Err(std::string("a collider's shape must be finite with positive extents"));
    }
    return Ok(unit);
}

/// A uniformly dense shape's mass, and its rotational inertia about its center, both in the shape's space.
BodyInertia shapeInertia(const ColliderShape &shape, f64 density) {
    return std::visit(
        [density](const auto &value) {
            using Shape = std::decay_t<decltype(value)>;
            BodyInertia inertia;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                const f64 radius = value.radius();
                inertia.mass = density * 4.0 / 3.0 * EIGEN_PI * radius * radius * radius;
                inertia.rotational = Eigen::Matrix3d::Identity() * 0.4 * inertia.mass * radius * radius;
                inertia.center = value.center().template cast<f64>();
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                const Eigen::Vector3d size = value.size().template cast<f64>();
                const Eigen::Vector3d squared = size.cwiseProduct(size);
                inertia.mass = density * size.prod();
                const Eigen::Vector3d moments =
                    inertia.mass / 12.0 *
                    Eigen::Vector3d(squared.y() + squared.z(), squared.x() + squared.z(), squared.x() + squared.y());
                const Eigen::Matrix3d axes = value.orient().template cast<f64>();
                inertia.rotational = axes * moments.asDiagonal() * axes.transpose();
                inertia.center = value.center().template cast<f64>();
            } else {
                // A cylinder between the end points capped by two hemispheres, each with its center of mass
                // `3 radius / 8` beyond its end point.
                const f64 radius = value.radius();
                const Eigen::Vector3d start = value.startPoint().template cast<f64>();
                const Eigen::Vector3d end = value.endPoint().template cast<f64>();
                const f64 length = (end - start).norm();
                const f64 cylinder = density * EIGEN_PI * radius * radius * length;
                const f64 caps = density * 4.0 / 3.0 * EIGEN_PI * radius * radius * radius;
                const f64 axial = cylinder * radius * radius / 2.0 + caps * 0.4 * radius * radius;
                const f64 transverse =
                    cylinder * (length * length / 12.0 + radius * radius / 4.0) +
                    caps * (0.4 * radius * radius + length * length / 4.0 + 3.0 * length * radius / 8.0);
                const Eigen::Vector3d axis =
                    length > 0.0 ? Eigen::Vector3d((end - start) / length) : Eigen::Vector3d::UnitZ();
                inertia.mass = cylinder + caps;
                inertia.rotational =
                    Eigen::Matrix3d::Identity() * transverse + (axial - transverse) * axis * axis.transpose();
                inertia.center = (start + end) / 2.0;
            }
            return inertia;
        },
        shape);
}

/// Tags of `ColliderShape`, in its alternatives' order.
enum class ShapeTag : u8 { Sphere, Box, Capsule };
/// Tags of `BodyAsset::mass`, in its alternatives' order.
enum class MassTag : u8 { Inertia, Density };

void putShape(BinarySerializer &out, const ColliderShape &shape) {
    out << static_cast<u8>(shape.index());
    std::visit(
        [&](const auto &value) {
            using Shape = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                out << value.radius() << Eigen::Vector3f(value.center());
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                out << Eigen::Vector3f(value.size()) << Eigen::Vector3f(value.center())
                    << Eigen::Matrix3f(value.orient());
            } else {
                out << value.radius() << Eigen::Vector3f(value.startPoint()) << Eigen::Vector3f(value.endPoint());
            }
        },
        shape);
}

ColliderShape takeShape(ArtifactDecoder &in) {
    const auto tag = static_cast<ShapeTag>(in.take<u8>());
    if (tag == ShapeTag::Sphere) {
        const auto radius = in.take<f32>();
        return geometry::Sphere3f(radius, in.take<Eigen::Vector3f>());
    }
    if (tag == ShapeTag::Box) {
        const auto size = in.take<Eigen::Vector3f>();
        const auto center = in.take<Eigen::Vector3f>();
        return geometry::Box3f(size, center, in.take<Eigen::Matrix3f>());
    }
    if (tag == ShapeTag::Capsule) {
        const auto radius = in.take<f32>();
        const auto start = in.take<Eigen::Vector3f>();
        return geometry::Capsule3f(start, in.take<Eigen::Vector3f>(), radius);
    }
    in.fail("a collider's shape is of no known kind");
    return geometry::Sphere3f(1.0F);
}

kinematics::JointPose takePose(ArtifactDecoder &in) {
    const auto rotation = in.take<Eigen::Matrix3d>();
    const auto translation = in.take<Eigen::Vector3d>();
    if (in.failed()) {
        return {};
    }
    if (auto turned = utils::Rotation<f64, 3>::from(rotation)) {
        if (auto pose = kinematics::JointPose::from(std::move(turned).unwrap(), translation)) {
            return std::move(pose).unwrap();
        }
    }
    in.fail("a collider's pose is not rigid");
    return {};
}

} // namespace

Result<Unit, std::string> PhysicsMaterialAsset::validate() const {
    if (!nonNegative(material.static_friction) || !nonNegative(material.dynamic_friction) ||
        !nonNegative(material.rolling_friction)) {
        return Err(std::string("a physics material's frictions must be finite and not negative"));
    }
    if (!nonNegative(material.restitution) || material.restitution > 1.0) {
        return Err(std::string("a physics material's restitution must lie in [0, 1]"));
    }
    if (!nonNegative(material.contact_stiffness) || !nonNegative(material.contact_damping)) {
        return Err(std::string("a physics material's contact stiffness and damping must be finite and not negative"));
    }
    return Ok(unit);
}

Result<Unit, std::string> ColliderAsset::validate() const {
    if (shapes.empty()) {
        return Err(std::string("a collider has no shape"));
    }
    for (const Shape &shape : shapes) {
        if (auto valid = validateShape(shape.shape); !valid) {
            return valid;
        }
        if (shape.material) {
            if (auto valid = shape.material->validate(); !valid) {
                return valid;
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> BodyAsset::validate() const {
    if (const auto *density = std::get_if<Density>(&mass)) {
        if (!std::isfinite(density->value) || density->value <= 0.0) {
            return Err(std::string("a body's density must be finite and positive"));
        }
        return Ok(unit);
    }
    const auto &inertia = std::get<BodyInertia>(mass);
    if (!nonNegative(inertia.mass) || !inertia.rotational.allFinite() || !inertia.center.allFinite()) {
        return Err(std::string("a body's inertia must be finite with a mass that is not negative"));
    }
    if (!inertia.rotational.isApprox(inertia.rotational.transpose())) {
        return Err(std::string("a body's rotational inertia is not symmetric"));
    }
    return Ok(unit);
}

BodyInertia fillInertia(f64 density, const std::vector<ColliderAsset::Shape> &shapes) {
    std::vector<BodyInertia> placed;
    BodyInertia total;
    for (const ColliderAsset::Shape &shape : shapes) {
        BodyInertia part = shapeInertia(shape.shape, density);
        const Eigen::Matrix3d rotation = shape.pose.rotation().matrix();
        part.center = rotation * part.center + shape.pose.translation();
        part.rotational = rotation * part.rotational * rotation.transpose();
        total.mass += part.mass;
        total.center += part.mass * part.center;
        placed.push_back(std::move(part));
    }
    if (total.mass <= 0.0) {
        return BodyInertia{};
    }
    total.center /= total.mass;
    for (const BodyInertia &part : placed) {
        const Eigen::Vector3d offset = part.center - total.center;
        total.rotational += part.rotational + part.mass * (offset.squaredNorm() * Eigen::Matrix3d::Identity() -
                                                           offset * offset.transpose());
    }
    return total;
}

Result<Unit, std::string> encode(BinarySerializer &out, const ColliderAsset &collider) {
    putCount(out, collider.shapes.size());
    for (const ColliderAsset::Shape &shape : collider.shapes) {
        putShape(out, shape.shape);
        out << Eigen::Matrix3d(shape.pose.rotation().matrix()) << Eigen::Vector3d(shape.pose.translation());
        putId(out, shape.material);
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, ColliderAsset &collider) {
    for (usize index = 0, shapes = in.count(); index < shapes && !in.failed(); ++index) {
        ColliderShape shape = takeShape(in);
        kinematics::JointPose pose = takePose(in);
        Option<asset::AssetId> material = in.optionalId();
        collider.shapes.push_back({std::move(shape), std::move(pose), std::move(material)});
    }
}

Result<Unit, std::string> encode(BinarySerializer &out, const BodyAsset &body) {
    out << static_cast<u8>(body.mass.index());
    if (const auto *density = std::get_if<BodyAsset::Density>(&body.mass)) {
        out << density->value;
    } else {
        const auto &inertia = std::get<BodyInertia>(body.mass);
        out << inertia.mass << inertia.rotational << inertia.center;
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, BodyAsset &body) {
    const auto tag = static_cast<MassTag>(in.take<u8>());
    if (tag == MassTag::Density) {
        body.mass = BodyAsset::Density{in.take<f64>()};
        return;
    }
    if (tag != MassTag::Inertia) {
        in.fail("a body's mass is of no known kind");
        return;
    }
    BodyInertia inertia;
    inertia.mass = in.take<f64>();
    inertia.rotational = in.take<Eigen::Matrix3d>();
    inertia.center = in.take<Eigen::Vector3d>();
    body.mass = inertia;
}

Result<std::pair<asset::AssetId, PhysicsMaterialAsset>, std::string> parsePhysicsMaterial(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(json, "physics_material", physics_document_version,
                                           {"schema_version", "type", "id", "static_friction", "dynamic_friction",
                                            "rolling_friction", "restitution", "contact_stiffness", "contact_damping",
                                            "friction_combine", "restitution_combine"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    PhysicsMaterialAsset asset;
    ContactMaterial &material = asset.material;
    for (auto taken : {takeNumber(json, "static_friction", material.static_friction),
                       takeNumber(json, "dynamic_friction", material.dynamic_friction),
                       takeNumber(json, "rolling_friction", material.rolling_friction),
                       takeNumber(json, "restitution", material.restitution),
                       takeNumber(json, "contact_stiffness", material.contact_stiffness),
                       takeNumber(json, "contact_damping", material.contact_damping),
                       takeName(json, "friction_combine", combine_names, material.friction_combine),
                       takeName(json, "restitution_combine", combine_names, material.restitution_combine)}) {
        if (!taken) {
            return Err(std::move(taken).unwrap_err());
        }
    }
    if (auto valid = asset.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::make_pair(std::move(id).unwrap(), std::move(asset)));
}

Result<std::pair<asset::AssetId, MotorAsset>, std::string> parseMotor(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(
            json, "motor", physics_document_version,
            {"schema_version", "type", "id", "control", "kp", "kv", "effort_limit", "dc", "rotor_inertia"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    if (json.find("control") == json.end()) {
        return Err(std::string("a motor needs its control"));
    }
    MotorAsset motor;
    for (auto taken : {takeName(json, "control", control_names, motor.control), takeNumber(json, "kp", motor.kp),
                       takeNumber(json, "kv", motor.kv), takeNumber(json, "effort_limit", motor.effort_limit),
                       takeNumber(json, "rotor_inertia", motor.rotor_inertia)}) {
        if (!taken) {
            return Err(std::move(taken).unwrap_err());
        }
    }
    if (const auto dc = json.find("dc"); dc != json.end()) {
        if (!dc->is_object() || dc->size() != 2 || !dc->contains("saturation_effort") ||
            !dc->contains("velocity_limit")) {
            return Err(std::string("dc must hold exactly saturation_effort and velocity_limit"));
        }
        DcSaturation saturation;
        for (auto taken : {takeNumber(*dc, "saturation_effort", saturation.saturation_effort),
                           takeNumber(*dc, "velocity_limit", saturation.velocity_limit)}) {
            if (!taken) {
                return Err("dc: " + taken.unwrap_err());
            }
        }
        motor.dc = saturation;
    }
    if (auto valid = motor.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::make_pair(std::move(id).unwrap(), std::move(motor)));
}

nlohmann::ordered_json motorJson(const asset::AssetId &id, const MotorAsset &motor) {
    const auto control = std::find_if(control_names.begin(), control_names.end(),
                                      [&](const auto &named) { return named.second == motor.control; });
    nlohmann::ordered_json json = {{"schema_version", physics_document_version}, {"type", "motor"}, {"id", id.string()},
                                   {"control", std::string(control->first)},     {"kp", motor.kp},  {"kv", motor.kv}};
    if (std::isfinite(motor.effort_limit)) {
        json["effort_limit"] = motor.effort_limit;
    }
    if (motor.dc) {
        json["dc"] = {{"saturation_effort", motor.dc->saturation_effort}, {"velocity_limit", motor.dc->velocity_limit}};
    }
    json["rotor_inertia"] = motor.rotor_inertia;
    return json;
}

Result<Unit, std::string> addPhysicsAssetProviders(asset::AssetServiceConfig &config) {
    config.addProvider<PhysicsMaterialProvider>();
    config.addProvider<MotorProvider>();
    config.addProvider<ColliderProvider>();
    config.addProvider<BodyProvider>();
    return Ok(unit);
}

} // namespace physics
} // namespace vernon
