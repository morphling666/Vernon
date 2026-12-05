#include "physics_assets.h"

#include "physics/deformable_derivation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>

namespace vernon {
namespace physics {
namespace {

constexpr i64 physics_document_version = 1;
constexpr i64 physics_material_version = 2;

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

/// An array of exactly `Size` numbers; leaves `values` as they are when `json` has no `key`.
template <usize Size>
Result<Unit, std::string> takeNumbers(const nlohmann::json &json, const char *key, std::array<f64, Size> &values) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(unit);
    }
    if (!found->is_array() || found->size() != Size ||
        !std::all_of(found->begin(), found->end(), [](const nlohmann::json &x) { return x.is_number(); })) {
        return Err(std::string(key) + " must be an array of " + std::to_string(Size) + " numbers");
    }
    for (usize i = 0; i < Size; ++i) {
        values[i] = (*found)[i].get<f64>();
    }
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

bool positive(f64 value) { return std::isfinite(value) && value > 0.0; }

/// The object `json[key]` holding only `keys`, every one of `required` among them; none when `json` has no `key`.
Result<Option<const nlohmann::json *>, std::string> takeSection(const nlohmann::json &json, const char *key,
                                                                std::initializer_list<std::string_view> keys,
                                                                std::initializer_list<std::string_view> required) {
    const auto found = json.find(key);
    if (found == json.end()) {
        return Ok(Option<const nlohmann::json *>(none));
    }
    if (!found->is_object()) {
        return Err(std::string(key) + " must be an object");
    }
    for (const auto &[name, value] : found->items()) {
        if (std::find(keys.begin(), keys.end(), name) == keys.end()) {
            return Err("unknown " + std::string(key) + " key '" + name + "'");
        }
    }
    for (const std::string_view name : required) {
        if (!found->contains(name)) {
            return Err(std::string(key) + " needs its " + std::string(name));
        }
    }
    return Ok(Option<const nlohmann::json *>(&*found));
}

bool positive(f32 value) { return std::isfinite(value) && value > 0.0F; }

bool finiteMesh(const geometry::SurfaceMesh &mesh) {
    return std::all_of(mesh.positions().begin(), mesh.positions().end(),
                       [](const Eigen::Vector3f &position) { return position.allFinite(); });
}

Result<Unit, std::string> validateShape(const ColliderShape &shape) {
    const auto invalid = [](const char *why) { return Result<Unit, std::string>(Err(std::string(why))); };
    return std::visit(
        [&](const auto &value) -> Result<Unit, std::string> {
            using Shape = std::decay_t<decltype(value)>;
            bool extents = true;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                extents = positive(value.radius());
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                extents = value.size().allFinite() && (value.size().array() > 0.0F).all();
            } else if constexpr (std::is_same_v<Shape, geometry::Capsule3f>) {
                extents = positive(value.radius()) && std::isfinite(value.length()) && value.length() >= 0.0F;
            } else if constexpr (std::is_same_v<Shape, geometry::Cylinderf>) {
                extents = positive(value.radius()) && positive(value.length());
            } else if constexpr (std::is_same_v<Shape, geometry::ConvexHullf>) {
                if (!finiteMesh(value.mesh())) {
                    return invalid("a collider's convex hull must be finite");
                }
                if (auto valid = value.validate(); !valid) {
                    return Err("a collider's convex hull is not one: " + std::move(valid).unwrap_err());
                }
            } else if constexpr (std::is_same_v<Shape, geometry::PlaneSurface3f>) {
                if (!value.normal.allFinite() || std::abs(value.normal.norm() - 1.0F) > 1e-4F ||
                    !std::isfinite(value.distance)) {
                    return invalid("a collider's plane must have a finite unit normal and offset");
                }
            } else if constexpr (std::is_same_v<Shape, geometry::TriangleMeshf>) {
                if (value.triangleCount() == 0 || !finiteMesh(value.mesh())) {
                    return invalid("a collider's triangle mesh must have finite triangles");
                }
                if (auto valid = value.validate(); !valid) {
                    return valid;
                }
            } else if constexpr (std::is_same_v<Shape, geometry::SdfShape>) {
                if (!finiteMesh(value.mesh())) {
                    return invalid("a collider's signed distance shape must have a finite mesh");
                }
                if (auto valid = value.validate(); !valid) {
                    return Err("a collider's signed distance shape is not one: " + std::move(valid).unwrap_err());
                }
            } else {
                if (value.rows() < 2 || value.cols() < 2 || !value.heights().allFinite() ||
                    !value.cellSize().allFinite() || (value.cellSize().array() <= 0.0F).any()) {
                    return invalid("a collider's heightmap must have at least 2 by 2 finite heights over positive "
                                   "cells");
                }
            }
            if (!extents) {
                return invalid("a collider's shape must be finite with positive extents");
            }
            return Ok(unit);
        },
        shape);
}

/// The mass of `density` filling a closed polyhedron, from the signed tetrahedra its faces' fans span with the origin,
/// each of which holds the second moment `volume / 20 (a aᵀ + b bᵀ + c cᵀ + s sᵀ)`, s = a + b + c.
BodyInertia polyhedronInertia(const geometry::SurfaceMesh &mesh, f64 density) {
    f64 volume = 0.0;
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    for (const geometry::FaceIndex face : mesh.faces()) {
        std::vector<Eigen::Vector3d> loop;
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            loop.push_back(mesh.positions()[mesh.cornerPoint(corner).value].cast<f64>());
        }
        for (usize i = 1; i + 1 < loop.size(); ++i) {
            const Eigen::Vector3d &a = loop[0];
            const Eigen::Vector3d &b = loop[i];
            const Eigen::Vector3d &c = loop[i + 1];
            const f64 part = a.dot(b.cross(c)) / 6.0;
            const Eigen::Vector3d sum = a + b + c;
            volume += part;
            first += part * sum / 4.0;
            second += part / 20.0 * (a * a.transpose() + b * b.transpose() + c * c.transpose() + sum * sum.transpose());
        }
    }
    BodyInertia inertia;
    inertia.mass = density * volume;
    inertia.center = first / volume;
    const Eigen::Matrix3d about_origin = density * (second.trace() * Eigen::Matrix3d::Identity() - second);
    inertia.rotational = about_origin - inertia.mass * (inertia.center.squaredNorm() * Eigen::Matrix3d::Identity() -
                                                        inertia.center * inertia.center.transpose());
    return inertia;
}

/// A uniformly dense shape's mass, and its rotational inertia about its center, both in the shape's space; none for a
/// shape that bounds no volume.
Option<BodyInertia> shapeInertia(const ColliderShape &shape, f64 density) {
    return std::visit(
        [density](const auto &value) -> Option<BodyInertia> {
            using Shape = std::decay_t<decltype(value)>;
            BodyInertia inertia;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                const f64 radius = value.radius();
                inertia.mass = density * 4.0 / 3.0 * EIGEN_PI * radius * radius * radius;
                inertia.rotational = Eigen::Matrix3d::Identity() * 0.4 * inertia.mass * radius * radius;
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                const Eigen::Vector3d size = value.size().template cast<f64>();
                const Eigen::Vector3d squared = size.cwiseProduct(size);
                inertia.mass = density * size.prod();
                inertia.rotational =
                    (inertia.mass / 12.0 *
                     Eigen::Vector3d(squared.y() + squared.z(), squared.x() + squared.z(), squared.x() + squared.y()))
                        .asDiagonal();
            } else if constexpr (std::is_same_v<Shape, geometry::Capsule3f>) {
                // A cylinder along z capped by two hemispheres, each with its center of mass `3 radius / 8` beyond
                // its end of the axis.
                const f64 radius = value.radius();
                const f64 length = value.length();
                const f64 cylinder = density * EIGEN_PI * radius * radius * length;
                const f64 caps = density * 4.0 / 3.0 * EIGEN_PI * radius * radius * radius;
                const f64 axial = cylinder * radius * radius / 2.0 + caps * 0.4 * radius * radius;
                const f64 transverse =
                    cylinder * (length * length / 12.0 + radius * radius / 4.0) +
                    caps * (0.4 * radius * radius + length * length / 4.0 + 3.0 * length * radius / 8.0);
                inertia.mass = cylinder + caps;
                inertia.rotational = Eigen::Vector3d(transverse, transverse, axial).asDiagonal();
            } else if constexpr (std::is_same_v<Shape, geometry::Cylinderf>) {
                const f64 radius = value.radius();
                const f64 length = value.length();
                inertia.mass = density * EIGEN_PI * radius * radius * length;
                const f64 transverse = inertia.mass * (3.0 * radius * radius + length * length) / 12.0;
                inertia.rotational =
                    Eigen::Vector3d(transverse, transverse, inertia.mass * radius * radius / 2.0).asDiagonal();
            } else if constexpr (std::is_same_v<Shape, geometry::ConvexHullf> ||
                                 std::is_same_v<Shape, geometry::SdfShape>) {
                inertia = polyhedronInertia(value.mesh(), density);
            } else {
                return none;
            }
            return inertia;
        },
        shape);
}

/// Tags of `ColliderShape`, in its alternatives' order.
enum class ShapeTag : u8 { Sphere, Box, Capsule, Cylinder, ConvexHull, Plane, TriangleMesh, Heightmap, Sdf };
void putMesh(BinarySerializer &out, const geometry::SurfaceMesh &mesh) {
    putCount(out, mesh.positions().size());
    for (const Eigen::Vector3f &position : mesh.positions()) {
        out << position;
    }
    std::vector<u32> sizes;
    std::vector<u32> corners;
    for (const geometry::FaceIndex face : mesh.faces()) {
        u32 size = 0;
        for (const geometry::CornerIndex corner : mesh.faceCorners(face)) {
            corners.push_back(mesh.cornerPoint(corner).value);
            ++size;
        }
        sizes.push_back(size);
    }
    putCount(out, sizes.size());
    for (const u32 size : sizes) {
        out << size;
    }
    putCount(out, corners.size());
    for (const u32 corner : corners) {
        out << corner;
    }
}

/// The mesh `putMesh` wrote; an empty one when the bytes are no mesh, with `in` failed.
geometry::SurfaceMesh takeMesh(ArtifactDecoder &in) {
    std::vector<Eigen::Vector3f> positions;
    for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
        positions.push_back(in.take<Eigen::Vector3f>());
    }
    std::vector<u32> sizes;
    for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
        sizes.push_back(in.take<u32>());
    }
    std::vector<geometry::PointIndex> corners;
    for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
        corners.emplace_back(in.take<u32>());
    }
    if (in.failed()) {
        return {};
    }
    auto mesh = geometry::SurfaceMesh::fromPolygons(std::move(positions), sizes, corners);
    if (!mesh) {
        in.fail("a collider's mesh is not a surface: " + std::move(mesh).unwrap_err());
        return {};
    }
    return std::move(mesh).unwrap();
}

void putShape(BinarySerializer &out, const ColliderShape &shape) {
    out << static_cast<u8>(shape.index());
    std::visit(
        [&](const auto &value) {
            using Shape = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                out << value.radius();
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                out << Eigen::Vector3f(value.size());
            } else if constexpr (std::is_same_v<Shape, geometry::Capsule3f> ||
                                 std::is_same_v<Shape, geometry::Cylinderf>) {
                out << value.length() << value.radius();
            } else if constexpr (std::is_same_v<Shape, geometry::PlaneSurface3f>) {
                out << Eigen::Vector3f(value.normal) << value.distance;
            } else if constexpr (std::is_same_v<Shape, geometry::Heightmapf>) {
                putCount(out, static_cast<usize>(value.rows()));
                putCount(out, static_cast<usize>(value.cols()));
                out << Eigen::Vector2f(value.cellSize());
                putCount(out, static_cast<usize>(value.rows() * value.cols()));
                for (int row = 0; row < value.rows(); ++row) {
                    for (int col = 0; col < value.cols(); ++col) {
                        out << value.heights()(row, col);
                    }
                }
            } else if constexpr (std::is_same_v<Shape, geometry::SdfShape>) {
                putMesh(out, value.mesh());
                const geometry::SparseSdf &field = value.field();
                out << field.low() << field.h() << field.bricks().x() << field.bricks().y() << field.bricks().z()
                    << field.band() << value.spacing();
                putCount(out, field.coarse().size());
                for (const f64 distance : field.coarse()) {
                    out << distance;
                }
                putCount(out, field.index().size());
                for (const i32 row : field.index()) {
                    out << row;
                }
                putCount(out, field.samples().size());
                for (const f64 distance : field.samples()) {
                    out << distance;
                }
            } else {
                putMesh(out, value.mesh());
            }
        },
        shape);
}

ColliderShape takeShape(ArtifactDecoder &in) {
    const auto tag = static_cast<ShapeTag>(in.take<u8>());
    switch (tag) {
    case ShapeTag::Sphere:
        return geometry::Sphere3f(in.take<f32>());
    case ShapeTag::Box:
        return geometry::Box3f(in.take<Eigen::Vector3f>());
    case ShapeTag::Capsule: {
        const auto length = in.take<f32>();
        return geometry::Capsule3f(length, in.take<f32>());
    }
    case ShapeTag::Cylinder: {
        const auto length = in.take<f32>();
        return geometry::Cylinderf(length, in.take<f32>());
    }
    case ShapeTag::ConvexHull:
        return geometry::ConvexHullf(takeMesh(in));
    case ShapeTag::Plane: {
        geometry::PlaneSurface3f plane;
        plane.normal = in.take<Eigen::Vector3f>();
        plane.distance = in.take<f32>();
        return plane;
    }
    case ShapeTag::TriangleMesh:
        return geometry::TriangleMeshf(takeMesh(in));
    case ShapeTag::Heightmap: {
        const usize rows = in.count();
        const usize cols = in.count();
        const auto cell_size = in.take<Eigen::Vector2f>();
        const usize count = in.count();
        if (in.failed() || count != rows * cols) {
            in.fail("a collider's heightmap holds the wrong number of heights");
            break;
        }
        Eigen::MatrixXf heights(rows, cols);
        for (usize row = 0; row < rows; ++row) {
            for (usize col = 0; col < cols; ++col) {
                heights(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) = in.take<f32>();
            }
        }
        return geometry::Heightmapf(std::move(heights), cell_size);
    }
    case ShapeTag::Sdf: {
        geometry::SurfaceMesh mesh = takeMesh(in);
        const auto low = in.take<Eigen::Vector3d>();
        const auto h = in.take<f64>();
        Eigen::Vector3i bricks;
        for (int axis = 0; axis < 3; ++axis) {
            bricks(axis) = in.take<i32>();
        }
        const auto band = in.take<f64>();
        const auto spacing = in.take<f64>();
        std::vector<f64> coarse;
        for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
            coarse.push_back(in.take<f64>());
        }
        std::vector<i32> index;
        for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
            index.push_back(in.take<i32>());
        }
        std::vector<f64> samples;
        for (usize i = 0, count = in.count(); i < count && !in.failed(); ++i) {
            samples.push_back(in.take<f64>());
        }
        if (in.failed()) {
            break;
        }
        auto field = geometry::SparseSdf::fromParts(low, h, bricks, band, std::move(coarse), std::move(index),
                                                    std::move(samples));
        if (!field) {
            in.fail("a collider's signed distance field is not one: " + std::move(field).unwrap_err());
            break;
        }
        auto shape = geometry::SdfShape::fromParts(std::move(mesh), std::move(field).unwrap(), spacing);
        if (!shape) {
            in.fail("a collider's signed distance shape is not one: " + std::move(shape).unwrap_err());
            break;
        }
        return std::move(shape).unwrap();
    }
    default:
        in.fail("a collider's shape is of no known kind");
        break;
    }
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
    const ContactMaterial &material = contact;
    if (density && !positive(*density)) {
        return Err(std::string("a physics material's density must be finite and positive"));
    }
    if (elastic && (!positive(elastic->young) || !(elastic->poisson >= 0.0 && elastic->poisson < 0.5) ||
                    !nonNegative(elastic->damping))) {
        return Err(std::string("a physics material's Young's modulus must be finite and positive, its Poisson ratio "
                               "in [0, 0.5) and its damping finite and not negative"));
    }
    if (shell && (!positive(shell->thickness) || !nonNegative(shell->bending))) {
        return Err(std::string("a physics material's shell thickness must be finite and positive and its bending "
                               "finite and not negative"));
    }
    if (rod && (!positive(rod->radius) || !nonNegative(rod->bending))) {
        return Err(std::string("a physics material's rod radius must be finite and positive and its bending finite "
                               "and not negative"));
    }
    if (granular && !(granular->friction_angle > 0.0 && granular->friction_angle < 90.0)) {
        return Err(std::string("a physics material's granular friction angle must lie in (0, 90) degrees"));
    }
    if (!nonNegative(material.static_friction) || !nonNegative(material.dynamic_friction) ||
        !nonNegative(material.rolling_friction) || !nonNegative(material.torsional_friction)) {
        return Err(std::string("a physics material's frictions must be finite and not negative"));
    }
    if (!nonNegative(material.restitution) || material.restitution > 1.0) {
        return Err(std::string("a physics material's restitution must lie in [0, 1]"));
    }
    if (!nonNegative(material.contact_stiffness) || !nonNegative(material.contact_damping)) {
        return Err(std::string("a physics material's contact stiffness and damping must be finite and not negative"));
    }
    if (const auto &soft = material.soft_constraint) {
        const auto finite_value = [](f64 x) { return std::isfinite(x); };
        const bool finite = std::all_of(soft->solref.begin(), soft->solref.end(), finite_value) &&
                            std::all_of(soft->solimp.begin(), soft->solimp.end(), finite_value);
        if (!finite || !soft->validReference() || !soft->validImpedance()) {
            return Err(std::string("a physics material's soft constraint must have a solref and a solimp MuJoCo "
                                   "accepts"));
        }
        if (!positive(soft->impratio)) {
            return Err(std::string("a physics material's soft constraint must have a finite and positive impratio"));
        }
        if (material.contact_stiffness > 0.0) {
            return Err(std::string("a physics material is compliant by its contact stiffness or its soft "
                                   "constraint, not both"));
        }
    }
    if (!nonNegative(material.hydroelastic_modulus) || !nonNegative(material.hydroelastic_dissipation) ||
        !(material.hydroelastic_thickness > 0.0 && std::isfinite(material.hydroelastic_thickness))) {
        return Err(std::string("a physics material's hydroelastic modulus and dissipation must be finite and not "
                               "negative, and its thickness positive"));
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
    if (!nonNegative(inertia.mass) || !inertia.rotational.allFinite() || !inertia.center.allFinite()) {
        return Err(std::string("a body's inertia must be finite with a mass that is not negative"));
    }
    if (!inertia.rotational.isApprox(inertia.rotational.transpose())) {
        return Err(std::string("a body's rotational inertia is not symmetric"));
    }
    return Ok(unit);
}

Result<BodyInertia, std::string> fillInertia(const std::vector<FilledShape> &shapes) {
    std::vector<BodyInertia> placed;
    BodyInertia total;
    for (const auto &[shape, density] : shapes) {
        Option<BodyInertia> filled = shapeInertia(shape.shape, density);
        if (!filled) {
            return Err(std::string("a density cannot fill a plane, triangle mesh or heightmap"));
        }
        BodyInertia part = *filled;
        const Eigen::Matrix3d rotation = shape.pose.rotation().matrix();
        part.center = rotation * part.center + shape.pose.translation();
        part.rotational = rotation * part.rotational * rotation.transpose();
        total.mass += part.mass;
        total.center += part.mass * part.center;
        placed.push_back(std::move(part));
    }
    if (total.mass <= 0.0) {
        return Ok(BodyInertia{});
    }
    total.center /= total.mass;
    for (const BodyInertia &part : placed) {
        const Eigen::Vector3d offset = part.center - total.center;
        total.rotational += part.rotational + part.mass * (offset.squaredNorm() * Eigen::Matrix3d::Identity() -
                                                           offset * offset.transpose());
    }
    return Ok(std::move(total));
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
    out << body.inertia.mass << body.inertia.rotational << body.inertia.center;
    return Ok(unit);
}

void decode(ArtifactDecoder &in, BodyAsset &body) {
    body.inertia.mass = in.take<f64>();
    body.inertia.rotational = in.take<Eigen::Matrix3d>();
    body.inertia.center = in.take<Eigen::Vector3d>();
}

Result<std::pair<asset::AssetId, PhysicsMaterialAsset>, std::string> parsePhysicsMaterial(const nlohmann::json &json) {
    if (auto header = asset::checkDocument(
            json, "physics_material", physics_material_version,
            {"schema_version", "type", "id", "contact", "density", "elastic", "shell", "rod", "granular"});
        !header) {
        return Err(std::move(header).unwrap_err());
    }
    auto id = asset::parseAssetId(json, "id");
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    PhysicsMaterialAsset asset;
    const auto failed = [](Result<Unit, std::string> taken) -> Option<std::string> {
        return taken ? Option<std::string>(none) : Option<std::string>(std::move(taken).unwrap_err());
    };

    auto contact = takeSection(json, "contact",
                               {"static_friction", "dynamic_friction", "rolling_friction", "torsional_friction",
                                "restitution", "contact_stiffness", "contact_damping", "soft_constraint",
                                "hydroelastic_modulus", "hydroelastic_thickness", "hydroelastic_dissipation",
                                "friction_combine", "restitution_combine", "priority"},
                               {});
    if (!contact) {
        return Err(std::move(contact).unwrap_err());
    }
    if (const Option<const nlohmann::json *> &section = contact.unwrap()) {
        const nlohmann::json &values = **section;
        ContactMaterial &material = asset.contact;
        for (auto taken : {takeNumber(values, "static_friction", material.static_friction),
                           takeNumber(values, "dynamic_friction", material.dynamic_friction),
                           takeNumber(values, "rolling_friction", material.rolling_friction),
                           takeNumber(values, "torsional_friction", material.torsional_friction),
                           takeNumber(values, "restitution", material.restitution),
                           takeNumber(values, "contact_stiffness", material.contact_stiffness),
                           takeNumber(values, "contact_damping", material.contact_damping),
                           takeNumber(values, "hydroelastic_modulus", material.hydroelastic_modulus),
                           takeNumber(values, "hydroelastic_thickness", material.hydroelastic_thickness),
                           takeNumber(values, "hydroelastic_dissipation", material.hydroelastic_dissipation),
                           takeName(values, "friction_combine", combine_names, material.friction_combine),
                           takeName(values, "restitution_combine", combine_names, material.restitution_combine)}) {
            if (auto error = failed(std::move(taken))) {
                return Err(std::move(*error));
            }
        }
        if (const auto priority = values.find("priority"); priority != values.end()) {
            if (!priority->is_number_integer()) {
                return Err(std::string("priority must be an integer"));
            }
            material.priority = priority->get<int>();
        }
        auto soft = takeSection(values, "soft_constraint", {"solref", "solimp", "impratio"}, {"solref", "solimp"});
        if (!soft) {
            return Err(std::move(soft).unwrap_err());
        }
        if (const Option<const nlohmann::json *> &section = soft.unwrap()) {
            SoftConstraint constraint;
            for (auto taken : {takeNumbers(**section, "solref", constraint.solref),
                               takeNumbers(**section, "solimp", constraint.solimp),
                               takeNumber(**section, "impratio", constraint.impratio)}) {
                if (auto error = failed(std::move(taken))) {
                    return Err(std::move(*error));
                }
            }
            material.soft_constraint = constraint;
        }
    }
    if (json.contains("density")) {
        f64 density{};
        if (auto error = failed(takeNumber(json, "density", density))) {
            return Err(std::move(*error));
        }
        asset.density = density;
    }

    auto elastic = takeSection(json, "elastic", {"young", "poisson", "damping"}, {"young", "poisson"});
    auto shell = takeSection(json, "shell", {"thickness", "bending"}, {"thickness", "bending"});
    auto rod = takeSection(json, "rod", {"radius", "bending"}, {"radius", "bending"});
    auto granular = takeSection(json, "granular", {"friction_angle"}, {"friction_angle"});
    for (const auto *section : {&elastic, &shell, &rod, &granular}) {
        if (!*section) {
            return Err(section->unwrap_err());
        }
    }
    if (const Option<const nlohmann::json *> &section = elastic.unwrap()) {
        ElasticSection values;
        for (auto taken :
             {takeNumber(**section, "young", values.young), takeNumber(**section, "poisson", values.poisson),
              takeNumber(**section, "damping", values.damping)}) {
            if (auto error = failed(std::move(taken))) {
                return Err("elastic " + std::move(*error));
            }
        }
        asset.elastic = values;
    }
    if (const Option<const nlohmann::json *> &section = shell.unwrap()) {
        ShellSection values;
        for (auto taken :
             {takeNumber(**section, "thickness", values.thickness), takeNumber(**section, "bending", values.bending)}) {
            if (auto error = failed(std::move(taken))) {
                return Err("shell " + std::move(*error));
            }
        }
        asset.shell = values;
    }
    if (const Option<const nlohmann::json *> &section = rod.unwrap()) {
        RodSection values;
        for (auto taken :
             {takeNumber(**section, "radius", values.radius), takeNumber(**section, "bending", values.bending)}) {
            if (auto error = failed(std::move(taken))) {
                return Err("rod " + std::move(*error));
            }
        }
        asset.rod = values;
    }
    if (const Option<const nlohmann::json *> &section = granular.unwrap()) {
        GranularSection values;
        if (auto error = failed(takeNumber(**section, "friction_angle", values.friction_angle))) {
            return Err("granular " + std::move(*error));
        }
        asset.granular = values;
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

nlohmann::ordered_json physicsMaterialJson(const asset::AssetId &id, const PhysicsMaterialAsset &material) {
    const auto combine = [](ContactMaterial::CombineMode mode) {
        return std::string(std::find_if(combine_names.begin(), combine_names.end(), [&](const auto &named) {
                               return named.second == mode;
                           })->first);
    };
    const ContactMaterial &contact = material.contact;
    nlohmann::ordered_json json = {
        {"schema_version", physics_material_version}, {"type", "physics_material"}, {"id", id.string()}};
    json["contact"] = {{"static_friction", contact.static_friction},
                       {"dynamic_friction", contact.dynamic_friction},
                       {"rolling_friction", contact.rolling_friction},
                       {"torsional_friction", contact.torsional_friction},
                       {"restitution", contact.restitution},
                       {"contact_stiffness", contact.contact_stiffness},
                       {"contact_damping", contact.contact_damping},
                       {"hydroelastic_modulus", contact.hydroelastic_modulus},
                       {"hydroelastic_thickness", contact.hydroelastic_thickness},
                       {"hydroelastic_dissipation", contact.hydroelastic_dissipation},
                       {"friction_combine", combine(contact.friction_combine)},
                       {"restitution_combine", combine(contact.restitution_combine)},
                       {"priority", contact.priority}};
    if (contact.soft_constraint) {
        json["contact"]["soft_constraint"] = {{"solref", contact.soft_constraint->solref},
                                              {"solimp", contact.soft_constraint->solimp},
                                              {"impratio", contact.soft_constraint->impratio}};
    }
    if (material.density) {
        json["density"] = *material.density;
    }
    if (material.elastic) {
        json["elastic"] = {{"young", material.elastic->young},
                           {"poisson", material.elastic->poisson},
                           {"damping", material.elastic->damping}};
    }
    if (material.shell) {
        json["shell"] = {{"thickness", material.shell->thickness}, {"bending", material.shell->bending}};
    }
    if (material.rod) {
        json["rod"] = {{"radius", material.rod->radius}, {"bending", material.rod->bending}};
    }
    if (material.granular) {
        json["granular"] = {{"friction_angle", material.granular->friction_angle}};
    }
    return json;
}

Result<Unit, std::string> addPhysicsAssetProviders(asset::AssetServiceConfig &config) {
    config.addProvider<PhysicsMaterialProvider>();
    config.addProvider<MotorProvider>();
    config.addProvider<ColliderProvider>();
    config.addProvider<BodyProvider>();
    config.addProvider<ArtifactAssetProvider<DerivedDeformableAsset>>();
    return Ok(unit);
}

} // namespace physics
} // namespace vernon
