#include "physics/physics_system.h"

#include "physics/physics_traits.h"
#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <numeric>
#include <tuple>
#include <utility>
#include <variant>

namespace vernon::physics {
namespace {

/// The step's constants (world_step.py `layout`), which `checkLayout` holds each world file to.
namespace kind {
constexpr i32 sphere = 0;
constexpr i32 capsule = 1;
constexpr i32 box = 2;
constexpr i32 cylinder = 3;
constexpr i32 plane = 4;
constexpr i32 mesh = 5;
constexpr i32 triangle = 6;
constexpr i32 hull = 7;
constexpr i32 sdf = 8;
} // namespace kind
constexpr i32 static_body = -1;
constexpr i32 particle_link = -2;
constexpr i32 link_group = 1 << 30;
constexpr u32 body_lanes = 64;
constexpr usize face_corners = 8;
constexpr f64 plane_reach = 1e30;
/// Pairs closing faster than this meet within a step unseen, and the next step pushes them apart as from a collision.
constexpr f64 margin_speed = 10.0;
constexpr usize material_fields = 10;
constexpr usize settings_count = 10;
constexpr usize set_step = 0;
constexpr usize set_frame_step = 6;
constexpr usize set_sleep_time = 7;
constexpr usize set_sleep_speed = 8;
constexpr usize set_sleep_spin = 9;
constexpr usize stats_count = 8;
constexpr usize hull_range_width = 4;
constexpr usize sdf_frame_width = 5;
constexpr usize sdf_range_width = 8;
constexpr usize box_width = 6;

Result<Unit, std::string> checkLayout(const nlohmann::json &layout) {
    const std::pair<const char *, f64> constants[] = {
        {"/body_lanes", body_lanes},
        {"/static", static_body},
        {"/particle", particle_link},
        {"/link_group", link_group},
        {"/face", face_corners},
        {"/plane_reach", plane_reach},
        {"/shape_kinds/sphere", kind::sphere},
        {"/shape_kinds/capsule", kind::capsule},
        {"/shape_kinds/box", kind::box},
        {"/shape_kinds/cylinder", kind::cylinder},
        {"/shape_kinds/plane", kind::plane},
        {"/shape_kinds/mesh", kind::mesh},
        {"/shape_kinds/triangle", kind::triangle},
        {"/shape_kinds/hull", kind::hull},
        {"/shape_kinds/sdf", kind::sdf},
        {"/sdf/brick", geometry::SparseSdf::brick},
        {"/sdf/point_chunk", geometry::SdfShape::point_chunk},
        {"/sdf/frame_width", sdf_frame_width},
        {"/sdf/range_width", sdf_range_width},
        {"/material_fields/friction", 0},
        {"/material_fields/torsional", 1},
        {"/material_fields/rolling", 2},
        {"/material_fields/restitution", 3},
        {"/material_fields/stiffness", 4},
        {"/material_fields/dissipation", 5},
        {"/material_fields/friction_combine", 6},
        {"/material_fields/restitution_combine", 7},
        {"/material_fields/pressure_slope", 8},
        {"/material_fields/hydro_dissipation", 9},
        {"/material_fields/count", material_fields},
        {"/settings/step", set_step},
        {"/settings/frame_step", set_frame_step},
        {"/settings/sleep_time", set_sleep_time},
        {"/settings/sleep_speed", set_sleep_speed},
        {"/settings/sleep_spin", set_sleep_spin},
        {"/settings/count", settings_count},
        {"/stats/count", stats_count},
        {"/bounce_speed", bounce_speed},
        {"/margin_speed", margin_speed},
        {"/articulations/size_fields/links", tree::size_links},
        {"/articulations/size_fields/dofs", tree::size_dofs},
        {"/articulations/size_fields/configs", tree::size_configs},
        {"/articulations/size_fields/loops", tree::size_loops},
        {"/articulations/size_fields/contacts", tree::size_contacts},
        {"/articulations/size_fields/count", tree::size_fields},
        {"/articulations/joint_types/fixed", tree::fixed},
        {"/articulations/joint_types/revolute", tree::revolute},
        {"/articulations/joint_types/prismatic", tree::prismatic},
        {"/articulations/joint_types/ball", tree::ball},
        {"/articulations/joint_types/free", tree::free},
        {"/articulations/motor_controls/torque", tree::torque},
        {"/articulations/motor_controls/position", tree::position},
        {"/articulations/motor_controls/velocity", tree::velocity},
        {"/articulations/dof_fields/armature", tree::dof_armature},
        {"/articulations/dof_fields/damping", tree::dof_damping},
        {"/articulations/dof_fields/frictionloss", tree::dof_frictionloss},
        {"/articulations/dof_fields/stiffness", tree::dof_stiffness},
        {"/articulations/dof_fields/springref", tree::dof_springref},
        {"/articulations/dof_fields/lower", tree::dof_lower},
        {"/articulations/dof_fields/upper", tree::dof_upper},
        {"/articulations/dof_fields/limited", tree::dof_limited},
        {"/articulations/dof_fields/count", tree::dof_fields},
        {"/articulations/actuator_fields/control", tree::act_control},
        {"/articulations/actuator_fields/gear", tree::act_gear},
        {"/articulations/actuator_fields/kp", tree::act_kp},
        {"/articulations/actuator_fields/kv", tree::act_kv},
        {"/articulations/actuator_fields/effort", tree::act_effort},
        {"/articulations/actuator_fields/saturation", tree::act_saturation},
        {"/articulations/actuator_fields/velocity_limit", tree::act_velocity_limit},
        {"/articulations/actuator_fields/low", tree::act_low},
        {"/articulations/actuator_fields/high", tree::act_high},
        {"/articulations/actuator_fields/flags", tree::act_flags},
        {"/articulations/actuator_fields/count", tree::act_fields},
        {"/articulations/actuator_flags/has_range", tree::act_has_range},
        {"/articulations/actuator_flags/has_dc", tree::act_has_dc},
    };
    for (const auto &[at, value] : constants) {
        const nlohmann::json::json_pointer pointer(at);
        if (!layout.contains(pointer) || !layout.at(pointer).is_number() || layout.at(pointer).get<f64>() != value) {
            return Err(std::string("its layout's ") + at + " is not the System's " + std::to_string(value));
        }
    }
    return Ok(unit);
}

Result<TreeLayout, std::string> treeLayout(const nlohmann::json &layout) {
    const nlohmann::json::json_pointer classes("/articulations/classes");
    const nlohmann::json::json_pointer sizes("/articulations/sizes");
    if (!layout.contains(classes) || !layout.at(classes).is_array() || !layout.contains(sizes)) {
        return Err(std::string("its layout has no articulation classes and sizes"));
    }
    TreeLayout trees;
    for (const nlohmann::json &entry : layout.at(classes)) {
        trees.classes.push_back(TreeClass{entry.value("lanes", 0U), entry.value("rows", 0U), entry.value("start", 0U)});
    }
    const nlohmann::json &extents = layout.at(sizes);
    trees.links = extents.value("links", 0U);
    trees.dofs = extents.value("dofs", 0U);
    trees.configs = extents.value("configs", 0U);
    trees.loops = extents.value("loops", 0U);
    if (auto checked = TreeRows(trees).validate(); !checked) {
        return Err("its layout's " + std::move(checked).unwrap_err());
    }
    return Ok(std::move(trees));
}

template <typename T> std::vector<u8> bytesOf(const std::vector<T> &values) {
    std::vector<u8> bytes(values.size() * sizeof(T));
    std::memcpy(bytes.data(), values.data(), bytes.size());
    return bytes;
}

usize realBytes(VernonDataType real) { return real == VERNON_DATA_F64 ? sizeof(f64) : sizeof(f32); }

std::vector<u8> encode(const std::vector<f64> &values, VernonDataType real) {
    if (real == VERNON_DATA_F64) {
        return bytesOf(values);
    }
    std::vector<f32> narrowed(values.size());
    std::transform(values.begin(), values.end(), narrowed.begin(), [](f64 value) { return static_cast<f32>(value); });
    return bytesOf(narrowed);
}

std::vector<f64> decode(const std::vector<u8> &bytes, VernonDataType real) {
    std::vector<f64> values(bytes.size() / realBytes(real));
    if (real == VERNON_DATA_F64) {
        std::memcpy(values.data(), bytes.data(), bytes.size());
        return values;
    }
    std::vector<f32> narrow(values.size());
    std::memcpy(narrow.data(), bytes.data(), bytes.size());
    std::copy(narrow.begin(), narrow.end(), values.begin());
    return values;
}

/// Boxes (low, high) in `real`, rounded outward so that a box in a narrower type still holds what it bounds.
std::vector<u8> encodeBoxes(const std::vector<f64> &boxes, VernonDataType real) {
    if (real == VERNON_DATA_F64) {
        return bytesOf(boxes);
    }
    std::vector<f32> narrowed(boxes.size());
    for (usize i = 0; i < boxes.size(); ++i) {
        const bool low = i % box_width < 3;
        f32 value = static_cast<f32>(boxes[i]);
        if (low && static_cast<f64>(value) > boxes[i]) {
            value = std::nextafter(value, -std::numeric_limits<f32>::infinity());
        } else if (!low && static_cast<f64>(value) < boxes[i]) {
            value = std::nextafter(value, std::numeric_limits<f32>::infinity());
        }
        narrowed[i] = value;
    }
    return bytesOf(narrowed);
}

template <typename T, usize N> void put(std::vector<T> &column, usize row, const std::array<T, N> &values) {
    std::copy(values.begin(), values.end(), column.begin() + static_cast<std::ptrdiff_t>(row * N));
}

template <typename T> void moveRow(std::vector<T> &column, usize width, usize from, usize to) {
    std::copy_n(column.begin() + static_cast<std::ptrdiff_t>(from * width), width,
                column.begin() + static_cast<std::ptrdiff_t>(to * width));
}

std::array<f64, 4> quaternionOf(const Eigen::Matrix3d &rotation) {
    const Eigen::Quaterniond turn(rotation);
    return {turn.w(), turn.x(), turn.y(), turn.z()};
}

Eigen::Matrix3d rotationOf(const f64 *wxyz) {
    return Eigen::Quaterniond(wxyz[0], wxyz[1], wxyz[2], wxyz[3]).normalized().toRotationMatrix();
}

std::array<f64, 10> geometryOf(const Eigen::Vector3d &size, const Eigen::Vector3d &position,
                               const Eigen::Matrix3d &rotation) {
    const std::array<f64, 4> turn = quaternionOf(rotation);
    return {size.x(), size.y(), size.z(), position.x(), position.y(), position.z(), turn[0], turn[1], turn[2], turn[3]};
}

/// A free body as its pool row.
struct Packed {
    std::array<f64, WorldRows::q_width> q{};
    std::array<f64, WorldRows::v_width> v{};
    std::array<f64, WorldRows::inertia_width> inertia{};
    std::array<f64, 6> wrench{};
    std::array<i32, 2> link{-1, -1};
};

/// A rigid body's pool origin is its frame's and its velocity the origin's; a particle's origin is its center of mass.
Packed pack(const FreeBody &body) {
    const ColliderPose &pose = body.worldFromBody();
    const BodyInertia &inertia = body.inertia();
    const Eigen::Matrix3d &rotation = pose.linear();
    const std::array<f64, 4> turn = quaternionOf(rotation);
    const f64 mass = inertia.mass;
    Packed packed;
    if (body.rigid()) {
        const RigidMotion &motion = body.get<RigidMotion>();
        const Eigen::Vector3d &origin = pose.translation();
        const Eigen::Vector3d velocity =
            motion.linear_velocity - motion.angular_velocity.cross(rotation * inertia.center);
        const Eigen::Matrix3d &i = inertia.rotational;
        const Eigen::Vector3d &c = inertia.center;
        packed.q = {turn[0], turn[1], turn[2], turn[3], origin.x(), origin.y(), origin.z()};
        packed.v = {motion.angular_velocity.x(),
                    motion.angular_velocity.y(),
                    motion.angular_velocity.z(),
                    velocity.x(),
                    velocity.y(),
                    velocity.z()};
        packed.inertia = {mass, c.x(), c.y(), c.z(), i(0, 0), i(1, 1), i(2, 2), i(0, 1), i(0, 2), i(1, 2)};
        packed.wrench = {motion.torque.x(), motion.torque.y(), motion.torque.z(),
                         motion.force.x(),  motion.force.y(),  motion.force.z()};
        return packed;
    }
    const PointMotion &motion = body.get<PointMotion>();
    const Eigen::Vector3d center = pose.mapPoint(inertia.center);
    packed.q = {turn[0], turn[1], turn[2], turn[3], center.x(), center.y(), center.z()};
    packed.v = {0.0, 0.0, 0.0, motion.velocity.x(), motion.velocity.y(), motion.velocity.z()};
    packed.inertia = {mass, 0.0, 0.0, 0.0, mass, mass, mass, 0.0, 0.0, 0.0};
    packed.wrench = {0.0, 0.0, 0.0, motion.force.x(), motion.force.y(), motion.force.z()};
    packed.link = {particle_link, -1};
    return packed;
}

/// A shape as a pool row, placed by `rotation` and `position` in its body's frame or the world's. Planes and surfaces
/// are static, so they are only placed in the world. `data` names what a static surface, hull or field is cooked from.
struct ShapeRow {
    i32 kind{};
    std::array<f64, 10> geometry{};
    const void *data{nullptr};
};

ShapeRow shapeRow(const ColliderShape &shape, const Eigen::Matrix3d &rotation, const Eigen::Vector3d &position) {
    const auto primitive = [&](i32 kind, const Eigen::Vector3d &size) {
        return ShapeRow{kind, geometryOf(size, position, rotation)};
    };
    return std::visit(
        [&](const auto &value) -> ShapeRow {
            using Shape = std::decay_t<decltype(value)>;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                return primitive(kind::sphere, Eigen::Vector3d(value.radius(), 0.0, 0.0));
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                return primitive(kind::box, value.halfExtent().template cast<f64>());
            } else if constexpr (std::is_same_v<Shape, geometry::Capsule3f>) {
                return primitive(kind::capsule, Eigen::Vector3d(value.radius(), value.length() / 2.0, 0.0));
            } else if constexpr (std::is_same_v<Shape, geometry::Cylinderf>) {
                return primitive(kind::cylinder, Eigen::Vector3d(value.radius(), value.length() / 2.0, 0.0));
            } else if constexpr (std::is_same_v<Shape, geometry::ConvexHullf>) {
                Eigen::Vector3d extent = Eigen::Vector3d::Zero();
                for (const Eigen::Vector3f &point : value.positions()) {
                    extent = extent.cwiseMax(point.cast<f64>().cwiseAbs());
                }
                ShapeRow row = primitive(kind::hull, extent);
                row.data = &value.positions();
                return row;
            } else if constexpr (std::is_same_v<Shape, geometry::PlaneSurface3f>) {
                const Eigen::Vector3d normal = value.normal.template cast<f64>();
                const Eigen::Vector3d point = normal * (static_cast<f64>(value.distance) / normal.squaredNorm());
                const Eigen::Vector3d world_normal = (rotation * normal).normalized();
                const Eigen::Matrix3d turn =
                    Eigen::Quaterniond::FromTwoVectors(Eigen::Vector3d::UnitZ(), world_normal).toRotationMatrix();
                return ShapeRow{kind::plane, geometryOf(Eigen::Vector3d::Zero(), rotation * point + position, turn)};
            } else if constexpr (std::is_same_v<Shape, geometry::TriangleMeshf>) {
                ShapeRow row = primitive(kind::mesh, Eigen::Vector3d::Zero());
                row.data = &value.mesh();
                return row;
            } else if constexpr (std::is_same_v<Shape, geometry::SdfShape>) {
                ShapeRow row = primitive(kind::sdf, value.extent());
                row.data = &value.points();
                return row;
            } else {
                static_assert(std::is_same_v<Shape, geometry::Heightmapf>);
                ShapeRow row = primitive(kind::mesh, Eigen::Vector3d::Zero());
                row.data = &value.heights();
                return row;
            }
        },
        shape);
}

/// The world box (low, high) of a static solid shape row, as broadphase.py `static_boxes` gives it.
std::array<f64, box_width> staticBox(i32 kind, const f64 *geometry) {
    const Eigen::Matrix3d rotation = rotationOf(geometry + 6);
    const Eigen::Vector3d size(geometry[0], geometry[1], geometry[2]);
    const Eigen::Vector3d axis = rotation.col(2);
    const f64 radius = size.x();
    const f64 half = size.y();
    Eigen::Vector3d extent = Eigen::Vector3d::Constant(radius);
    if (kind == kind::capsule) {
        extent = axis.cwiseAbs() * half + Eigen::Vector3d::Constant(radius);
    } else if (kind == kind::box || kind == kind::hull || kind == kind::sdf) {
        extent = rotation.cwiseAbs() * size;
    } else if (kind == kind::cylinder) {
        const Eigen::Vector3d across = (Eigen::Vector3d::Ones() - axis.cwiseProduct(axis)).cwiseMax(0.0).cwiseSqrt();
        extent = axis.cwiseAbs() * half + across * radius;
    } else if (kind == kind::plane) {
        extent = Eigen::Vector3d::Constant(plane_reach);
    }
    const Eigen::Vector3d center(geometry[3], geometry[4], geometry[5]);
    const Eigen::Vector3d low = center - extent;
    const Eigen::Vector3d high = center + extent;
    return {low.x(), low.y(), low.z(), high.x(), high.y(), high.z()};
}

/// Every triangle of a static surface, as the surface numbers them: a heightmap's cell by cell, both halves of each.
std::vector<geometry::MeshTriangle<f32>> surfaceTriangles(const ColliderShape &shape) {
    std::vector<geometry::MeshTriangle<f32>> triangles;
    if (const auto *mesh = std::get_if<geometry::TriangleMeshf>(&shape)) {
        for (u32 index = 0; index < mesh->triangleCount(); ++index) {
            triangles.push_back(mesh->triangle(index));
        }
    } else if (const auto *heightmap = std::get_if<geometry::Heightmapf>(&shape)) {
        for (int row = 0; row + 1 < heightmap->rows(); ++row) {
            for (int col = 0; col + 1 < heightmap->cols(); ++col) {
                for (int half = 0; half < 2; ++half) {
                    triangles.push_back(heightmap->triangle(row, col, half));
                }
            }
        }
    }
    return triangles;
}

bool before(world::Entity left, world::Entity right) {
    return left.index != right.index ? left.index < right.index : left.generation < right.generation;
}

} // namespace

u32 WorldRows::addBody(world::Entity entity) {
    const u32 row = bodyCount();
    bodies.push_back(entity);
    body_rows.emplace(entity, row);
    q.insert(q.end(), {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    v.resize(v.size() + v_width, 0.0);
    inertia.resize(inertia.size() + inertia_width, 0.0);
    wrench.resize(wrench.size() + 6, 0.0);
    rest.push_back(0.0);
    asleep.push_back(0);
    link.insert(link.end(), {-1, -1});
    return row;
}

void WorldRows::removeBody(u32 row) {
    const u32 last = bodyCount() - 1;
    body_rows.erase(bodies[row]);
    if (row != last) {
        bodies[row] = bodies[last];
        body_rows[bodies[row]] = row;
        moveRow(q, q_width, last, row);
        moveRow(v, v_width, last, row);
        moveRow(inertia, inertia_width, last, row);
        moveRow(wrench, 6, last, row);
        moveRow(rest, 1, last, row);
        moveRow(asleep, 1, last, row);
        moveRow(link, 2, last, row);
    }
    bodies.pop_back();
    q.resize(q.size() - q_width);
    v.resize(v.size() - v_width);
    inertia.resize(inertia.size() - inertia_width);
    wrench.resize(wrench.size() - 6);
    rest.pop_back();
    asleep.pop_back();
    link.resize(link.size() - 2);
}

Result<Unit, std::string> WorldRows::validate() const {
    const usize n = bodies.size();
    if (q.size() != n * q_width || v.size() != n * v_width || inertia.size() != n * inertia_width ||
        wrench.size() != n * 6 || rest.size() != n || asleep.size() != n || link.size() != n * 2) {
        return Err(std::string("a body column does not span the body rows"));
    }
    if (body_rows.size() != n) {
        return Err(std::string("the body row map does not hold every body row"));
    }
    for (u32 row = 0; row < n; ++row) {
        const auto found = body_rows.find(bodies[row]);
        if (found == body_rows.end() || found->second != row) {
            return Err("body row " + std::to_string(row) + " is not its entity's row");
        }
    }
    const usize m = shapes.size();
    if (shape_body.size() != m || kind.size() != m || material.size() != m || geometry.size() != m * geometry_width ||
        hull.size() != m || sdf.size() != m || static_shapes > m) {
        return Err(std::string("a shape column does not span the shape rows"));
    }
    const usize material_rows = materials.size() / material_fields;
    const usize hull_count = hull_ranges.size() / hull_range_width;
    const usize sdf_count = sdf_ranges.size() / sdf_range_width;
    if (sdf_frames.size() != sdf_count * sdf_frame_width) {
        return Err(std::string("the field frames do not span the fields"));
    }
    usize solid_statics = 0;
    for (usize row = 0; row < m; ++row) {
        const bool fixed = row < static_shapes;
        if (fixed != (shape_body[row] == static_body) ||
            (!fixed && (shape_body[row] < 0 || static_cast<usize>(shape_body[row]) >= n))) {
            return Err("shape row " + std::to_string(row) + " is static and not first, or names no body row");
        }
        if (kind[row] < kind::sphere || kind[row] > kind::sdf || kind[row] == kind::triangle ||
            (!fixed && (kind[row] == kind::plane || kind[row] == kind::mesh))) {
            return Err("shape row " + std::to_string(row) + " has a kind it cannot have");
        }
        if ((kind[row] == kind::hull) != (hull[row] >= 0 && static_cast<usize>(hull[row]) < hull_count)) {
            return Err("shape row " + std::to_string(row) + " names a hull and is not one, or is one and names none");
        }
        if ((kind[row] == kind::sdf) != (sdf[row] >= 0 && static_cast<usize>(sdf[row]) < sdf_count)) {
            return Err("shape row " + std::to_string(row) + " names a field and is no SDF, or is one and names none");
        }
        if (material[row] < 0 || static_cast<usize>(material[row]) >= material_rows) {
            return Err("shape row " + std::to_string(row) + " names no material row");
        }
        solid_statics += fixed && kind[row] != kind::mesh ? 1 : 0;
    }
    for (usize field = 0; field < sdf_count; ++field) {
        const i32 *range = sdf_ranges.data() + (field * sdf_range_width);
        const auto corners = static_cast<usize>((range[0] + 1) * (range[1] + 1) * (range[2] + 1));
        const auto bricks = static_cast<usize>(range[0] * range[1] * range[2]);
        const auto points = static_cast<usize>(range[6]);
        if (std::any_of(range, range + sdf_range_width, [](i32 value) { return value < 0; }) ||
            range[3] + corners > sdf_samples.size() || range[4] + bricks > sdf_index.size() ||
            range[5] + points > sdf_points.size() / 3 ||
            range[7] + ((points + geometry::SdfShape::point_chunk - 1) / geometry::SdfShape::point_chunk) >
                sdf_chunks.size() / 4) {
            return Err("field " + std::to_string(field) + " spans past the field tables");
        }
    }
    const usize t = triangle_owners.size();
    if (triangles.size() != t * geometry_width || triangle_edges.size() != t) {
        return Err(std::string("a surface column does not span the triangles"));
    }
    for (const i32 owner : triangle_owners) {
        if (owner < 0 || static_cast<usize>(owner) >= static_shapes || kind[owner] != kind::mesh) {
            return Err(std::string("a surface triangle's owner is not a static mesh row"));
        }
    }
    const usize leaves = solid_statics + t;
    const usize nodes = leaves == 0 ? 0 : (2 * leaves) - 1;
    if (tree_bounds.size() != std::max<usize>(nodes, 1) * box_width ||
        tree_links.size() != std::max<usize>(nodes, 1) * 2 || tree_root[0] != 0 ||
        tree_root[1] != static_cast<i32>(nodes)) {
        return Err(std::string("the static tree does not have two nodes per static leaf but one"));
    }
    std::vector<u8> seen_rows(static_shapes, 0);
    std::vector<u8> seen_triangles(t, 0);
    for (usize node = 0; node < nodes; ++node) {
        const i32 escape = tree_links[2 * node];
        const i32 leaf = tree_links[(2 * node) + 1];
        if (escape <= static_cast<i32>(node) || escape > static_cast<i32>(nodes)) {
            return Err("static tree node " + std::to_string(node) + " escapes out of order");
        }
        const auto holds = [&](usize child) {
            for (usize k = 0; k < 3; ++k) {
                if (tree_bounds[(child * box_width) + k] < tree_bounds[(node * box_width) + k] ||
                    tree_bounds[(child * box_width) + 3 + k] > tree_bounds[(node * box_width) + 3 + k]) {
                    return false;
                }
            }
            return true;
        };
        if (leaf == -1) {
            const usize left = node + 1;
            const usize right = static_cast<usize>(tree_links[2 * left]);
            if (right >= nodes || static_cast<i32>(right) >= escape || !holds(left) || !holds(right) ||
                tree_links[2 * right] != escape) {
                return Err("static tree node " + std::to_string(node) + " does not hold its two children");
            }
            continue;
        }
        if (escape != static_cast<i32>(node) + 1) {
            return Err("static tree leaf " + std::to_string(node) + " has children");
        }
        if (leaf >= 0) {
            if (static_cast<usize>(leaf) >= static_shapes || kind[leaf] == kind::mesh || seen_rows[leaf] != 0) {
                return Err("static tree leaf " + std::to_string(node) + " is no static solid row, or a second one");
            }
            seen_rows[leaf] = 1;
        } else {
            const usize triangle = static_cast<usize>(-2 - leaf);
            if (triangle >= t || seen_triangles[triangle] != 0) {
                return Err("static tree leaf " + std::to_string(node) + " is no triangle, or a second one");
            }
            seen_triangles[triangle] = 1;
        }
    }
    if (std::count(seen_rows.begin(), seen_rows.end(), 1) != static_cast<std::ptrdiff_t>(solid_statics) ||
        std::count(seen_triangles.begin(), seen_triangles.end(), 0) != 0) {
        return Err(std::string("the static tree misses a static leaf"));
    }
    return Ok(unit);
}

void buildStaticTree(const std::vector<f64> &boxes, const std::vector<i32> &leaves, std::vector<f64> &bounds,
                     std::vector<i32> &links) {
    const usize count = leaves.size();
    const usize nodes = count == 0 ? 0 : (2 * count) - 1;
    bounds.assign(std::max<usize>(nodes, 1) * box_width, 0.0);
    links.assign(std::max<usize>(nodes, 1) * 2, 0);
    if (count == 0) {
        return;
    }
    std::vector<u32> order(count);
    std::iota(order.begin(), order.end(), 0U);
    std::sort(order.begin(), order.end(), [&](u32 a, u32 b) { return leaves[a] < leaves[b]; });
    const auto low = [&](u32 item) {
        return Eigen::Vector3d(boxes[item * 6], boxes[(item * 6) + 1], boxes[(item * 6) + 2]);
    };
    const auto high = [&](u32 item) {
        return Eigen::Vector3d(boxes[(item * 6) + 3], boxes[(item * 6) + 4], boxes[(item * 6) + 5]);
    };
    const auto area = [](const Eigen::Vector3d &from, const Eigen::Vector3d &to) {
        const Eigen::Vector3d d = (to - from).cwiseMax(0.0);
        return (d.x() * d.y()) + (d.y() * d.z()) + (d.z() * d.x());
    };
    std::vector<std::pair<usize, std::vector<u32>>> stack;
    stack.emplace_back(0, std::move(order));
    while (!stack.empty()) {
        auto [index, items] = std::move(stack.back());
        stack.pop_back();
        const usize n = items.size();
        Eigen::Vector3d node_low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::infinity());
        Eigen::Vector3d node_high = -node_low;
        Eigen::Vector3d center_low = node_low;
        Eigen::Vector3d center_high = node_high;
        for (const u32 item : items) {
            node_low = node_low.cwiseMin(low(item));
            node_high = node_high.cwiseMax(high(item));
            const Eigen::Vector3d center = 0.5 * (low(item) + high(item));
            center_low = center_low.cwiseMin(center);
            center_high = center_high.cwiseMax(center);
        }
        for (usize k = 0; k < 3; ++k) {
            bounds[(index * box_width) + k] = node_low(static_cast<Eigen::Index>(k));
            bounds[(index * box_width) + 3 + k] = node_high(static_cast<Eigen::Index>(k));
        }
        links[2 * index] = static_cast<i32>(index + (2 * n) - 1);
        if (n == 1) {
            links[(2 * index) + 1] = leaves[items[0]];
            continue;
        }
        links[(2 * index) + 1] = -1;
        const Eigen::Vector3d spread = center_high - center_low;
        Eigen::Index axis = 0;
        for (Eigen::Index k = 1; k < 3; ++k) {
            axis = spread(k) > spread(axis) ? k : axis;
        }
        const auto center = [&](u32 item) { return 0.5 * (boxes[(item * 6) + axis] + boxes[(item * 6) + 3 + axis]); };
        std::sort(items.begin(), items.end(), [&](u32 a, u32 b) {
            const f64 ca = center(a);
            const f64 cb = center(b);
            return ca != cb ? ca < cb : leaves[a] < leaves[b];
        });
        std::vector<Eigen::Vector3d> prefix_low(n);
        std::vector<Eigen::Vector3d> prefix_high(n);
        std::vector<Eigen::Vector3d> suffix_low(n);
        std::vector<Eigen::Vector3d> suffix_high(n);
        for (usize i = 0; i < n; ++i) {
            prefix_low[i] = i == 0 ? low(items[i]) : prefix_low[i - 1].cwiseMin(low(items[i]));
            prefix_high[i] = i == 0 ? high(items[i]) : prefix_high[i - 1].cwiseMax(high(items[i]));
            const usize j = n - 1 - i;
            suffix_low[j] = i == 0 ? low(items[j]) : suffix_low[j + 1].cwiseMin(low(items[j]));
            suffix_high[j] = i == 0 ? high(items[j]) : suffix_high[j + 1].cwiseMax(high(items[j]));
        }
        usize cut = 1;
        f64 best = std::numeric_limits<f64>::infinity();
        for (usize k = 1; k < n; ++k) {
            const f64 cost = (area(prefix_low[k - 1], prefix_high[k - 1]) * static_cast<f64>(k)) +
                             (area(suffix_low[k], suffix_high[k]) * static_cast<f64>(n - k));
            if (cost < best) {
                best = cost;
                cut = k;
            }
        }
        std::vector<u32> left(items.begin(), items.begin() + static_cast<std::ptrdiff_t>(cut));
        std::vector<u32> right(items.begin() + static_cast<std::ptrdiff_t>(cut), items.end());
        stack.emplace_back(index + (2 * cut), std::move(right));
        stack.emplace_back(index + 1, std::move(left));
    }
}

struct PhysicsSystem::Written {
    bool known{false};
    std::array<f64, WorldRows::q_width> q{};
    std::array<f64, WorldRows::v_width> v{};
    /// The device's row the components were written from; storing the same row again writes them the same.
    std::array<f64, WorldRows::q_width> stepped_q{};
    std::array<f64, WorldRows::v_width> stepped_v{};
    f64 stepped_rest{};
};

struct PhysicsSystem::Cursors {
    world::ChangeCursor<RigidMotion> rigid;
    world::ChangeCursor<PointMotion> point;
    world::ChangeCursor<Articulation> articulation;
    world::ChangeCursor<BodyInertia> inertia;
    world::ChangeCursor<ParentFromLocal> placement;
    world::ChangeCursor<Rest> rest;
    world::ChangeCursor<Collider> collider;

    /// Whether one of the components came or went, which the rows' structure follows from; else the entities whose
    /// body components changed, and whether a collider or a placement did, which the shape rows follow from.
    struct Read {
        bool membership{false};
        bool shapes{false};
        std::vector<world::Entity> bodies;
    };

    Read read(Context &world) {
        Read read;
        const auto take = [&](world::Changes changes, bool body, bool shape) {
            read.membership = read.membership || !changes.added.empty() || !changes.removed.empty();
            read.shapes = read.shapes || (shape && !changes.changed.empty());
            if (body) {
                read.bodies.insert(read.bodies.end(), changes.changed.begin(), changes.changed.end());
            }
        };
        take(world.changes(rigid), true, false);
        take(world.changes(point), true, false);
        take(world.changes(articulation), false, false);
        take(world.changes(inertia), true, false);
        take(world.changes(placement), true, true);
        take(world.changes(collider), false, true);
        // A `Rest` comes and goes with a body's sleep, so it wakes the body rather than restructuring the rows.
        const world::Changes rests = world.changes(rest);
        for (const auto *entities : {&rests.added, &rests.removed, &rests.changed}) {
            read.bodies.insert(read.bodies.end(), entities->begin(), entities->end());
        }
        return read;
    }
};

struct PhysicsSystem::StaticKey {
    world::Entity entity;
    i32 kind{};
    std::array<f64, WorldRows::geometry_width> geometry{};
    i32 material{};
    const void *data{nullptr};
    /// Holds a surface's data while the surface table holds its triangles.
    ColliderShape shape;

    bool same(const StaticKey &other) const {
        return entity == other.entity && kind == other.kind && geometry == other.geometry &&
               material == other.material && data == other.data;
    }
};

/// A tier's loaded step and what its storages hold, to upload only rows that changed.
struct PhysicsSystem::Loaded {
    std::unique_ptr<BatchPhysics> batch;
    std::vector<f64> settings;
    /// The world's gravity, which every articulation row takes.
    std::vector<f64> gravity;
    /// Per storage the bytes the device holds, as far as the System wrote or read them.
    std::unordered_map<std::string, std::vector<u8>> shadow;
    u64 tables{0};
    Option<std::array<u32, 4>> values;

    /// Writes the rows of `bytes`, `row_bytes` each, that differ from the shadow, as one range.
    Result<Unit, std::string> sync(const std::string &name, const std::vector<u8> &bytes, usize row_bytes) {
        if (batch->find(name) == nullptr || bytes.empty()) {
            return Ok(unit);
        }
        std::vector<u8> &known = shadow[name];
        const usize rows = bytes.size() / row_bytes;
        usize first = rows;
        usize last = 0;
        for (usize row = 0; row < rows; ++row) {
            const usize at = row * row_bytes;
            if (at + row_bytes > known.size() || std::memcmp(known.data() + at, bytes.data() + at, row_bytes) != 0) {
                first = std::min(first, row);
                last = row + 1;
            }
        }
        if (first >= last) {
            return Ok(unit);
        }
        const usize offset = first * row_bytes;
        const usize size = (last - first) * row_bytes;
        if (auto written = batch->writeRange(name, bytes.data() + offset, size, offset); !written) {
            return written;
        }
        known.resize(std::max(known.size(), bytes.size()));
        std::memcpy(known.data() + offset, bytes.data() + offset, size);
        return Ok(unit);
    }

    /// Replaces table `name` with `bytes` of `rows` rows, reallocating it when its rows change.
    Result<Unit, std::string> replace(const std::string &name, usize rows, const std::vector<u8> &bytes) {
        const BatchStorage *storage = batch->find(name);
        if (storage == nullptr) {
            return Ok(unit);
        }
        if (storage->shape.at(0) == rows) {
            return batch->write(name, bytes.data(), bytes.size());
        }
        std::vector<u64> shape = storage->shape;
        shape[0] = rows;
        return batch->resize(name, std::move(shape), bytes.data(), bytes.size());
    }

    /// Reads the first `rows` rows of storage `name`, `row_bytes` each.
    Result<std::vector<u8>, std::string> fetch(const std::string &name, usize rows, usize row_bytes) {
        std::vector<u8> bytes(rows * row_bytes);
        if (auto read = batch->readRange(name, bytes.data(), bytes.size(), 0); !read) {
            return Err(std::move(read).unwrap_err());
        }
        std::vector<u8> &known = shadow[name];
        known.resize(std::max(known.size(), bytes.size()));
        std::memcpy(known.data(), bytes.data(), bytes.size());
        return Ok(std::move(bytes));
    }
};

struct PhysicsSystem::Coupled {
    /// A shape's contact mesh; a surface's holds its triangles within `region`, a box in the surface's frame.
    struct Mesh {
        ColliderMesh mesh;
        Eigen::Vector3d low{Eigen::Vector3d::Zero()};
        Eigen::Vector3d high{Eigen::Vector3d::Zero()};
        u64 version{};
    };

    world::Entity entity;
    std::string asset;
    std::unique_ptr<DeformableStep> step;
    /// Per live collider its shape row this step, and per responding body its colliders.
    std::vector<u32> shapes;
    std::vector<std::vector<u32>> bodies;
    Option<DeformableGround> ground;
    /// The particles' box and fastest speed after the last step, which bound where the next step's contacts lie.
    Eigen::Vector3d low{Eigen::Vector3d::Zero()};
    Eigen::Vector3d high{Eigen::Vector3d::Zero()};
    f64 speed{};
    /// Per collider entity its mesh, cleared when the shape rows are repacked, and the (shape row, mesh version) of
    /// each live collider the step's tables were built from.
    std::unordered_map<world::Entity, Mesh> meshes;
    u64 versions{};
    std::vector<std::pair<u32, u64>> built;
};

namespace {

Eigen::Quaterniond turnOf(const f64 *wxyz) { return {wxyz[0], wxyz[1], wxyz[2], wxyz[3]}; }

/// A shape's motion over a step from its body's poses where the step starts and ends (coupling.py
/// `motion_between`): its frame at the start and the constant velocities that take it to the end, the angular one from
/// the logarithm of the turn between them.
ColliderMotion motionBetween(const std::array<f64, 7> &start, const std::array<f64, 7> &end, const f64 *geometry,
                             f64 time_step) {
    const Eigen::Quaterniond local = turnOf(geometry + 6);
    const Eigen::Vector3d offset(geometry[3], geometry[4], geometry[5]);
    const Eigen::Quaterniond from = turnOf(start.data());
    const Eigen::Quaterniond to = turnOf(end.data());
    const Eigen::Quaterniond first = from * local;
    const Eigen::Quaterniond last = to * local;
    const Eigen::Vector3d origin = Eigen::Vector3d(start[4], start[5], start[6]) + from.toRotationMatrix() * offset;
    const Eigen::Vector3d finish = Eigen::Vector3d(end[4], end[5], end[6]) + to.toRotationMatrix() * offset;
    Eigen::Quaterniond turn = last * first.conjugate();
    if (turn.w() < 0.0) {
        turn.coeffs() = -turn.coeffs();
    }
    const f64 sine = turn.vec().norm();
    ColliderMotion motion;
    motion.rotation = first.toRotationMatrix();
    motion.origin = origin;
    motion.linear = (finish - origin) / time_step;
    if (sine > 0.0) {
        motion.angular = turn.vec() * (2.0 * std::atan2(sine, turn.w()) / (sine * time_step));
    }
    return motion;
}

/// A shape's geometry row placed in the world by its body's `pose`.
std::array<f64, WorldRows::geometry_width> placedGeometry(const std::array<f64, 7> &pose, const f64 *geometry) {
    const Eigen::Quaterniond body = turnOf(pose.data());
    const Eigen::Quaterniond turn = body * turnOf(geometry + 6);
    const Eigen::Vector3d origin =
        Eigen::Vector3d(pose[4], pose[5], pose[6]) + body * Eigen::Vector3d(geometry[3], geometry[4], geometry[5]);
    return {geometry[0], geometry[1], geometry[2], origin.x(), origin.y(),
            origin.z(),  turn.w(),    turn.x(),    turn.y(),   turn.z()};
}

/// The box (low, high) in a shape's frame holding the world box (`low`, `high`), the shape placed by `geometry`.
std::pair<Eigen::Vector3d, Eigen::Vector3d> boxInShape(const f64 *geometry, const Eigen::Vector3d &low,
                                                       const Eigen::Vector3d &high) {
    const Eigen::Matrix3d rotation = rotationOf(geometry + 6);
    const Eigen::Vector3d center =
        rotation.transpose() * ((low + high) / 2.0 - Eigen::Vector3d(geometry[3], geometry[4], geometry[5]));
    const Eigen::Vector3d half = rotation.transpose().cwiseAbs() * ((high - low) / 2.0);
    return {center - half, center + half};
}

/// A body row's inertia about its center of mass in its own axes (bodies.py's inertia row).
Eigen::Matrix3d localInertia(const f64 *inertia) {
    Eigen::Matrix3d local;
    local << inertia[4], inertia[7], inertia[8], inertia[7], inertia[5], inertia[9], inertia[8], inertia[9], inertia[6];
    return local;
}

} // namespace

PhysicsSystem::PhysicsSystem(world::World &world, PhysicsOptions options, Option<Duration> fixed_step)
    : System(fixed_step), options_(std::move(options)),
      cursors_(std::make_unique<Cursors>(Cursors{world.cursor<RigidMotion>(), world.cursor<PointMotion>(),
                                                 world.cursor<Articulation>(), world.cursor<BodyInertia>(),
                                                 world.cursor<ParentFromLocal>(), world.cursor<Rest>(),
                                                 world.cursor<Collider>()})) {
    if (options_.world_files.empty()) {
        options_.world_files = std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin" / "physics" / "world";
    }
    if (options_.deformable_files.empty()) {
        options_.deformable_files =
            std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin" / "physics" / "deformables";
    }
}

PhysicsSystem::~PhysicsSystem() = default;

Option<WorldTier> PhysicsSystem::tier() const {
    return tier_ ? Option<WorldTier>(tiers_[*tier_]) : Option<WorldTier>(none);
}

Result<Unit, std::string> PhysicsSystem::findTiers() {
    const std::string suffix = options_.device == PhysicsDevice::Cpu ? "_f64.world.json" : "_f32.world.json";
    std::error_code error;
    for (auto entry = std::filesystem::directory_iterator(options_.world_files, error);
         !error && entry != std::filesystem::directory_iterator(); entry.increment(error)) {
        const std::string name = entry->path().filename().string();
        if (name.rfind("tier", 0) != 0 || name.size() < suffix.size() ||
            name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) {
            continue;
        }
        auto text = utils::readFile(entry->path());
        if (!text) {
            return Err(std::move(text).unwrap_err());
        }
        const nlohmann::json world = nlohmann::json::parse(text.unwrap(), nullptr, false);
        const nlohmann::json::json_pointer capacities("/layout/tier");
        if (!world.is_object() || !world.contains("id") || !world.contains("layout") || !world.contains(capacities)) {
            return Err(entry->path().string() + ": not a physics world tier");
        }
        if (world.value("worlds", 0) != 1 || world.at(capacities).value("cone", 0) != 6) {
            return Err(entry->path().string() + ": a tier steps one world with cones of six rows");
        }
        if (auto checked = checkLayout(world.at("layout")); !checked) {
            return Err(entry->path().string() + ": " + std::move(checked).unwrap_err());
        }
        auto trees = treeLayout(world.at("layout"));
        if (!trees) {
            return Err(entry->path().string() + ": " + std::move(trees).unwrap_err());
        }
        const nlohmann::json &tier = world.at(capacities);
        tiers_.push_back(WorldTier{world.at("id").get<std::string>(), entry->path(), tier.value("bodies", 0U),
                                   tier.value("shapes", 0U), tier.value("pairs", 0U), tier.value("sdf_pairs", 0U),
                                   std::move(trees).unwrap()});
    }
    if (error) {
        return Err("cannot list the physics world files in " + options_.world_files.string() + ": " + error.message());
    }
    if (tiers_.empty()) {
        return Err("no physics world tier in " + options_.world_files.string());
    }
    std::sort(tiers_.begin(), tiers_.end(), [](const WorldTier &a, const WorldTier &b) { return a.bodies < b.bodies; });
    loaded_.resize(tiers_.size());
    for (const WorldTier &tier : tiers_) {
        tree_rows_.emplace_back(tier.articulations);
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::run(Context &world, const world::Clock &clock) {
    if (tiers_.empty()) {
        if (auto found = findTiers(); !found) {
            return found;
        }
    }
    const f64 time_step = clock.step.count();
    if (!(time_step > 0.0)) {
        return Err(std::string("a physics step must be positive"));
    }
    const Cursors::Read changed = cursors_->read(world);
    const bool full = !synced_ || changed.membership;
    synced_ = false;
    bool structural = false;
    if (auto packed = packBodies(world, full, changed.bodies, structural); !packed) {
        return packed;
    }
    const bool repacked = full || structural || changed.shapes;
    if (repacked) {
        if (auto packed = packShapes(world, structural); !packed) {
            return packed;
        }
    }
    if (structural) {
        std::fill(rows_.rest.begin(), rows_.rest.end(), 0.0);
        std::fill(rows_.asleep.begin(), rows_.asleep.end(), 0);
    }
    if (auto found = findDeformables(world, time_step, repacked); !found) {
        return found;
    }
    // The rigid step overwrites the rows, so the colliders' starts are read off them first.
    const std::vector<std::vector<BodyPose>> starts = deformableStarts(world);
    if (rows_.bodyCount() == 0) {
        return stepDeformables(world, time_step, starts);
    }
    const std::vector<std::pair<world::Entity, u32>> widths = treeWidths();
    const bool fields = std::any_of(rows_.sdf.begin(), rows_.sdf.end(), [](i32 field) { return field >= 0; });
    const auto fits = [&](usize tier) {
        const WorldTier &capacities = tiers_[tier];
        return capacities.bodies >= rows_.bodyCount() && capacities.shapes >= rows_.shapeCount() &&
               capacities.pairs >= pairs_found_ && capacities.sdf_pairs >= sdf_pairs_found_ &&
               (!fields || capacities.sdf_pairs > 0) && tree_rows_[tier].fits(widths);
    };
    for (;;) {
        usize tier = 0;
        while (tier < tiers_.size() && !fits(tier)) {
            ++tier;
        }
        if (tier == tiers_.size()) {
            return Err("the world's " + std::to_string(rows_.bodyCount()) + " bodies, " +
                       std::to_string(rows_.shapeCount()) + " shapes, " + std::to_string(pairs_found_) +
                       " candidate pairs, " + std::to_string(sdf_pairs_found_) + " SDF pairs and " +
                       std::to_string(widths.size()) + " articulations exceed every physics tier");
        }
        if (auto assigned = tree_rows_[tier].assign(widths); !assigned) {
            return assigned;
        }
        if (auto stepped = stepAt(tier, time_step); !stepped) {
            return stepped;
        }
        if (pairs_found_ <= tiers_[tier].pairs && sdf_pairs_found_ <= tiers_[tier].sdf_pairs) {
            break;
        }
    }
    // The free bodies' reactions change their rows, which `store` then writes to their components.
    if (auto coupled = stepDeformables(world, time_step, starts); !coupled) {
        return coupled;
    }
    auto stored = store(world);
    if (stored) {
        // The System's own writes are no change to its rows, and reading them off advances the world's tick, so a
        // later write is told from them.
        cursors_->read(world);
        synced_ = true;
    }
    return stored;
}

std::vector<std::pair<world::Entity, u32>> PhysicsSystem::treeWidths() const {
    std::vector<std::pair<world::Entity, u32>> widths;
    for (const auto &[root, tree] : trees_) {
        widths.emplace_back(root, tree.row.width());
    }
    std::sort(widths.begin(), widths.end(), [](const auto &a, const auto &b) { return before(a.first, b.first); });
    return widths;
}

Result<Unit, std::string> PhysicsSystem::packBodies(Context &world, bool full,
                                                    const std::vector<world::Entity> &changed, bool &structural) {
    std::vector<u8> seen(rows_.bodyCount(), 0);
    if (!full) {
        repacked_.assign(rows_.bodyCount(), 0);
        std::vector<world::Entity> roots;
        for (const auto &entry : trees_) {
            roots.push_back(entry.first);
        }
        for (const world::Entity root : roots) {
            if (auto packed = packTree(world, root, seen, structural); !packed) {
                return packed;
            }
        }
        repacked_.resize(rows_.bodyCount(), 1);
        // Link rows are the trees', packed above; the rest are free bodies.
        for (const world::Entity entity : changed) {
            const auto at = rows_.body_rows.find(entity);
            if (at == rows_.body_rows.end() || rows_.link[2 * at->second] >= 0 || repacked_[at->second] != 0) {
                continue;
            }
            if (auto packed = packBody(world, entity, seen); !packed) {
                return packed;
            }
        }
        return Ok(unit);
    }
    std::vector<world::Entity> found;
    world.each<Body>([&](const Body &body) { found.push_back(body.entity()); });
    std::unordered_set<world::Entity> roots;
    for (const world::Entity entity : found) {
        if (world.has<Articulation>(entity)) {
            roots.insert(entity);
            if (auto packed = packTree(world, entity, seen, structural); !packed) {
                return packed;
            }
            continue;
        }
        if (auto packed = packBody(world, entity, seen); !packed) {
            return packed;
        }
    }
    for (auto tree = trees_.begin(); tree != trees_.end();) {
        if (roots.count(tree->first) == 0) {
            tree = trees_.erase(tree);
            structural = true;
        } else {
            ++tree;
        }
    }
    for (u32 row = rows_.bodyCount(); row-- > 0;) {
        if (seen[row] == 0) {
            const u32 last = rows_.bodyCount() - 1;
            rows_.removeBody(row);
            written_[row] = written_[last];
            written_.pop_back();
            seen[row] = seen[last];
            seen.pop_back();
            structural = true;
        }
    }
    repacked_.assign(rows_.bodyCount(), 1);
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::packBody(Context &world, world::Entity entity, std::vector<u8> &seen) {
    auto cast = world.cast<FreeBody>(entity);
    if (!cast) {
        return Err("body " + world::describe(entity) + " " + std::move(cast).unwrap_err());
    }
    const Packed packed = pack(cast.unwrap());
    const auto at = rows_.body_rows.find(entity);
    const bool fresh = at == rows_.body_rows.end();
    u32 row = 0;
    if (fresh) {
        row = rows_.addBody(entity);
        written_.emplace_back();
        seen.push_back(1);
    } else {
        row = at->second;
        seen[row] = 1;
    }
    if (row < repacked_.size()) {
        repacked_[row] = 1;
    }
    const Written &last = written_[row];
    const bool edited = !last.known || packed.q != last.q || packed.v != last.v;
    if (edited) {
        put(rows_.q, row, packed.q);
        put(rows_.v, row, packed.v);
    }
    put(rows_.inertia, row, packed.inertia);
    put(rows_.wrench, row, packed.wrench);
    put(rows_.link, row, packed.link);
    const auto rest = world.get<Rest>(entity);
    const bool pushed = std::any_of(packed.wrench.begin(), packed.wrench.end(), [](f64 value) { return value != 0.0; });
    if (fresh) {
        rows_.rest[row] = rest ? rest->get().still_for : 0.0;
        rows_.asleep[row] = 0;
    } else if (edited || pushed || !rest) {
        rows_.rest[row] = 0.0;
        rows_.asleep[row] = 0;
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::packTree(Context &world, world::Entity root, std::vector<u8> &seen,
                                                  bool &structural) {
    const std::string described = "articulation " + world::describe(root);
    const Articulation &articulation = world.get<Articulation>(root)->get();
    const kinematics::KinematicGraph &graph = articulation.model->kinematicGraph();
    const Eigen::Index dofs = graph.degreeOfFreedom();
    if (articulation.q.size() != graph.configLength() || articulation.v.size() != dofs ||
        (articulation.tau.size() != 0 && articulation.tau.size() != dofs)) {
        return Err(described + " has a configuration, velocity or force of the wrong size");
    }
    kinematics::JointPose base;
    if (const auto placed = world.get<WorldFromLocal>(root)) {
        const auto rigid = transformAs<kinematics::JointPose>(placed->get().transform);
        if (!rigid) {
            return Err(described + " is not placed by a rigid transform");
        }
        base = rigid->get();
    }
    std::vector<BoneDrive> drives(graph.boneCount());
    for (int bone = 1; bone < graph.boneCount(); ++bone) {
        const world::Entity joint = articulation.joints.at(bone);
        if (!joint.valid()) {
            continue;
        }
        if (const auto found = world.get<Joint>(joint)) {
            drives[bone].dynamics = found->get().dynamics;
        }
        if (const auto found = world.get<Actuator>(joint)) {
            drives[bone].actuator = &found->get();
            drives[bone].actuator_entity = joint;
        }
    }
    auto built = buildTreeRow(articulation, drives, base);
    if (!built) {
        return Err(described + ": " + std::move(built).unwrap_err());
    }
    const auto same = [](const Eigen::VectorXd &a, const Eigen::VectorXd &b) { return a.size() == b.size() && a == b; };
    Tree &tree = trees_[root];
    const bool edited = !tree.known || !same(articulation.q, tree.written_q) || !same(articulation.v, tree.written_v) ||
                        base.linear() != tree.base.linear() || base.translation() != tree.base.translation() ||
                        built.unwrap().configs != tree.row.configs ||
                        built.unwrap().links.size() != tree.row.links.size();
    tree.row = std::move(built).unwrap();
    tree.base = base;
    if (edited) {
        std::tie(tree.q, tree.v) = tree.row.state(articulation.q, articulation.v);
        tree.applied.assign(tree.row.dofs, 0.0);
    }
    tree.force = articulation.tau.size() != 0 ? tree.row.forces(articulation.q, articulation.tau)
                                              : std::vector<f64>(tree.row.dofs, 0.0);

    for (u32 link = 0; link < tree.row.linkCount(); ++link) {
        const world::Entity entity = tree.row.entities[link];
        const auto at = rows_.body_rows.find(entity);
        u32 row = 0;
        if (at == rows_.body_rows.end()) {
            row = rows_.addBody(entity);
            written_.emplace_back();
            seen.push_back(1);
            rows_.link[2 * row] = 0;
            structural = true;
        } else {
            row = at->second;
            if (seen[row] != 0) {
                return Err("link " + world::describe(entity) + " of " + described + " is also another body");
            }
            seen[row] = 1;
        }
        std::copy_n(tree.row.inertia.begin() + static_cast<std::ptrdiff_t>(link * tree::inertia_fields),
                    tree::inertia_fields,
                    rows_.inertia.begin() + static_cast<std::ptrdiff_t>(row * WorldRows::inertia_width));
        std::fill_n(rows_.wrench.begin() + static_cast<std::ptrdiff_t>(row * 6), 6, 0.0);
        rows_.link[(2 * row) + 1] = static_cast<i32>(link);
        if (edited) {
            rows_.rest[row] = 0.0;
            rows_.asleep[row] = 0;
        }
    }
    return Ok(unit);
}

i32 PhysicsSystem::materialRow(const ContactMaterial &material) {
    const f64 dissipation =
        material.contact_stiffness > 0.0 ? material.contact_damping / material.contact_stiffness : 0.0;
    const f64 pressure_slope =
        material.hydroelastic_modulus > 0.0 ? material.hydroelastic_modulus / material.hydroelastic_thickness : 0.0;
    const std::array<f64, material_fields> fields{material.dynamic_friction,
                                                  material.torsional_friction,
                                                  material.rolling_friction,
                                                  material.restitution,
                                                  material.contact_stiffness,
                                                  dissipation,
                                                  static_cast<f64>(material.friction_combine),
                                                  static_cast<f64>(material.restitution_combine),
                                                  pressure_slope,
                                                  material.hydroelastic_dissipation};
    const usize rows = rows_.materials.size() / material_fields;
    for (usize row = 0; row < rows; ++row) {
        if (std::equal(fields.begin(), fields.end(),
                       rows_.materials.begin() + static_cast<std::ptrdiff_t>(row * material_fields))) {
            return static_cast<i32>(row);
        }
    }
    rows_.materials.insert(rows_.materials.end(), fields.begin(), fields.end());
    ++tables_;
    return static_cast<i32>(rows);
}

i32 PhysicsSystem::hullNumber(const geometry::ConvexHullf &hull) {
    for (usize number = 0; number < hulls_.size(); ++number) {
        if (&hulls_[number].positions() == &hull.positions()) {
            return static_cast<i32>(number);
        }
    }
    const i32 point_start = static_cast<i32>(rows_.hull_points.size() / 3);
    const i32 facet_start = static_cast<i32>(rows_.hull_counts.size());
    for (const Eigen::Vector3f &point : hull.positions()) {
        rows_.hull_points.insert(rows_.hull_points.end(), {point.x(), point.y(), point.z()});
    }
    for (usize facet = 0; facet < hull.facetCount(); ++facet) {
        std::vector<u32> loop = hull.facetPoints(facet);
        if (loop.size() > face_corners) {
            std::vector<u32> spread(face_corners);
            for (usize k = 0; k < face_corners; ++k) {
                spread[k] = loop[(k * loop.size()) / face_corners];
            }
            loop = std::move(spread);
        }
        for (usize k = 0; k < face_corners; ++k) {
            rows_.hull_facets.push_back(k < loop.size() ? point_start + static_cast<i32>(loop[k]) : -1);
        }
        rows_.hull_counts.push_back(static_cast<i32>(loop.size()));
        const Eigen::Vector3f &normal = hull.facetNormal(facet);
        rows_.hull_normals.insert(rows_.hull_normals.end(), {normal.x(), normal.y(), normal.z()});
    }
    rows_.hull_ranges.insert(rows_.hull_ranges.end(), {point_start, static_cast<i32>(hull.positions().size()),
                                                       facet_start, static_cast<i32>(hull.facetCount())});
    hulls_.push_back(hull);
    ++tables_;
    return static_cast<i32>(hulls_.size() - 1);
}

i32 PhysicsSystem::sdfNumber(const geometry::SdfShape &shape) {
    for (usize number = 0; number < sdfs_.size(); ++number) {
        if (&sdfs_[number].points() == &shape.points()) {
            return static_cast<i32>(number);
        }
    }
    const geometry::SparseSdf &field = shape.field();
    const i32 sample_start = static_cast<i32>(rows_.sdf_samples.size());
    const i32 bricks_start = sample_start + static_cast<i32>(field.coarse().size());
    const i32 index_start = static_cast<i32>(rows_.sdf_index.size());
    const i32 point_start = static_cast<i32>(rows_.sdf_points.size() / 3);
    const i32 chunk_start = static_cast<i32>(rows_.sdf_chunks.size() / 4);
    rows_.sdf_frames.insert(rows_.sdf_frames.end(),
                            {field.low().x(), field.low().y(), field.low().z(), field.h(), field.band()});
    rows_.sdf_ranges.insert(rows_.sdf_ranges.end(),
                            {field.bricks().x(), field.bricks().y(), field.bricks().z(), sample_start, index_start,
                             point_start, static_cast<i32>(shape.points().size()), chunk_start});
    rows_.sdf_samples.insert(rows_.sdf_samples.end(), field.coarse().begin(), field.coarse().end());
    rows_.sdf_samples.insert(rows_.sdf_samples.end(), field.samples().begin(), field.samples().end());
    for (const i32 row : field.index()) {
        rows_.sdf_index.push_back(row >= 0 ? bricks_start + (row * geometry::SparseSdf::brick_samples) : -1);
    }
    for (const Eigen::Vector3d &point : shape.points()) {
        rows_.sdf_points.insert(rows_.sdf_points.end(), {point.x(), point.y(), point.z()});
    }
    for (const geometry::SdfShape::Chunk &chunk : shape.chunks()) {
        rows_.sdf_chunks.insert(rows_.sdf_chunks.end(),
                                {chunk.center.x(), chunk.center.y(), chunk.center.z(), chunk.radius});
    }
    sdfs_.push_back(shape);
    ++tables_;
    return static_cast<i32>(sdfs_.size() - 1);
}

Result<Unit, std::string> PhysicsSystem::packShapes(Context &world, bool &structural) {
    std::vector<world::Entity> colliders;
    world.each<PlacedCollider>([&](const PlacedCollider &placed) { colliders.push_back(placed.entity()); });
    std::sort(colliders.begin(), colliders.end(), before);

    std::vector<StaticKey> statics;
    std::vector<world::Entity> dynamics;
    std::vector<i32> dynamic_body;
    std::vector<i32> dynamic_kind;
    std::vector<i32> dynamic_material;
    std::vector<f64> dynamic_geometry;
    std::vector<i32> dynamic_hull;
    std::vector<i32> dynamic_sdf;
    const auto sdf_of = [&](const ColliderShape &shape) {
        const auto *field = std::get_if<geometry::SdfShape>(&shape);
        return field != nullptr ? sdfNumber(*field) : -1;
    };
    for (const world::Entity entity : colliders) {
        auto cast = world.cast<PlacedCollider>(entity);
        if (!cast) {
            return Err("collider " + world::describe(entity) + " " + std::move(cast).unwrap_err());
        }
        const PlacedCollider &placed = cast.unwrap();
        auto pose = placed.worldFromCollider();
        if (!pose) {
            return Err(std::move(pose).unwrap_err());
        }
        const Collider &collider = placed.collider();
        Option<world::Entity> body = colliderBody(world, entity);
        if (body && world.has<Articulation>(*body)) {
            const world::Entity root = *body;
            body = none;
            for (world::Entity at = entity; at != root; at = world.get<ParentFromLocal>(at)->get().parent) {
                if (rows_.body_rows.count(at) != 0) {
                    body = at;
                    break;
                }
            }
        }
        if (!body) {
            const ShapeRow row = shapeRow(collider.shape, pose.unwrap().linear(), pose.unwrap().translation());
            statics.push_back(
                StaticKey{entity, row.kind, row.geometry, materialRow(collider.material), row.data, collider.shape});
            continue;
        }
        if (!movable(collider.shape)) {
            return Err("collider " + world::describe(entity) + " moves with a body but bounds no volume");
        }
        const auto found = rows_.body_rows.find(*body);
        if (found == rows_.body_rows.end()) {
            return Err("collider " + world::describe(entity) + " moves with " + world::describe(*body) +
                       ", which the physics System does not step");
        }
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        Eigen::Vector3d position = Eigen::Vector3d::Zero();
        if (*body != entity) {
            const auto body_pose = world.get<WorldFromLocal>(*body);
            if (!body_pose) {
                return Err("body " + world::describe(*body) + " has no world transform");
            }
            const auto rigid = transformAs<ColliderPose>(body_pose->get().transform);
            if (!rigid) {
                return Err("body " + world::describe(*body) + " is not placed by a rigid transform");
            }
            const Eigen::Matrix3d body_rotation = rigid->get().linear();
            rotation = body_rotation.transpose() * pose.unwrap().linear();
            position = body_rotation.transpose() * (pose.unwrap().translation() - rigid->get().translation());
        }
        if (rows_.link[(2 * found->second)] == particle_link) {
            position -= world.get<BodyInertia>(*body)->get().center;
        }
        const ShapeRow row = shapeRow(collider.shape, rotation, position);
        dynamics.push_back(entity);
        dynamic_body.push_back(static_cast<i32>(found->second));
        dynamic_kind.push_back(row.kind);
        dynamic_material.push_back(materialRow(collider.material));
        dynamic_geometry.insert(dynamic_geometry.end(), row.geometry.begin(), row.geometry.end());
        const auto *hull = std::get_if<geometry::ConvexHullf>(&collider.shape);
        dynamic_hull.push_back(hull != nullptr ? hullNumber(*hull) : -1);
        dynamic_sdf.push_back(sdf_of(collider.shape));
    }

    const bool statics_changed = statics.size() != statics_.size() ||
                                 !std::equal(statics.begin(), statics.end(), statics_.begin(),
                                             [](const StaticKey &a, const StaticKey &b) { return a.same(b); });
    const bool dynamics_changed = dynamics.size() + rows_.static_shapes != rows_.shapes.size() ||
                                  !std::equal(dynamics.begin(), dynamics.end(),
                                              rows_.shapes.begin() + static_cast<std::ptrdiff_t>(rows_.static_shapes));
    if (statics_changed) {
        statics_ = std::move(statics);
        rows_.static_shapes = static_cast<u32>(statics_.size());
        rows_.shapes.clear();
        rows_.shape_body.clear();
        rows_.kind.clear();
        rows_.material.clear();
        rows_.geometry.clear();
        rows_.hull.clear();
        rows_.sdf.clear();
        for (const StaticKey &key : statics_) {
            rows_.shapes.push_back(key.entity);
            rows_.shape_body.push_back(static_body);
            rows_.kind.push_back(key.kind);
            rows_.material.push_back(key.material);
            rows_.geometry.insert(rows_.geometry.end(), key.geometry.begin(), key.geometry.end());
            const auto *hull = std::get_if<geometry::ConvexHullf>(&key.shape);
            rows_.hull.push_back(hull != nullptr ? hullNumber(*hull) : -1);
            rows_.sdf.push_back(sdf_of(key.shape));
        }
        buildStatics();
    }
    const usize statics_count = rows_.static_shapes;
    rows_.shapes.resize(statics_count);
    rows_.shape_body.resize(statics_count);
    rows_.kind.resize(statics_count);
    rows_.material.resize(statics_count);
    rows_.geometry.resize(statics_count * WorldRows::geometry_width);
    rows_.hull.resize(statics_count);
    rows_.sdf.resize(statics_count);
    rows_.shapes.insert(rows_.shapes.end(), dynamics.begin(), dynamics.end());
    rows_.shape_body.insert(rows_.shape_body.end(), dynamic_body.begin(), dynamic_body.end());
    rows_.kind.insert(rows_.kind.end(), dynamic_kind.begin(), dynamic_kind.end());
    rows_.material.insert(rows_.material.end(), dynamic_material.begin(), dynamic_material.end());
    rows_.geometry.insert(rows_.geometry.end(), dynamic_geometry.begin(), dynamic_geometry.end());
    rows_.hull.insert(rows_.hull.end(), dynamic_hull.begin(), dynamic_hull.end());
    rows_.sdf.insert(rows_.sdf.end(), dynamic_sdf.begin(), dynamic_sdf.end());
    structural = structural || statics_changed || dynamics_changed;
    return Ok(unit);
}

void PhysicsSystem::buildStatics() {
    std::vector<f64> boxes;
    std::vector<i32> leaves;
    rows_.triangles.clear();
    rows_.triangle_edges.clear();
    rows_.triangle_owners.clear();
    for (u32 row = 0; row < rows_.static_shapes; ++row) {
        const f64 *geometry = rows_.geometry.data() + (row * WorldRows::geometry_width);
        if (rows_.kind[row] != kind::mesh) {
            const std::array<f64, box_width> box = staticBox(rows_.kind[row], geometry);
            boxes.insert(boxes.end(), box.begin(), box.end());
            leaves.push_back(static_cast<i32>(row));
            continue;
        }
        const Eigen::Matrix3d rotation = rotationOf(geometry + 6);
        const Eigen::Vector3d position(geometry[3], geometry[4], geometry[5]);
        for (const geometry::MeshTriangle<f32> &triangle : surfaceTriangles(statics_[row].shape)) {
            std::array<Eigen::Vector3d, 3> corners;
            for (usize k = 0; k < 3; ++k) {
                corners[k] = (rotation * triangle.corners[k].cast<f64>()) + position;
            }
            const Eigen::Vector3d first = corners[1] - corners[0];
            const Eigen::Vector3d third = corners[2] - corners[0];
            const Eigen::Vector3d normal = first.cross(third);
            const f64 area = normal.norm();
            const f64 length = first.norm();
            const f64 scale = std::max(length, 1.0);
            if (!(area > 1e-12 * scale * scale) || !(length > 0.0)) {
                continue;
            }
            Eigen::Matrix3d frame;
            frame.col(0) = first / length;
            frame.col(2) = normal / area;
            frame.col(1) = frame.col(2).cross(frame.col(0));
            const Eigen::Vector3d size(length, third.dot(frame.col(0)), third.dot(frame.col(1)));
            const std::array<f64, WorldRows::geometry_width> row_geometry = geometryOf(size, corners[0], frame);
            const i32 leaf = -2 - static_cast<i32>(rows_.triangle_owners.size());
            rows_.triangles.insert(rows_.triangles.end(), row_geometry.begin(), row_geometry.end());
            rows_.triangle_edges.push_back(triangle.active_edges);
            rows_.triangle_owners.push_back(static_cast<i32>(row));
            const Eigen::Vector3d low = corners[0].cwiseMin(corners[1]).cwiseMin(corners[2]);
            const Eigen::Vector3d high = corners[0].cwiseMax(corners[1]).cwiseMax(corners[2]);
            boxes.insert(boxes.end(), {low.x(), low.y(), low.z(), high.x(), high.y(), high.z()});
            leaves.push_back(leaf);
        }
    }
    buildStaticTree(boxes, leaves, rows_.tree_bounds, rows_.tree_links);
    rows_.tree_root = {0, leaves.empty() ? 0 : static_cast<i32>((2 * leaves.size()) - 1)};
    ++tables_;
}

Result<Unit, std::string> PhysicsSystem::stepAt(usize tier, f64 time_step) {
    std::unique_ptr<Loaded> &slot = loaded_[tier];
    if (!slot) {
        auto batch = BatchPhysics::load(tiers_[tier].program_id, tiers_[tier].world_file);
        if (!batch) {
            return Err(std::move(batch).unwrap_err());
        }
        auto loaded = std::make_unique<Loaded>();
        loaded->batch = std::move(batch).unwrap();
        const BatchStorage *settings = loaded->batch->find("settings");
        if (settings == nullptr) {
            return Err(tiers_[tier].program_id + " has no settings");
        }
        std::vector<u8> bytes(settings->bytes);
        if (auto read = loaded->batch->read("settings", bytes.data(), bytes.size()); !read) {
            return read;
        }
        loaded->settings = decode(bytes, loaded->batch->real());
        auto gravity = loaded->batch->read<u8>("gravity");
        if (!gravity || gravity.unwrap().size() != 3 * realBytes(loaded->batch->real())) {
            return Err(tiers_[tier].program_id + " has no gravity of one world");
        }
        loaded->gravity = decode(gravity.unwrap(), loaded->batch->real());
        slot = std::move(loaded);
    }
    Loaded &step = *slot;
    if (auto uploaded = upload(step, tier, time_step); !uploaded) {
        return uploaded;
    }
    if (auto ran = step.batch->step(); !ran) {
        return ran;
    }
    auto counts = step.batch->read<u32>("pair_counts");
    if (!counts) {
        return Err(std::move(counts).unwrap_err());
    }
    pairs_found_ = counts.unwrap().at(1);
    auto found = step.batch->read<u32>("contact_found");
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    sdf_pairs_found_ = found.unwrap().at(0);
    const VernonDataType real = step.batch->real();
    const usize n = rows_.bodyCount();
    if (pairs_found_ > tiers_[tier].pairs || sdf_pairs_found_ > tiers_[tier].sdf_pairs) {
        // The step dropped pairs, so it is redone from the host's rows; the device's state is no longer the shadow's.
        for (const char *name : {"state.q", "state.v", "state.rest", "state.asleep", "tree_state.q", "tree_state.v"}) {
            step.shadow.erase(name);
        }
        return Ok(unit);
    }
    if (!trees_.empty()) {
        const TreeLayout &layout = tiers_[tier].articulations;
        const usize rows = layout.rowCount();
        auto q = step.fetch("tree_state.q", rows, layout.configs * realBytes(real));
        auto v = step.fetch("tree_state.v", rows, layout.dofs * realBytes(real));
        auto applied = step.fetch("dynamics.applied", rows, layout.dofs * realBytes(real));
        if (!q || !v || !applied) {
            return Err(std::string("cannot read the physics step's articulation state back"));
        }
        const std::vector<f64> configurations = decode(q.unwrap(), real);
        const std::vector<f64> velocities = decode(v.unwrap(), real);
        const std::vector<f64> forces = decode(applied.unwrap(), real);
        for (auto &[root, tree] : trees_) {
            const usize row = *tree_rows_[tier].row(root);
            const auto slice = [&](const std::vector<f64> &values, usize stride, usize count) {
                const auto first = values.begin() + static_cast<std::ptrdiff_t>(row * stride);
                return std::vector<f64>(first, first + static_cast<std::ptrdiff_t>(count));
            };
            tree.q = slice(configurations, layout.configs, tree.row.configs);
            tree.v = slice(velocities, layout.dofs, tree.row.dofs);
            tree.applied = slice(forces, layout.dofs, tree.row.dofs);
        }
    }
    tier_ = tier;
    auto q = step.fetch("state.q", n, WorldRows::q_width * realBytes(real));
    auto v = step.fetch("state.v", n, WorldRows::v_width * realBytes(real));
    auto rest = step.fetch("state.rest", n, realBytes(real));
    auto asleep = step.fetch("state.asleep", n, sizeof(i32));
    if (!q || !v || !rest || !asleep) {
        return Err(std::string("cannot read the physics step's state back"));
    }
    rows_.q = decode(q.unwrap(), real);
    rows_.v = decode(v.unwrap(), real);
    rows_.rest = decode(rest.unwrap(), real);
    std::memcpy(rows_.asleep.data(), asleep.unwrap().data(), n * sizeof(i32));
    auto stats = step.batch->read<i32>("stats");
    if (!stats) {
        return Err(std::move(stats).unwrap_err());
    }
    stats_ = std::move(stats).unwrap();
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::upload(Loaded &step, usize tier, f64 time_step) {
    const VernonDataType real = step.batch->real();
    const usize r = realBytes(real);
    const TreeRows &trees = tree_rows_[tier];
    for (const auto &[root, tree] : trees_) {
        const i32 row = static_cast<i32>(*trees.row(root));
        for (u32 link = 0; link < tree.row.linkCount(); ++link) {
            rows_.link[2 * rows_.body_rows.at(tree.row.entities[link])] = row;
        }
    }
    const u32 substeps = std::max(step.batch->substeps(), 1U);
    step.settings[set_step] = time_step / substeps;
    step.settings[set_frame_step] = time_step;
    step.settings[set_sleep_time] = options_.rest_time;
    step.settings[set_sleep_speed] = options_.still_speed;
    step.settings[set_sleep_spin] = options_.still_spin;
    const std::vector<u8> settings = encode(step.settings, real);
    const usize n = rows_.bodyCount();
    const usize m = rows_.shapeCount();
    const std::vector<i32> zeros_n(n, 0);
    const std::vector<i32> ones_n(n, 1);
    const std::vector<i32> zeros_m(m, 0);
    const std::vector<i32> ones_m(m, 1);
    std::vector<i32> filters(2 * m);
    for (usize row = 0; row < m; ++row) {
        const i32 body = rows_.shape_body[row];
        const bool link = body >= 0 && rows_.link[2 * static_cast<usize>(body)] >= 0;
        filters[2 * row] = link ? link_group : 1;
        filters[(2 * row) + 1] = link ? ~link_group : -1;
    }
    const std::pair<const char *, std::pair<std::vector<u8>, usize>> columns[] = {
        {"settings", {settings, settings.size()}},
        {"state.q", {encode(rows_.q, real), WorldRows::q_width * r}},
        {"state.v", {encode(rows_.v, real), WorldRows::v_width * r}},
        {"state.rest", {encode(rows_.rest, real), r}},
        {"state.asleep", {bytesOf(rows_.asleep), sizeof(i32)}},
        {"model.inertia", {encode(rows_.inertia, real), WorldRows::inertia_width * r}},
        {"model.wrench", {encode(rows_.wrench, real), 6 * r}},
        {"model.world", {bytesOf(zeros_n), sizeof(i32)}},
        {"model.active", {bytesOf(ones_n), sizeof(i32)}},
        {"model.link", {bytesOf(rows_.link), 2 * sizeof(i32)}},
        {"shapes.body", {bytesOf(rows_.shape_body), sizeof(i32)}},
        {"shapes.kind", {bytesOf(rows_.kind), sizeof(i32)}},
        {"shapes.material", {bytesOf(rows_.material), sizeof(i32)}},
        {"shapes.filter", {bytesOf(filters), 2 * sizeof(i32)}},
        {"shapes.geometry", {encode(rows_.geometry, real), WorldRows::geometry_width * r}},
        {"shapes.hull", {bytesOf(rows_.hull), sizeof(i32)}},
        {"shapes.sdf", {bytesOf(rows_.sdf), sizeof(i32)}},
        {"shapes.world", {bytesOf(zeros_m), sizeof(i32)}},
        {"shapes.active", {bytesOf(ones_m), sizeof(i32)}},
    };
    for (const auto &[name, column] : columns) {
        if (auto synced = step.sync(name, column.first, column.second); !synced) {
            return Err(std::string(name) + ": " + std::move(synced).unwrap_err());
        }
    }
    if (auto synced = uploadTrees(step, tier); !synced) {
        return synced;
    }

    if (step.tables != tables_) {
        const auto padded = [](std::vector<f64> values, usize width, f64 fill = 0.0) {
            if (values.empty()) {
                values.assign(width, fill);
            }
            return values;
        };
        const auto padded_i32 = [](std::vector<i32> values, usize width, i32 fill) {
            if (values.empty()) {
                values.assign(width, fill);
            }
            return values;
        };
        const std::vector<f64> materials = padded(rows_.materials, material_fields);
        const std::vector<i32> ranges = padded_i32(rows_.hull_ranges, hull_range_width, 0);
        const std::vector<f64> points = padded(rows_.hull_points, 3);
        const std::vector<i32> facets = padded_i32(rows_.hull_facets, face_corners, -1);
        const std::vector<i32> facet_counts = padded_i32(rows_.hull_counts, 1, 0);
        const std::vector<f64> normals = padded(rows_.hull_normals, 3);
        const std::vector<f64> triangles = padded(rows_.triangles, WorldRows::geometry_width);
        const std::vector<i32> edges = padded_i32(rows_.triangle_edges, 1, 0);
        const std::vector<i32> owners = padded_i32(rows_.triangle_owners, 1, 0);
        const std::vector<f64> sdf_frames = padded(rows_.sdf_frames, sdf_frame_width);
        const std::vector<i32> sdf_ranges = padded_i32(rows_.sdf_ranges, sdf_range_width, 0);
        const std::vector<f64> sdf_samples = padded(rows_.sdf_samples, 1);
        const std::vector<i32> sdf_index = padded_i32(rows_.sdf_index, 1, -1);
        const std::vector<f64> sdf_points = padded(rows_.sdf_points, 3);
        const std::vector<f64> sdf_chunks = padded(rows_.sdf_chunks, 4);
        const std::vector<i32> roots(rows_.tree_root.begin(), rows_.tree_root.end());
        const std::tuple<const char *, usize, std::vector<u8>> tables[] = {
            {"materials", materials.size() / material_fields, encode(materials, real)},
            {"hulls.ranges", ranges.size() / hull_range_width, bytesOf(ranges)},
            {"hulls.points", points.size() / 3, encode(points, real)},
            {"hulls.facets", facets.size() / face_corners, bytesOf(facets)},
            {"hulls.counts", facet_counts.size(), bytesOf(facet_counts)},
            {"hulls.normals", normals.size() / 3, encode(normals, real)},
            {"sdfs.frames", sdf_frames.size() / sdf_frame_width, encode(sdf_frames, real)},
            {"sdfs.ranges", sdf_ranges.size() / sdf_range_width, bytesOf(sdf_ranges)},
            {"sdfs.samples", sdf_samples.size(), encode(sdf_samples, real)},
            {"sdfs.index", sdf_index.size(), bytesOf(sdf_index)},
            {"sdfs.points", sdf_points.size() / 3, encode(sdf_points, real)},
            {"sdfs.chunks", sdf_chunks.size() / 4, encode(sdf_chunks, real)},
            {"surfaces.geometry", triangles.size() / WorldRows::geometry_width, encode(triangles, real)},
            {"surfaces.edges", edges.size(), bytesOf(edges)},
            {"tree.bounds", rows_.tree_bounds.size() / box_width, encodeBoxes(rows_.tree_bounds, real)},
            {"tree.links", rows_.tree_links.size() / 2, bytesOf(rows_.tree_links)},
            {"tree.roots", 1, bytesOf(roots)},
            {"tree.owners", owners.size(), bytesOf(owners)},
        };
        for (const auto &[name, rows, bytes] : tables) {
            if (auto replaced = step.replace(name, rows, bytes); !replaced) {
                return Err(std::string(name) + ": " + std::move(replaced).unwrap_err());
            }
        }
        step.tables = tables_;
    }

    // The System promotes no solids, so the world file's empty solid table stands and one group of tets suffices.
    const std::array<u32, 4> values{static_cast<u32>(n), static_cast<u32>(m),
                                    std::max((static_cast<u32>(n) + body_lanes - 1) / body_lanes, 1U), 1U};
    if (!step.values || *step.values != values) {
        const char *names[] = {"body_rows", "shape_rows", "body_groups", "tet_groups"};
        for (usize i = 0; i < values.size(); ++i) {
            if (auto set = step.batch->setValue(names[i], values[i]); !set) {
                return set;
            }
        }
        step.values = values;
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::uploadTrees(Loaded &step, usize tier) {
    const VernonDataType real = step.batch->real();
    const usize r = realBytes(real);
    const TreeRows &trees = tree_rows_[tier];
    const TreeLayout &layout = trees.layout();
    const usize rows = layout.rowCount();
    const usize links = layout.links;
    const usize dofs = layout.dofs;
    const usize configs = layout.configs;
    std::vector<i32> sizes(rows * tree::size_fields, 0);
    std::vector<i32> joints(rows * links * tree::joint_fields, 0);
    std::vector<f64> frames(rows * links * tree::frame_fields, 0.0);
    for (usize at = 6; at < frames.size(); at += tree::frame_fields) {
        frames[at] = 1.0;
    }
    std::vector<i32> spans(rows * links, 0);
    std::vector<i32> dof_links(rows * dofs, 0);
    std::vector<i32> link_rows(rows * links, -1);
    std::vector<f64> inertia(rows * links * tree::inertia_fields, 0.0);
    std::vector<f64> dof_parameters(rows * dofs * tree::dof_fields, 0.0);
    std::vector<f64> actuators(rows * dofs * tree::act_fields, 0.0);
    std::vector<f64> gravity(rows * 3, 0.0);
    for (usize row = 0; row < rows; ++row) {
        std::copy(step.gravity.begin(), step.gravity.end(), gravity.begin() + static_cast<std::ptrdiff_t>(row * 3));
    }
    std::vector<f64> q(rows * configs, 0.0);
    std::vector<f64> v(rows * dofs, 0.0);
    std::vector<f64> force(rows * dofs, 0.0);
    std::vector<f64> command(rows * dofs, 0.0);
    std::vector<f64> wrench(rows * links * 6, 0.0);
    const auto place = [](const auto &values, auto &column, usize row, usize stride) {
        std::copy(values.begin(), values.end(), column.begin() + static_cast<std::ptrdiff_t>(row * stride));
    };
    for (const auto &[root, tree] : trees_) {
        const usize row = *trees.row(root);
        const TreeRow &packed = tree.row;
        sizes[(row * tree::size_fields) + tree::size_links] = static_cast<i32>(packed.linkCount());
        sizes[(row * tree::size_fields) + tree::size_dofs] = static_cast<i32>(packed.dofs);
        sizes[(row * tree::size_fields) + tree::size_configs] = static_cast<i32>(packed.configs);
        place(packed.joints, joints, row, links * tree::joint_fields);
        place(packed.frames, frames, row, links * tree::frame_fields);
        place(packed.spans, spans, row, links);
        place(packed.dof_links, dof_links, row, dofs);
        place(packed.inertia, inertia, row, links * tree::inertia_fields);
        place(packed.dof_parameters, dof_parameters, row, dofs * tree::dof_fields);
        place(packed.actuators, actuators, row, dofs * tree::act_fields);
        place(tree.q, q, row, configs);
        place(tree.v, v, row, dofs);
        place(tree.force, force, row, dofs);
        place(packed.command, command, row, dofs);
        place(tree.wrench, wrench, row, links * 6);
        for (u32 link = 0; link < packed.linkCount(); ++link) {
            link_rows[(row * links) + link] = static_cast<i32>(rows_.body_rows.at(packed.entities[link]));
        }
    }
    const std::pair<const char *, std::pair<std::vector<u8>, usize>> columns[] = {
        {"topology.sizes", {bytesOf(sizes), tree::size_fields * sizeof(i32)}},
        {"topology.joints", {bytesOf(joints), links * tree::joint_fields * sizeof(i32)}},
        {"topology.frames", {encode(frames, real), links * tree::frame_fields * r}},
        {"topology.spans", {bytesOf(spans), links * sizeof(i32)}},
        {"topology.dof_links", {bytesOf(dof_links), dofs * sizeof(i32)}},
        {"parameters.inertia", {encode(inertia, real), links * tree::inertia_fields * r}},
        {"parameters.dofs", {encode(dof_parameters, real), dofs * tree::dof_fields * r}},
        {"parameters.actuators", {encode(actuators, real), dofs * tree::act_fields * r}},
        {"parameters.gravity", {encode(gravity, real), 3 * r}},
        {"tree_state.q", {encode(q, real), configs * r}},
        {"tree_state.v", {encode(v, real), dofs * r}},
        {"control.force", {encode(force, real), dofs * r}},
        {"control.command", {encode(command, real), dofs * r}},
        {"control.wrench", {encode(wrench, real), links * 6 * r}},
        {"link_rows", {bytesOf(link_rows), links * sizeof(i32)}},
    };
    for (const auto &[name, column] : columns) {
        if (auto synced = step.sync(name, column.first, column.second); !synced) {
            return Err(std::string(name) + ": " + std::move(synced).unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::store(Context &world) {
    for (u32 row = 0; row < rows_.bodyCount(); ++row) {
        if (rows_.link[2 * row] >= 0) {
            continue;
        }
        const f64 *q = rows_.q.data() + (row * WorldRows::q_width);
        const f64 *v = rows_.v.data() + (row * WorldRows::v_width);
        const Written &last = written_[row];
        if (repacked_[row] == 0 && last.known && std::equal(last.stepped_q.begin(), last.stepped_q.end(), q) &&
            std::equal(last.stepped_v.begin(), last.stepped_v.end(), v) && last.stepped_rest == rows_.rest[row]) {
            continue;
        }
        const world::Entity entity = rows_.bodies[row];
        auto cast = world.cast<FreeBody>(entity);
        if (!cast) {
            return Err("body " + world::describe(entity) + " " + std::move(cast).unwrap_err());
        }
        const bool rigid = cast.unwrap().rigid();
        const Eigen::Vector3d center = cast.unwrap().inertia().center;
        const ColliderPose &current = cast.unwrap().worldFromBody();
        // A quaternion packed from the current rotation keeps it exactly rather than rounding it again.
        const std::array<f64, 4> was = quaternionOf(current.linear());
        auto rotation = std::equal(was.begin(), was.end(), q)
                            ? Result<utils::Rotation<f64, 3>, utils::TransformError>(Ok(current.rotation()))
                            : utils::Rotation<f64, 3>::nearest(rotationOf(q));
        if (!rotation) {
            return Err("body " + world::describe(entity) + " turned to no rotation");
        }
        const Eigen::Vector3d at(q[4], q[5], q[6]);
        const Eigen::Vector3d origin = rigid ? at : Eigen::Vector3d(at - (rotation.unwrap().matrix() * center));
        auto pose = ColliderPose::from(rotation.unwrap(), origin);
        if (!pose) {
            return Err("body " + world::describe(entity) + " moved to a position that is not finite");
        }
        if (current.linear() != pose.unwrap().linear() || current.translation() != pose.unwrap().translation()) {
            if (auto placed = world.set(entity, ParentFromLocal{world::Entity{}, pose.unwrap()}); !placed) {
                return placed;
            }
        }
        const Eigen::Vector3d spin(v[0], v[1], v[2]);
        const Eigen::Vector3d velocity(v[3], v[4], v[5]);
        if (rigid) {
            const Eigen::Vector3d linear = velocity + spin.cross(pose.unwrap().linear() * center);
            const RigidMotion &motion = world.get<RigidMotion>(entity)->get();
            if (motion.angular_velocity != spin || motion.linear_velocity != linear || !motion.torque.isZero(0.0) ||
                !motion.force.isZero(0.0)) {
                RigidMotion &written = world.write<RigidMotion>(entity)->get();
                written.angular_velocity = spin;
                written.linear_velocity = linear;
                written.torque.setZero();
                written.force.setZero();
            }
        } else {
            const PointMotion &motion = world.get<PointMotion>(entity)->get();
            if (motion.velocity != velocity || !motion.force.isZero(0.0)) {
                PointMotion &written = world.write<PointMotion>(entity)->get();
                written.velocity = velocity;
                written.force.setZero();
            }
        }
        const auto rest = world.get<Rest>(entity);
        if (!rest || rest->get().still_for != rows_.rest[row]) {
            if (auto rested = world.set(entity, Rest{rows_.rest[row]}); !rested) {
                return rested;
            }
        }
        auto stored = world.cast<FreeBody>(entity);
        if (!stored) {
            return Err("body " + world::describe(entity) + " " + std::move(stored).unwrap_err());
        }
        const Packed packed = pack(stored.unwrap());
        Written &written = written_[row];
        written = Written{true, packed.q, packed.v};
        std::copy_n(q, WorldRows::q_width, written.stepped_q.begin());
        std::copy_n(v, WorldRows::v_width, written.stepped_v.begin());
        written.stepped_rest = rows_.rest[row];
        // The forces are cleared, so a row left unpacked next step pushes with none.
        put(rows_.wrench, row, packed.wrench);
    }
    return storeTrees(world);
}

Result<Unit, std::string> PhysicsSystem::storeTrees(Context &world) {
    for (auto &[root, tree] : trees_) {
        const Articulation &current = world.get<Articulation>(root)->get();
        auto [q, v] = tree.row.modelState(tree.q, tree.v, current.q);
        const bool moved = q != current.q;
        if (moved || v != current.v || !current.tau.isZero(0.0)) {
            Articulation &written = world.write<Articulation>(root)->get();
            written.q = std::move(q);
            written.v = std::move(v);
            written.tau.setZero();
        }
        if (moved) {
            if (auto posed = poseLinks(world, root); !posed) {
                return posed;
            }
        }
        for (const TreeRow::Link &link : tree.row.links) {
            if (!link.actuator.valid()) {
                continue;
            }
            const f64 force = link.gear != 0.0 ? tree.applied[link.dof] / link.gear : 0.0;
            if (world.get<Actuator>(link.actuator)->get().force != force) {
                world.write<Actuator>(link.actuator)->get().force = force;
            }
        }
        const Articulation &stored = world.get<Articulation>(root)->get();
        tree.known = true;
        tree.written_q = stored.q;
        tree.written_v = stored.v;
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::findDeformables(Context &world, f64 time_step, bool repacked) {
    std::vector<std::pair<world::Entity, const Deformable *>> found;
    world.each<Deformable>(
        [&](world::Entity entity, const Deformable &deformable) { found.emplace_back(entity, &deformable); });
    std::sort(found.begin(), found.end(), [](const auto &a, const auto &b) { return before(a.first, b.first); });
    const std::string suffix = options_.device == PhysicsDevice::Cpu ? "_f64.world.json" : "_f32.world.json";
    std::vector<std::unique_ptr<Coupled>> kept;
    for (const auto &[entity, deformable] : found) {
        const std::string described = "deformable " + world::describe(entity);
        std::unique_ptr<Coupled> coupled;
        for (std::unique_ptr<Coupled> &known : deformables_) {
            if (known != nullptr && known->entity == entity && known->asset == deformable->asset) {
                coupled = std::move(known);
                break;
            }
        }
        if (coupled == nullptr) {
            auto step = DeformableStep::load(options_.deformable_files / (deformable->asset + suffix));
            if (!step) {
                return Err(described + ": " + std::move(step).unwrap_err());
            }
            coupled = std::make_unique<Coupled>();
            coupled->entity = entity;
            coupled->asset = deformable->asset;
            coupled->step = std::move(step).unwrap();
            if (const auto placed = world.get<WorldFromLocal>(entity)) {
                const auto rigid = transformAs<ColliderPose>(placed->get().transform);
                if (!rigid) {
                    return Err(described + " is not placed by a rigid transform");
                }
                if (auto moved = coupled->step->place(rigid->get()); !moved) {
                    return Err(described + ": " + std::move(moved).unwrap_err());
                }
            }
            auto positions = coupled->step->positions();
            if (!positions) {
                return Err(described + ": " + std::move(positions).unwrap_err());
            }
            coupled->low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::max());
            coupled->high = -coupled->low;
            for (const Eigen::Vector3d &point : positions.unwrap()) {
                coupled->low = coupled->low.cwiseMin(point);
                coupled->high = coupled->high.cwiseMax(point);
            }
        }
        if (auto selected = selectColliders(world, *coupled, time_step, repacked); !selected) {
            return Err(described + ": " + std::move(selected).unwrap_err());
        }
        kept.push_back(std::move(coupled));
    }
    deformables_ = std::move(kept);
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::selectColliders(Context &world, Coupled &coupled, f64 time_step,
                                                         bool repacked) {
    DeformableStep &step = *coupled.step;
    const ColliderCapacity &capacity = step.capacity();
    if (repacked) {
        coupled.meshes.clear();
    }
    // A particle meets what lies within the query radius of where a substep starts, and moves at most its speed.
    const Eigen::Vector3d reach = Eigen::Vector3d::Constant(step.query() + (coupled.speed * time_step));
    const Eigen::Vector3d low = coupled.low - reach;
    const Eigen::Vector3d high = coupled.high + reach;
    const Eigen::Vector3d center = (low + high) / 2.0;
    const Eigen::Vector3d half = (high - low) / 2.0;
    struct Candidate {
        f64 distance{};
        u32 row{};
        i32 body{};
        const Coupled::Mesh *mesh{};
    };
    std::vector<Candidate> candidates;
    coupled.ground = none;
    f64 ground_gap = std::numeric_limits<f64>::infinity();
    for (u32 row = 0; row < rows_.shapeCount(); ++row) {
        const i32 kind = rows_.kind[row];
        const i32 body = rows_.shape_body[row];
        if (kind == kind::sdf) {
            continue;
        }
        const BodyPose pose = bodyPose(world, body);
        const auto placed =
            placedGeometry(pose, rows_.geometry.data() + (static_cast<usize>(row) * WorldRows::geometry_width));
        const Eigen::Vector3d origin(placed[3], placed[4], placed[5]);
        if (kind == kind::plane) {
            // The deformables have one ground: the plane nearest the lowest point of their box along its normal.
            const Eigen::Vector3d normal = rotationOf(placed.data() + 6).col(2);
            const f64 offset = normal.dot(origin);
            const f64 gap = std::abs(normal.dot(center) - normal.cwiseAbs().dot(half) - offset);
            if (gap < ground_gap) {
                ground_gap = gap;
                coupled.ground = DeformableGround{normal, offset};
            }
            continue;
        }
        if (capacity.colliders == 0) {
            continue;
        }
        if (kind != kind::mesh) {
            const std::array<f64, box_width> box = staticBox(kind, placed.data());
            f64 margin = 0.0;
            if (body >= 0) {
                // A moving shape sweeps at most its points' speed over the step.
                const f64 *v = rows_.v.data() + (static_cast<usize>(body) * WorldRows::v_width);
                const Eigen::Vector3d spin(v[0], v[1], v[2]);
                const Eigen::Vector3d linear(v[3], v[4], v[5]);
                const f64 arm =
                    (origin - Eigen::Vector3d(pose[4], pose[5], pose[6])).norm() +
                    (Eigen::Vector3d(box[3], box[4], box[5]) - Eigen::Vector3d(box[0], box[1], box[2])).norm();
                margin = (linear.norm() + spin.norm() * arm) * time_step;
            }
            bool apart = false;
            for (usize k = 0; k < 3; ++k) {
                apart = apart || box[k] - margin > high[static_cast<Eigen::Index>(k)] ||
                        box[3 + k] + margin < low[static_cast<Eigen::Index>(k)];
            }
            if (apart) {
                continue;
            }
        }
        const world::Entity entity = rows_.shapes[row];
        const auto collider = world.get<Collider>(entity);
        if (!collider) {
            return Err("shape row " + std::to_string(row) + " has no collider");
        }
        auto cached = coupled.meshes.find(entity);
        if (kind == kind::mesh) {
            // A surface's mesh holds its triangles near the deformable, kept while the deformable stays in its region.
            const auto [near_low, near_high] = boxInShape(placed.data(), low, high);
            if (cached == coupled.meshes.end() || (near_low.array() < cached->second.low.array()).any() ||
                (near_high.array() > cached->second.high.array()).any()) {
                const Eigen::Vector3d grown = half.cwiseMax(reach);
                const auto [region_low, region_high] = boxInShape(placed.data(), low - grown, high + grown);
                auto mesh = colliderMesh(collider->get().shape, geometry::AxisAlignedBound3d(region_low, region_high));
                if (!mesh) {
                    return Err(std::move(mesh).unwrap_err());
                }
                cached = coupled.meshes
                             .insert_or_assign(entity, Coupled::Mesh{std::move(mesh).unwrap(), region_low, region_high,
                                                                     ++coupled.versions})
                             .first;
            }
            if (cached->second.mesh.triangles.empty()) {
                continue;
            }
        } else if (cached == coupled.meshes.end()) {
            auto mesh = colliderMesh(collider->get().shape);
            if (!mesh) {
                return Err(std::move(mesh).unwrap_err());
            }
            cached = coupled.meshes.emplace(entity, Coupled::Mesh{std::move(mesh).unwrap(), {}, {}, ++coupled.versions})
                         .first;
        }
        candidates.push_back(Candidate{(origin - center).squaredNorm(), row, body, &cached->second});
    }
    // The nearest colliders take the capacity; one that does not fit is left out.
    std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
        return a.distance != b.distance ? a.distance < b.distance : a.row < b.row;
    });
    std::vector<Candidate> chosen;
    std::vector<i32> responding;
    usize vertices = 0;
    usize triangles = 0;
    for (const Candidate &candidate : candidates) {
        if (chosen.size() == capacity.colliders) {
            break;
        }
        const bool joins = step.reacting() && candidate.body >= 0 &&
                           std::find(responding.begin(), responding.end(), candidate.body) == responding.end();
        const ColliderMesh &mesh = candidate.mesh->mesh;
        if ((joins && responding.size() == capacity.bodies) || vertices + mesh.vertices.size() > capacity.vertices ||
            triangles + mesh.triangles.size() > capacity.triangles) {
            continue;
        }
        if (joins) {
            responding.push_back(candidate.body);
        }
        vertices += mesh.vertices.size();
        triangles += mesh.triangles.size();
        chosen.push_back(candidate);
    }
    std::sort(chosen.begin(), chosen.end(), [](const Candidate &a, const Candidate &b) { return a.row < b.row; });
    std::vector<std::pair<u32, u64>> built;
    for (const Candidate &candidate : chosen) {
        built.emplace_back(candidate.row, candidate.mesh->version);
    }
    // A new deformable's cooked tables are empty, as an empty selection's are.
    if (built == coupled.built) {
        return Ok(unit);
    }
    std::vector<const ColliderMesh *> meshes;
    std::vector<i32> body_rows;
    coupled.shapes.clear();
    coupled.bodies.clear();
    for (u32 c = 0; c < chosen.size(); ++c) {
        meshes.push_back(&chosen[c].mesh->mesh);
        coupled.shapes.push_back(chosen[c].row);
        if (!step.reacting() || chosen[c].body < 0) {
            continue;
        }
        const auto at = std::find(body_rows.begin(), body_rows.end(), chosen[c].body);
        if (at == body_rows.end()) {
            body_rows.push_back(chosen[c].body);
            coupled.bodies.push_back({c});
        } else {
            coupled.bodies[static_cast<usize>(at - body_rows.begin())].push_back(c);
        }
    }
    auto tables = colliderTables(meshes, coupled.bodies, capacity);
    if (!tables) {
        return Err(std::move(tables).unwrap_err());
    }
    if (auto written = step.setColliders(tables.unwrap()); !written) {
        return written;
    }
    coupled.built = std::move(built);
    return Ok(unit);
}

PhysicsSystem::BodyPose PhysicsSystem::bodyPose(Context &world, i32 body) const {
    if (body < 0) {
        return {1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    }
    const usize row = static_cast<usize>(body);
    BodyPose pose{};
    std::copy_n(rows_.q.begin() + static_cast<std::ptrdiff_t>(row * WorldRows::q_width), WorldRows::q_width,
                pose.begin());
    if (rows_.link[2 * row] < 0) {
        return pose;
    }
    // A link proxy's row holds where its link was a substep ago, so a link's pose comes from its articulation's state.
    const world::Entity entity = rows_.bodies[row];
    for (const auto &[root, tree] : trees_) {
        for (u32 link = 0; link < tree.row.linkCount(); ++link) {
            if (tree.row.entities[link] != entity) {
                continue;
            }
            const Articulation &articulation = world.get<Articulation>(root)->get();
            const Eigen::VectorXd q = tree.row.modelState(tree.q, tree.v, articulation.q).first;
            const kinematics::JointPose placed =
                tree.base * articulation.model->kinematicGraph().basePoses(q)[tree.row.links[link].bone];
            const std::array<f64, 4> turn = quaternionOf(placed.linear());
            std::copy(turn.begin(), turn.end(), pose.begin());
            pose[4] = placed.translation().x();
            pose[5] = placed.translation().y();
            pose[6] = placed.translation().z();
            return pose;
        }
    }
    return pose;
}

std::vector<std::vector<PhysicsSystem::BodyPose>> PhysicsSystem::deformableStarts(Context &world) const {
    std::vector<std::vector<BodyPose>> starts;
    for (const std::unique_ptr<Coupled> &coupled : deformables_) {
        std::vector<BodyPose> &poses = starts.emplace_back();
        for (const u32 shape : coupled->shapes) {
            poses.push_back(bodyPose(world, rows_.shape_body[shape]));
        }
    }
    return starts;
}

Result<Unit, std::string> PhysicsSystem::stepDeformables(Context &world, f64 time_step,
                                                         const std::vector<std::vector<BodyPose>> &starts) {
    for (auto &[root, tree] : trees_) {
        tree.wrench.clear();
    }
    for (usize d = 0; d < deformables_.size(); ++d) {
        Coupled &coupled = *deformables_[d];
        DeformableStep &step = *coupled.step;
        const std::string described = "deformable " + world::describe(coupled.entity);
        const auto geometry = [&](u32 collider) {
            return rows_.geometry.data() + (static_cast<usize>(coupled.shapes[collider]) * WorldRows::geometry_width);
        };
        const auto body_of = [&](u32 collider) { return rows_.shape_body[coupled.shapes[collider]]; };
        std::vector<BodyPose> ends;
        std::vector<ColliderMotion> motion;
        for (u32 c = 0; c < coupled.shapes.size(); ++c) {
            ends.push_back(bodyPose(world, body_of(c)));
            motion.push_back(motionBetween(starts[d][c], ends[c], geometry(c), time_step));
        }
        // Each responding body's row where the step starts (coupling.py `load_bodies`).
        std::vector<RespondingBody> responding(coupled.bodies.size());
        for (usize g = 0; g < responding.size(); ++g) {
            const u32 first = coupled.bodies[g].front();
            const i32 body = body_of(first);
            if (body < 0) {
                continue;
            }
            const usize b = static_cast<usize>(body);
            const f64 *props = rows_.inertia.data() + (b * WorldRows::inertia_width);
            const Eigen::Vector3d local_center(props[1], props[2], props[3]);
            const Eigen::Matrix3d from = turnOf(starts[d][first].data()).toRotationMatrix();
            const Eigen::Matrix3d to = turnOf(ends[first].data()).toRotationMatrix();
            const BodyPose &start = starts[d][first];
            const BodyPose &end = ends[first];
            RespondingBody &row = responding[g];
            row.center = Eigen::Vector3d(start[4], start[5], start[6]) + from * local_center;
            const Eigen::Vector3d finish = Eigen::Vector3d(end[4], end[5], end[6]) + to * local_center;
            row.linear = (finish - row.center) / time_step;
            const i32 link = rows_.link[2 * b];
            if (link < 0) {
                row.inverse_mass = 1.0 / props[0];
                if (link != particle_link) {
                    row.inverse_inertia = (from * localInertia(props) * from.transpose()).inverse();
                }
            }
        }
        if (auto stepped = step.step(time_step, motion, responding, coupled.ground); !stepped) {
            return Err(described + ": " + std::move(stepped).unwrap_err());
        }
        auto positions = step.positions();
        auto velocities = step.velocities();
        auto reactions = step.reactions();
        auto responded = step.respondingBodies();
        auto finals = step.ends();
        if (!positions || !velocities || !reactions || !responded || !finals) {
            return Err(described + ": cannot read its step back");
        }
        coupled.low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::max());
        coupled.high = -coupled.low;
        coupled.speed = 0.0;
        for (usize p = 0; p < positions.unwrap().size(); ++p) {
            coupled.low = coupled.low.cwiseMin(positions.unwrap()[p]);
            coupled.high = coupled.high.cwiseMax(positions.unwrap()[p]);
            coupled.speed = std::max(coupled.speed, velocities.unwrap()[p].norm());
        }
        for (usize g = 0; g < responding.size(); ++g) {
            const std::vector<u32> &members = coupled.bodies[g];
            const i32 body = body_of(members.front());
            if (body < 0) {
                continue;
            }
            const usize b = static_cast<usize>(body);
            const f64 *props = rows_.inertia.data() + (b * WorldRows::inertia_width);
            const Eigen::Vector3d local_center(props[1], props[2], props[3]);
            const i32 link = rows_.link[2 * b];
            if (link >= 0) {
                // A link takes its colliders' impulses about its center of mass where the step ends as its wrench
                // over the next step, since its joints share them (coupling.py `apply_link_reactions`).
                const BodyPose &end = ends[members.front()];
                const Eigen::Vector3d center =
                    Eigen::Vector3d(end[4], end[5], end[6]) + turnOf(end.data()).toRotationMatrix() * local_center;
                Eigen::Matrix<f64, 6, 1> total = Eigen::Matrix<f64, 6, 1>::Zero();
                for (const u32 member : members) {
                    const Eigen::Matrix<f64, 6, 1> &impulse = reactions.unwrap()[member];
                    const Eigen::Vector3d force = impulse.tail<3>();
                    total.head<3>() += impulse.head<3>() + (finals.unwrap()[member].origin - center).cross(force);
                    total.tail<3>() += force;
                }
                total /= time_step;
                const world::Entity entity = rows_.bodies[b];
                for (auto &[root, tree] : trees_) {
                    for (u32 at = 0; at < tree.row.linkCount(); ++at) {
                        if (tree.row.entities[at] != entity) {
                            continue;
                        }
                        tree.wrench.resize(static_cast<usize>(tree.row.linkCount()) * 6, 0.0);
                        for (Eigen::Index k = 0; k < 6; ++k) {
                            tree.wrench[(at * 6) + static_cast<usize>(k)] += total[k];
                        }
                    }
                }
                continue;
            }
            // A free body takes the pose its first collider ended the step at and the change of velocity its row
            // took up, and wakes while it took any (coupling.py `apply_reactions`).
            const RespondingBody &row = responded.unwrap()[g];
            const ColliderMotion &final_frame = finals.unwrap()[members.front()];
            const f64 *shape = geometry(members.front());
            f64 *q = rows_.q.data() + (b * WorldRows::q_width);
            f64 *v = rows_.v.data() + (b * WorldRows::v_width);
            const Eigen::Quaterniond was = turnOf(q);
            Eigen::Quaterniond turned = was;
            if (link != particle_link) {
                const Eigen::Quaterniond undo(shape[6], -shape[7], -shape[8], -shape[9]);
                turned = (Eigen::Quaterniond(final_frame.rotation) * undo).normalized();
                if (turned.coeffs().dot(was.coeffs()) < 0.0) {
                    turned.coeffs() = -turned.coeffs();
                }
            }
            const Eigen::Matrix3d rotation = turned.toRotationMatrix();
            const Eigen::Vector3d origin =
                final_frame.origin - rotation * Eigen::Vector3d(shape[3], shape[4], shape[5]);
            const Eigen::Vector3d arm = was.toRotationMatrix() * local_center;
            const Eigen::Vector3d old_spin(v[0], v[1], v[2]);
            const Eigen::Vector3d spin = old_spin + row.turned;
            const Eigen::Vector3d linear = Eigen::Vector3d(v[3], v[4], v[5]) + old_spin.cross(arm) + row.pushed -
                                           spin.cross(rotation * local_center);
            const f64 placed[] = {turned.w(), turned.x(), turned.y(), turned.z(), origin.x(), origin.y(), origin.z()};
            std::copy(std::begin(placed), std::end(placed), q);
            const f64 moved[] = {spin.x(), spin.y(), spin.z(), linear.x(), linear.y(), linear.z()};
            std::copy(std::begin(moved), std::end(moved), v);
            if (row.pushed.squaredNorm() > 0.0) {
                rows_.rest[b] = 0.0;
                rows_.asleep[b] = 0;
            }
        }
        std::vector<world::Entity> met;
        for (const u32 shape : coupled.shapes) {
            met.push_back(rows_.shapes[shape]);
        }
        DeformableState state{std::move(positions).unwrap(), std::move(velocities).unwrap(), std::move(met),
                              std::move(reactions).unwrap(), step.render()};
        if (auto written = world.set(coupled.entity, std::move(state)); !written) {
            return written;
        }
    }
    return Ok(unit);
}

} // namespace vernon::physics
