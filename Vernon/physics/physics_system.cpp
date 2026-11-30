#include "physics/physics_system.h"

#include "physics/deformable_derivation.h"
#include "physics/physics_traits.h"
#include "utils/file_io.h"
#include "utils/format.hpp"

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

/// The step's constants, as frontend/python/engine/physics declares them: the shape kinds (shapes.py), the body and
/// link markers and lanes (bodies.py), the material fields (materials.py), the settings (kernels.py `SET_*`), the
/// contact buffer's slots per pair (narrowphase.py `slot_count`) and the solid table's head (solids.py).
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
constexpr u32 body_lanes = 64;
/// The queries a workgroup of the scene queries answers (queries.py `LANES`).
constexpr u32 query_lanes = 64;
constexpr usize face_corners = 8;
/// A reported contact point's fields (sensing.py `REPORT_FIELDS`).
constexpr usize report_fields = 9;
constexpr f64 plane_reach = 1e30;
/// Pairs closing faster than this meet within a step unseen, and the next step pushes them apart as from a collision.
constexpr f64 margin_speed = 10.0;
constexpr usize material_fields = WorldRows::material_width;
constexpr usize settings_count = 10;
constexpr usize set_step = 0;
constexpr usize set_relative_tolerance = 1;
constexpr usize set_absolute_tolerance = 2;
constexpr usize set_newton_iterations = 3;
constexpr usize set_search_iterations = 4;
constexpr usize set_search_tolerance = 5;
constexpr usize set_frame_step = 6;
constexpr usize set_sleep_time = 7;
constexpr usize set_sleep_speed = 8;
constexpr usize set_sleep_spin = 9;
constexpr usize hull_range_width = 4;
constexpr usize sdf_frame_width = 5;
constexpr usize sdf_range_width = 8;
constexpr usize box_width = 6;
constexpr u64 manifold_points = 4;
constexpr u64 sdf_slots = 24;
constexpr i32 solid_head = 2;
/// A coupled collider slot that holds no shape.
constexpr u32 no_shape = std::numeric_limits<u32>::max();

/// An articulation row class's lanes (tree_rows.py `CLASS_LANES`).
bool classLanes(u32 lanes) { return lanes == 16 || lanes == 32 || lanes == 64; }

/// The articulation rows of `classes`, (lanes, rows) of ascending lanes, with `loops` loop closures, `couplings`
/// couplings and `tendons` tendons each, as tree_rows.py `RowLayout` sizes them.
Result<TreeLayout, std::string> rowLayout(const nlohmann::json &classes, u32 loops, u32 couplings, u32 tendons) {
    TreeLayout trees;
    u32 start = 0;
    for (const nlohmann::json &entry : classes) {
        if (!entry.is_array() || entry.size() != 2 || !entry[0].is_number_unsigned() ||
            !entry[1].is_number_unsigned()) {
            return Err(std::string("an articulation class is not (lanes, rows)"));
        }
        const TreeClass row_class{entry[0].get<u32>(), entry[1].get<u32>(), start};
        if (!classLanes(row_class.lanes) || row_class.rows == 0 ||
            (!trees.classes.empty() && row_class.lanes <= trees.classes.back().lanes)) {
            return Err(std::string("the articulation classes have no rows, or lanes not ascending among 16, 32, 64"));
        }
        trees.classes.push_back(row_class);
        start += row_class.rows;
    }
    if (trees.classes.empty()) {
        return Err(std::string("a tier has no articulation class"));
    }
    const u32 cap = trees.classes.back().lanes;
    trees.links = cap;
    trees.dofs = cap;
    // A ball joint's 4 entries for its 3 dofs is the most a joint takes beyond its dofs.
    trees.configs = cap + (cap / 3);
    trees.loops = std::max(loops, 1U);
    trees.couplings = std::max(couplings, 1U);
    trees.tendons = std::max(tendons, 1U);
    if (auto checked = TreeRows(trees).validate(); !checked) {
        return Err(std::move(checked).unwrap_err());
    }
    return Ok(std::move(trees));
}

Result<SolverSettings, std::string> solverSettings(const nlohmann::json &solver) {
    const char *names[] = {"newton_iterations", "relative_tolerance", "absolute_tolerance", "search_iterations",
                           "search_tolerance"};
    std::array<f64, 5> values{};
    for (usize i = 0; i < values.size(); ++i) {
        if (!solver.is_object() || !solver.contains(names[i]) || !solver.at(names[i]).is_number()) {
            return Err(std::string("its solver settings have no ") + names[i]);
        }
        values[i] = solver.at(names[i]).get<f64>();
    }
    return Ok(SolverSettings{values[0], values[1], values[2], values[3], values[4]});
}

/// The rows of the largest cone the material rows `materials` make (`PhysicsSystem::Measure::cone`).
u32 coneRows(const std::vector<f64> &materials) {
    bool torsional = false;
    bool rolling = false;
    for (usize row = 0; row < materials.size(); row += material_fields) {
        torsional = torsional || materials[row + 1] > 0.0;
        rolling = rolling || materials[row + 2] > 0.0;
    }
    return 3 + (torsional ? 1U : 0U) + (rolling ? 2U : 0U);
}

bool startsWith(const std::string &name, std::string_view prefix) { return name.rfind(prefix, 0) == 0; }

/// The shape tier `tier`'s step allocates `parameter` at, its static extents the Program's and its dynamic ones what
/// they count (islands.py `ContactStep`): the pools' rows, the candidate pairs, the contact buffer's slots (which bound
/// the reported points), the
/// worlds, the articulation rows and their loop closures, IMUs and rays. The tables the System replaces as they change
/// start with one row.
Result<std::vector<u64>, std::string> storageShape(const program::ProgramParameter &parameter, const WorldTier &tier) {
    const std::string &name = parameter.name;
    const u64 slots = (u64{tier.pairs} * manifold_points) + (u64{tier.sdf_pairs} * sdf_slots);
    const TreeLayout &trees = tier.articulations;
    Option<u64> rows;
    if (startsWith(name, "state.") || startsWith(name, "model.") || name == "free") {
        rows = u64{tier.bodies};
    } else if (startsWith(name, "shapes.")) {
        rows = u64{tier.shapes};
    } else if (name == "gravity" || name == "tree.roots") {
        rows = u64{tier.worlds};
    } else if (name == "pairs" || name == "contact_counts") {
        rows = u64{tier.pairs};
    } else if (name == "contact_slots" || name == "contact_points" || startsWith(name, "rows.") || name == "impulses" ||
               name == "links" || name == "report.shapes" || name == "report.values") {
        rows = slots;
    } else if (startsWith(name, "topology.") || startsWith(name, "parameters.") || startsWith(name, "tree_state.") ||
               startsWith(name, "control.") || startsWith(name, "sensor_layout.") || startsWith(name, "sensors.") ||
               name == "link_rows") {
        rows = u64{trees.rowCount()};
    } else if (name == "solids.indices") {
        rows = u64{tier.bodies} + solid_head + 1;
    } else if (name == "materials" || startsWith(name, "surfaces.") || startsWith(name, "hulls.") ||
               startsWith(name, "sdfs.") || startsWith(name, "tree.") || name == "solids.records" ||
               startsWith(name, "queries.") || startsWith(name, "hits.")) {
        rows = u64{1};
    }
    std::vector<u64> shape = parameter.static_shape;
    for (usize axis = 0; axis < shape.size(); ++axis) {
        if (shape[axis] != 0) {
            continue;
        }
        if (axis == 0 && rows) {
            shape[axis] = *rows;
        } else if (axis == 1 && (name == "topology.loops" || name == "topology.loop_frames")) {
            shape[axis] = trees.loops;
        } else if (axis == 1 && (name == "topology.couplings" || name == "topology.coupling_fields")) {
            shape[axis] = trees.couplings;
        } else if (axis == 1 && (name == "topology.tendons" || name == "topology.tendon_fields")) {
            shape[axis] = trees.tendons;
        } else if (axis == 1 && (startsWith(name, "sensor_layout.") || startsWith(name, "sensors."))) {
            // The System places no IMU, so a row keeps one unused; the rays start at one and `uploadTrees` grows them
            // to the widest `HeightScan`.
            shape[axis] = 1;
        } else {
            return Err("the physics System does not size extent " + std::to_string(axis) + " of the step's " + name);
        }
    }
    return Ok(std::move(shape));
}

/// What storage `name` of `shape` holds before the System writes it where zeros are no empty contents: a contact
/// buffer of free slots, identity frames and the solid table without tets over `bodies` body rows.
std::vector<u8> initialContents(const std::string &name, const std::vector<u64> &shape, VernonDataType real,
                                u32 bodies) {
    const auto count = [&]() {
        return static_cast<usize>(std::accumulate(shape.begin(), shape.end(), u64{1}, std::multiplies<>()));
    };
    const auto identity = [&](std::initializer_list<usize> ones) {
        std::vector<f64> values(count(), 0.0);
        const usize width = shape.back();
        for (usize at = 0; at < values.size(); at += width) {
            for (const usize one : ones) {
                values[at + one] = 1.0;
            }
        }
        return values;
    };
    const auto reals = [&](const std::vector<f64> &values) {
        std::vector<u8> bytes(values.size() * (real == VERNON_DATA_F64 ? sizeof(f64) : sizeof(f32)));
        if (real == VERNON_DATA_F64) {
            std::memcpy(bytes.data(), values.data(), bytes.size());
        } else {
            std::vector<f32> narrowed(values.begin(), values.end());
            std::memcpy(bytes.data(), narrowed.data(), bytes.size());
        }
        return bytes;
    };
    const auto integers = [](const std::vector<i32> &values) {
        std::vector<u8> bytes(values.size() * sizeof(i32));
        std::memcpy(bytes.data(), values.data(), bytes.size());
        return bytes;
    };
    if (name == "contact_slots") {
        return integers(std::vector<i32>(count(), -1));
    }
    if (name == "sensor_layout.imu_frames") {
        return reals(identity({3}));
    }
    if (name == "topology.frames") {
        return reals(identity({6}));
    }
    if (name == "topology.loop_frames") {
        return reals(identity({3, 10}));
    }
    if (name == "solids.indices") {
        // No tets: the counts, then every body row's incidence range empty at the table's end.
        const i32 incidence = solid_head + static_cast<i32>(bodies) + 1;
        std::vector<i32> indices(count(), incidence);
        indices[0] = 0;
        return integers(indices);
    }
    return {};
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
    world.push_back(0);
    return row;
}

u32 WorldRows::worldCount() const {
    i32 highest = 0;
    for (const i32 w : world) {
        highest = std::max(highest, w);
    }
    for (u32 row = 0; row < static_shapes; ++row) {
        highest = std::max(highest, shape_world[row]);
    }
    return static_cast<u32>(highest) + 1;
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
        moveRow(world, 1, last, row);
    }
    bodies.pop_back();
    q.resize(q.size() - q_width);
    v.resize(v.size() - v_width);
    inertia.resize(inertia.size() - inertia_width);
    wrench.resize(wrench.size() - 6);
    rest.pop_back();
    asleep.pop_back();
    link.resize(link.size() - 2);
    world.pop_back();
}

Result<Unit, std::string> WorldRows::validate() const {
    const usize n = bodies.size();
    if (q.size() != n * q_width || v.size() != n * v_width || inertia.size() != n * inertia_width ||
        wrench.size() != n * 6 || rest.size() != n || asleep.size() != n || link.size() != n * 2 || world.size() != n) {
        return Err(std::string("a body column does not span the body rows"));
    }
    if (std::any_of(world.begin(), world.end(), [](i32 w) { return w < 0; })) {
        return Err(std::string("a body row has no world"));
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
    if (shape_body.size() != m || shape_world.size() != m || kind.size() != m || material.size() != m ||
        geometry.size() != m * geometry_width || hull.size() != m || sdf.size() != m ||
        filter.size() != m * filter_width || report.size() != m || static_shapes > m) {
        return Err(std::string("a shape column does not span the shape rows"));
    }
    for (usize row = 0; row < static_shapes; ++row) {
        if (filter[(row * filter_width) + 2] != -1) {
            return Err("static shape row " + std::to_string(row) + " names a parent link");
        }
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
        if (fixed ? shape_world[row] < every_world : shape_world[row] != world[static_cast<usize>(shape_body[row])]) {
            return Err("shape row " + std::to_string(row) + " is not in its body's world, or in no world");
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
    if (triangles.size() != t * geometry_width || triangle_edges.size() != t || triangle_numbers.size() != t) {
        return Err(std::string("a surface column does not span the triangles"));
    }
    for (const i32 owner : triangle_owners) {
        if (owner < 0 || static_cast<usize>(owner) >= static_shapes || kind[owner] != kind::mesh) {
            return Err(std::string("a surface triangle's owner is not a static mesh row"));
        }
    }
    const usize table = tree_links.size() / 2;
    if (table == 0 || tree_bounds.size() != table * box_width || tree_links.size() != table * 2 || tree_roots.empty() ||
        tree_roots.size() % 2 != 0) {
        return Err(std::string("the static trees' columns do not span their nodes, or no world has a tree"));
    }
    const auto check_tree = [&](i32 w) -> Result<Unit, std::string> {
        const i32 start = tree_roots[2 * static_cast<usize>(w)];
        const i32 end = tree_roots[(2 * static_cast<usize>(w)) + 1];
        usize leaves = 0;
        for (u32 row = 0; row < static_shapes; ++row) {
            leaves += kind[row] != kind::mesh && inWorld(row, w) ? 1 : 0;
        }
        for (const i32 owner : triangle_owners) {
            leaves += inWorld(static_cast<u32>(owner), w) ? 1 : 0;
        }
        const i32 nodes = leaves == 0 ? 0 : static_cast<i32>((2 * leaves) - 1);
        if (start < 0 || end - start != nodes || static_cast<usize>(end) > table) {
            return Err("world " + std::to_string(w) + "'s static tree does not have two nodes per static leaf but one");
        }
        std::vector<u8> seen_rows(static_shapes, 0);
        std::vector<u8> seen_triangles(t, 0);
        for (i32 node = start; node < end; ++node) {
            const auto at = static_cast<usize>(node);
            const i32 escape = tree_links[2 * at];
            const i32 leaf = tree_links[(2 * at) + 1];
            const std::string described = "world " + std::to_string(w) + "'s static tree node " + std::to_string(node);
            if (escape <= node || escape > end) {
                return Err(described + " escapes out of order");
            }
            const auto holds = [&](usize child) {
                for (usize k = 0; k < 3; ++k) {
                    if (tree_bounds[(child * box_width) + k] < tree_bounds[(at * box_width) + k] ||
                        tree_bounds[(child * box_width) + 3 + k] > tree_bounds[(at * box_width) + 3 + k]) {
                        return false;
                    }
                }
                return true;
            };
            if (leaf == -1) {
                const usize left = at + 1;
                const i32 right = tree_links[2 * left];
                if (right >= end || right >= escape || !holds(left) || !holds(static_cast<usize>(right)) ||
                    tree_links[2 * static_cast<usize>(right)] != escape) {
                    return Err(described + " does not hold its two children");
                }
                continue;
            }
            if (escape != node + 1) {
                return Err(described + " is a leaf with children");
            }
            if (leaf >= 0) {
                if (static_cast<u32>(leaf) >= static_shapes || kind[leaf] == kind::mesh ||
                    !inWorld(static_cast<u32>(leaf), w) || seen_rows[leaf] != 0) {
                    return Err(described + " is no static solid row of the world, or a second one");
                }
                seen_rows[leaf] = 1;
            } else {
                const usize triangle = static_cast<usize>(-2 - leaf);
                if (triangle >= t || !inWorld(static_cast<u32>(triangle_owners[triangle]), w) ||
                    seen_triangles[triangle] != 0) {
                    return Err(described + " is no triangle of the world, or a second one");
                }
                seen_triangles[triangle] = 1;
            }
        }
        return Ok(unit);
    };
    for (usize w = 0; w < tree_roots.size() / 2; ++w) {
        if (auto checked = check_tree(static_cast<i32>(w)); !checked) {
            return checked;
        }
    }
    return Ok(unit);
}

std::array<i32, 2> buildStaticTree(const std::vector<f64> &boxes, const std::vector<i32> &leaves,
                                   std::vector<f64> &bounds, std::vector<i32> &links) {
    const usize count = leaves.size();
    const usize base = links.size() / 2;
    const usize nodes = count == 0 ? 0 : (2 * count) - 1;
    bounds.resize((base + nodes) * box_width, 0.0);
    links.resize((base + nodes) * 2, 0);
    const std::array<i32, 2> root{static_cast<i32>(base), static_cast<i32>(base + nodes)};
    if (count == 0) {
        return root;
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
    stack.emplace_back(base, std::move(order));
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
    return root;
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
    world::ChangeCursor<PhysicsWorld> world_index;
    world::ChangeCursor<SelfCollision> self_collision;
    world::ChangeCursor<ContactReport> report;
    world::ChangeCursor<ArticulationConstraints> constraints;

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
        // A world changes which rows meet, so a changed one restructures the rows as one that comes or goes does.
        // A world changes which rows meet, and an articulation's constraints its row's tables, so a changed one
        // restructures the rows as one that comes or goes does.
        for (const world::Changes &marks : {world.changes(world_index), world.changes(constraints)}) {
            read.membership =
                read.membership || !marks.added.empty() || !marks.removed.empty() || !marks.changed.empty();
        }
        // Which shapes meet and which report are shape columns; the System's own writes of a report are no change.
        for (const world::Changes &marks : {world.changes(self_collision), world.changes(report)}) {
            read.shapes = read.shapes || !marks.added.empty() || !marks.removed.empty();
        }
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
    i32 world{WorldRows::every_world};

    bool same(const StaticKey &other) const {
        return entity == other.entity && kind == other.kind && geometry == other.geometry &&
               material == other.material && data == other.data && world == other.world;
    }
};

/// A tier's loaded step and what its storages hold, to upload only rows that changed.
struct PhysicsSystem::Loaded {
    std::unique_ptr<BatchPhysics> batch;
    /// Per storage the bytes the device holds, as far as the System wrote or read them.
    std::unordered_map<std::string, std::vector<u8>> shadow;
    u64 tables{0};
    Option<std::array<u32, 4>> values;

    /// Whether storage `storage`'s rows are `row_bytes` each, as the System lays out what it writes and reads.
    static Result<Unit, std::string> rowsAre(const BatchStorage &storage, usize row_bytes) {
        if (storage.shape.empty() || storage.shape.front() == 0 || storage.bytes / storage.shape.front() != row_bytes) {
            return Err("the step's " + storage.name + " has rows of " +
                       std::to_string(storage.shape.empty() || storage.shape.front() == 0
                                          ? storage.bytes
                                          : storage.bytes / storage.shape.front()) +
                       " bytes, the System's of " + std::to_string(row_bytes));
        }
        return Ok(unit);
    }

    /// Writes the rows of `bytes`, `row_bytes` each, that differ from the shadow, as one range.
    Result<Unit, std::string> sync(const std::string &name, const std::vector<u8> &bytes, usize row_bytes) {
        const BatchStorage *storage = batch->find(name);
        if (storage == nullptr || bytes.empty()) {
            return Ok(unit);
        }
        if (auto checked = rowsAre(*storage, row_bytes); !checked) {
            return checked;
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
        if (rows == 0 || bytes.size() % rows != 0) {
            return Err("table " + name + " of " + std::to_string(bytes.size()) + " bytes is no " +
                       std::to_string(rows) + " rows");
        }
        if (auto checked = rowsAre(*storage, bytes.size() / rows); !checked) {
            return checked;
        }
        if (storage->shape.at(0) == rows) {
            return batch->write(name, bytes.data(), bytes.size());
        }
        std::vector<u64> shape = storage->shape;
        shape[0] = rows;
        return batch->resize(name, std::move(shape), bytes.data(), bytes.size());
    }

    /// Gives storage `name` extent `extent` along its axis 1, zeroed, when it has another; its shadow goes with it.
    Result<Unit, std::string> widen(const std::string &name, u64 extent) {
        const BatchStorage *storage = batch->find(name);
        if (storage == nullptr || storage->shape.size() < 2 || storage->shape[1] == extent) {
            return Ok(unit);
        }
        std::vector<u64> shape = storage->shape;
        const std::vector<u8> zeros(static_cast<usize>(storage->bytes / shape[1] * extent), 0);
        shape[1] = extent;
        shadow.erase(name);
        return batch->resize(name, std::move(shape), zeros.data(), zeros.size());
    }

    /// Reads the first `rows` rows of storage `name`, `row_bytes` each.
    Result<std::vector<u8>, std::string> fetch(const std::string &name, usize rows, usize row_bytes) {
        const BatchStorage *storage = batch->find(name);
        if (storage == nullptr) {
            return Err("the step has no " + name);
        }
        if (auto checked = rowsAre(*storage, row_bytes); !checked) {
            return Err(std::move(checked).unwrap_err());
        }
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

/// A filled continuum: what it filled, which a change of fills it again, its world and its id in the pools.
struct PhysicsSystem::Filled {
    world::Entity entity;
    Continuum continuum;
    i32 world{};
    ContinuumPools::Id id{};
    /// Per point its material's kind, shared by every `ContinuumState` written for it.
    std::shared_ptr<const std::vector<i32>> kinds;
    /// The body row a bed's pools follow.
    i32 followed{-1};
};

/// A spawned deformable: what it spawned from, which a change of spawns it again, its id in the pools, the bodies
/// its attachments hold it to, whose colliders it does not meet, with the body rows last given to the pools for them.
struct PhysicsSystem::Spawned {
    world::Entity entity;
    Deformable deformable;
    std::vector<DeformableAttachment> attachments;
    i32 world{};
    DeformablePools::Id id{};
    std::vector<world::Entity> held_to;
    std::vector<i32> holders;
    /// The colliders its holds pin, which keep their slots while it lives.
    std::vector<world::Entity> pins;
};

/// A world's deformables' or continua's coupling. Per pinned collider slot, from the first, the collider an attachment
/// holds to, invalid for a slot no attachment holds to any more: a hold names its slot, so a collider keeps its slot
/// while it is pinned; a continuum pins none. The gravity last written to its pools row. Per slot and per responding
/// body the collider and the body the device gave it when the interval opened, which find their rows again when the
/// rows are packed anew within it.
struct PhysicsSystem::CoupledWorld {
    std::vector<world::Entity> pinned;
    Option<Eigen::Vector3d> gravity;
    std::vector<world::Entity> slots;
    std::vector<world::Entity> bodies;
};

/// A collider library last given to a pool: per world the box it was built for, none for a world without deformables
/// or continua, the colliders every world shares and those of each world's own, and per collider that is not a
/// surface its mesh, which only a repack changes.
struct PhysicsSystem::Library {
    bool built{false};
    std::vector<Option<Region>> regions;
    std::vector<world::Entity> shared;
    std::vector<std::vector<world::Entity>> own;
    std::unordered_map<world::Entity, ColliderMesh> meshes;
};

namespace {

Eigen::Quaterniond turnOf(const f64 *wxyz) { return {wxyz[0], wxyz[1], wxyz[2], wxyz[3]}; }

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

/// The world of `entity`'s nearest spatial ancestor with a `PhysicsWorld`, itself included; none without one.
template <typename Context> Option<i32> worldOf(Context &world, world::Entity entity) {
    for (world::Entity at = entity; at.valid();) {
        if (const auto found = world.template get<PhysicsWorld>(at)) {
            return Option<i32>(static_cast<i32>(found->get().index));
        }
        const auto placement = world.template get<ParentFromLocal>(at);
        if (!placement) {
            break;
        }
        at = placement->get().parent;
    }
    return none;
}

} // namespace

Result<std::vector<BatchStorageSpec>, std::string>
tierStorages(const std::vector<const program::ProgramExecutable *> &executables, const WorldTier &tier,
             VernonDataType real) {
    std::vector<BatchStorageSpec> storages;
    for (const program::ProgramExecutable *executable : executables) {
        for (const program::ProgramParameter &parameter : executable->parameters()) {
            if (parameter.kind != VERNON_PROGRAM_TENSOR || parameter.static_shape.empty()) {
                continue;
            }
            const auto same = [&](const BatchStorageSpec &spec) { return spec.name == parameter.name; };
            if (std::any_of(storages.begin(), storages.end(), same)) {
                continue;
            }
            auto shape = storageShape(parameter, tier);
            if (!shape) {
                return Err(std::move(shape).unwrap_err());
            }
            std::vector<u8> initial = initialContents(parameter.name, shape.unwrap(), real, tier.bodies);
            storages.push_back(
                BatchStorageSpec{parameter.name, parameter.dtype, std::move(shape).unwrap(), std::move(initial)});
        }
    }
    return Ok(std::move(storages));
}

PhysicsSystem::PhysicsSystem(world::World &world, PhysicsOptions options, Option<Duration> fixed_step)
    : System(fixed_step), options_(std::move(options)),
      cursors_(std::make_unique<Cursors>(
          Cursors{world.cursor<RigidMotion>(), world.cursor<PointMotion>(), world.cursor<Articulation>(),
                  world.cursor<BodyInertia>(), world.cursor<ParentFromLocal>(), world.cursor<Rest>(),
                  world.cursor<Collider>(), world.cursor<PhysicsWorld>(), world.cursor<SelfCollision>(),
                  world.cursor<ContactReport>(), world.cursor<ArticulationConstraints>()})) {
    if (options_.tier_file.empty()) {
        options_.tier_file =
            std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin" / "physics" / "world_tiers.json";
    }
    if (options_.deformable_tiers.empty()) {
        options_.deformable_tiers =
            std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin" / "physics" / "deformables";
    }
    if (options_.continuum_tiers.empty()) {
        options_.continuum_tiers = std::filesystem::path(VERNON_COOKED_ASSET_DIR) / "builtin" / "physics" / "continuum";
    }
}

PhysicsSystem::~PhysicsSystem() = default;

Option<WorldTier> PhysicsSystem::tier() const {
    return tier_ ? Option<WorldTier>(tiers_.tiers[*tier_]) : Option<WorldTier>(none);
}

Result<WorldTiers, std::string> WorldTiers::load(const std::filesystem::path &path, backend::DeviceRole device) {
    const auto failed = [&](const std::string &error) -> Result<WorldTiers, std::string> {
        return Err(path.string() + ": " + error);
    };
    auto text = utils::readFile(path);
    if (!text) {
        return failed(std::move(text).unwrap_err());
    }
    const nlohmann::json file = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!file.is_object() || !file.contains("tiers") || !file.at("tiers").is_array() || file.at("tiers").empty() ||
        !file.contains("solver")) {
        return failed("not a physics tier file");
    }
    // The engine's tiers step cones of all six rows, so a material's frictions never change their Program; a tier
    // cooked for one batch steps the cone its materials make (`Measure::cone`).
    const u32 cone = file.value("cone", 0U);
    if (cone < 3 || cone > 6 || file.value("substeps", 0) < 1) {
        return failed("its tiers do not step cones of three to six rows over at least one substep");
    }
    const std::string real = device == backend::DeviceRole::Host ? "f64" : "f32";
    auto solver = solverSettings(file.at("solver").value(real, nlohmann::json{}));
    if (!solver) {
        return failed(std::move(solver).unwrap_err());
    }
    WorldTiers tiers;
    tiers.substeps = file.at("substeps").get<u32>();
    tiers.cone = cone;
    tiers.solver = solver.unwrap();
    for (const nlohmann::json &entry : file.at("tiers")) {
        if (!entry.is_object() || !entry.contains("articulations")) {
            return failed("a tier has no articulation classes");
        }
        auto trees = rowLayout(entry.at("articulations"), file.value("row_loops", 0U), file.value("row_couplings", 0U),
                               file.value("row_tendons", 0U));
        if (!trees) {
            return failed(std::move(trees).unwrap_err());
        }
        WorldTier tier{"",
                       "",
                       entry.value("bodies", 0U),
                       entry.value("shapes", 0U),
                       entry.value("pairs", 0U),
                       entry.value("sdf_pairs", 0U),
                       entry.value("worlds", 0U),
                       std::move(trees).unwrap()};
        // A tier cooked for one batch (a training template) names its Program; the engine's are named by their bodies.
        const std::string program = entry.value("program", "physics/world/tier" + std::to_string(tier.bodies));
        tier.program_id = program + "_" + real;
        tier.queries_id = program + "_queries_" + real;
        if (tier.bodies == 0 || tier.shapes == 0 || tier.pairs == 0 || tier.worlds == 0 ||
            tier.articulations.links > tier.bodies) {
            return failed(tier.program_id + " has no bodies, shapes, pairs or worlds, or rows wider than its bodies");
        }
        if (!tiers.tiers.empty() && tier.bodies <= tiers.tiers.back().bodies) {
            return failed("its tiers are not in ascending bodies");
        }
        tiers.tiers.push_back(std::move(tier));
    }
    return Ok(std::move(tiers));
}

Result<Unit, std::string> PhysicsSystem::findTiers() {
    auto tiers = WorldTiers::load(options_.tier_file, options_.device);
    if (!tiers) {
        return Err(std::move(tiers).unwrap_err());
    }
    tiers_ = std::move(tiers).unwrap();
    loaded_.resize(tiers_.tiers.size());
    for (const WorldTier &tier : tiers_.tiers) {
        tree_rows_.emplace_back(tier.articulations);
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::readSettings(Context &world) {
    std::vector<world::Entity> found;
    world.each<PhysicsSettings>([&](world::Entity entity, const PhysicsSettings &) { found.push_back(entity); });
    if (found.size() > 1) {
        return Err("the physics worlds have " + std::to_string(found.size()) + " PhysicsSettings, not one");
    }
    settings_ = found.empty() ? PhysicsSettings{} : world.get<PhysicsSettings>(found.front())->get();
    const PhysicsSettings &settings = settings_;
    if (!settings.gravity.allFinite() || !(settings.still_speed >= 0.0) || !(settings.still_spin >= 0.0) ||
        !(settings.rest_time >= 0.0) || !(settings.deformable_step >= 0.0) || !(settings.continuum_step >= 0.0)) {
        return Err(
            std::string("the PhysicsSettings have a gravity that is not finite, or a negative threshold or step"));
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::run(Context &world, const world::Clock &clock) {
    if (held_) {
        return Err(std::string("the physics worlds are held on the device; release them before stepping the System"));
    }
    if (tiers_.tiers.empty()) {
        if (auto found = findTiers(); !found) {
            return found;
        }
    }
    const f64 time_step = clock.step.count();
    if (!(time_step > 0.0)) {
        return Err(std::string("a physics step must be positive"));
    }
    if (auto read = readSettings(world); !read) {
        return read;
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
    deformable_interval_.repacked = deformable_interval_.repacked || repacked;
    continuum_interval_.repacked = continuum_interval_.repacked || repacked;
    const std::vector<std::pair<world::Entity, u32>> widths = treeWidths();
    bool coupled = !spawned_.empty() || !filled_.empty();
    world.each<Deformable>([&](world::Entity, const Deformable &) { coupled = true; });
    world.each<Continuum>([&](world::Entity, const Continuum &) { coupled = true; });
    // The pools read the rigid step's storages, so the rows are on the device before an interval opens, and before
    // one closes when no rigid step runs; an opening reads where the colliders start, before the rigid step moves
    // them.
    const bool opens = !deformable_interval_.open || !continuum_interval_.open;
    if (coupled && (opens || rows_.bodyCount() == 0)) {
        if (auto staged = stage(world, widths, time_step, opens); !staged) {
            return staged;
        }
    }
    if (auto opened = openIntervals(world, time_step); !opened) {
        return opened;
    }
    if (rows_.bodyCount() == 0) {
        return closeIntervals(world, time_step, true);
    }
    for (;;) {
        const Option<usize> fitting = fittingTier(widths);
        if (!fitting) {
            return Err(exceedsTiers(widths));
        }
        const usize tier = *fitting;
        if (auto assigned = tree_rows_[tier].assign(widths); !assigned) {
            return assigned;
        }
        if (auto stepped = stepAt(tier, time_step); !stepped) {
            return stepped;
        }
        if (pairs_found_ <= tiers_.tiers[tier].pairs && sdf_pairs_found_ <= tiers_.tiers[tier].sdf_pairs) {
            break;
        }
    }
    if (auto closed = closeIntervals(world, time_step, true); !closed) {
        return closed;
    }
    if (auto read = readBack(*loaded_[*tier_], *tier_); !read) {
        return read;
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

Option<usize> PhysicsSystem::fittingTier(const std::vector<std::pair<world::Entity, u32>> &widths) const {
    const bool fields = std::any_of(rows_.sdf.begin(), rows_.sdf.end(), [](i32 field) { return field >= 0; });
    const u32 worlds = rows_.worldCount();
    for (usize tier = 0; tier < tiers_.tiers.size(); ++tier) {
        const WorldTier &capacities = tiers_.tiers[tier];
        if (capacities.worlds >= worlds && capacities.bodies >= rows_.bodyCount() &&
            capacities.shapes >= rows_.shapeCount() && capacities.pairs >= std::max(pairs_found_, pair_budget_) &&
            capacities.sdf_pairs >= sdf_pairs_found_ && (!fields || capacities.sdf_pairs > 0) &&
            tree_rows_[tier].fits(widths)) {
            return Option<usize>(tier);
        }
    }
    return none;
}

Result<Unit, std::string> PhysicsSystem::packAll(Context &world) {
    if (tiers_.tiers.empty()) {
        if (auto found = findTiers(); !found) {
            return found;
        }
    }
    if (auto read = readSettings(world); !read) {
        return read;
    }
    bool structural = false;
    if (auto packed = packBodies(world, true, {}, structural); !packed) {
        return packed;
    }
    if (auto packed = packShapes(world, structural); !packed) {
        return packed;
    }
    if (structural) {
        std::fill(rows_.rest.begin(), rows_.rest.end(), 0.0);
        std::fill(rows_.asleep.begin(), rows_.asleep.end(), 0);
    }
    // The packed rows are not what the cursors last saw stored, so the next step packs every body again.
    synced_ = false;
    deformable_interval_.repacked = true;
    continuum_interval_.repacked = true;
    return Ok(unit);
}

Result<PhysicsSystem::Measure, std::string> PhysicsSystem::measure(Context &world) {
    if (held_) {
        return Err(std::string("the physics worlds are held on the device"));
    }
    if (auto packed = packAll(world); !packed) {
        return Err(std::move(packed).unwrap_err());
    }
    Measure measured;
    measured.bodies = rows_.bodyCount();
    measured.shapes = rows_.shapeCount();
    measured.static_shapes = rows_.static_shapes;
    measured.sdf_shapes =
        static_cast<u32>(std::count_if(rows_.sdf.begin(), rows_.sdf.end(), [](i32 field) { return field >= 0; }));
    measured.worlds = rows_.worldCount();
    std::vector<u32> world_shapes(measured.worlds, 0);
    for (u32 row = rows_.static_shapes; row < rows_.shapeCount(); ++row) {
        const i32 w = rows_.shape_world[row];
        if (w >= 0 && static_cast<u32>(w) < measured.worlds) {
            measured.world_shapes = std::max(measured.world_shapes, ++world_shapes[static_cast<usize>(w)]);
        }
    }
    measured.cone = coneRows(rows_.materials);
    measured.articulations = treeWidths();
    return Ok(std::move(measured));
}

Result<Unit, std::string> PhysicsSystem::useTiers(const std::filesystem::path &tier_file) {
    if (held_) {
        return Err(std::string("the physics worlds are held on the device"));
    }
    auto tiers = WorldTiers::load(tier_file, options_.device);
    if (!tiers) {
        return Err(std::move(tiers).unwrap_err());
    }
    options_.tier_file = tier_file;
    tiers_ = std::move(tiers).unwrap();
    loaded_.clear();
    loaded_.resize(tiers_.tiers.size());
    for (auto &[root, tree] : trees_) {
        tree.sensed = none;
    }
    tree_rows_.clear();
    for (const WorldTier &tier : tiers_.tiers) {
        tree_rows_.emplace_back(tier.articulations);
    }
    tier_ = none;
    bindPools();
    pairs_found_ = 0;
    sdf_pairs_found_ = 0;
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::hold(Context &world, f64 time_step, u32 pairs) {
    if (held_) {
        return Err(std::string("the physics worlds are held on the device already"));
    }
    if (!(time_step > 0.0)) {
        return Err(std::string("a physics step must be positive"));
    }
    if (auto packed = packAll(world); !packed) {
        return packed;
    }
    if (rows_.bodyCount() == 0) {
        return Err(std::string("the physics worlds hold no body"));
    }
    pair_budget_ = pairs;
    if (auto staged = stage(world, treeWidths(), time_step, true); !staged) {
        pair_budget_ = 0;
        return staged;
    }
    // The deformables and continua are those the open intervals hold, and those these openings take from the
    // components; while held, an opening takes none.
    if (auto opened = openIntervals(world, time_step); !opened) {
        return opened;
    }
    const auto nonzero = [](const std::vector<f64> &values) {
        return std::any_of(values.begin(), values.end(), [](f64 value) { return value != 0.0; });
    };
    bool forced = nonzero(rows_.wrench);
    for (const auto &[root, tree] : trees_) {
        forced = forced || nonzero(tree.force);
    }
    held_ = Held{*tier_, time_step, 0, forced};
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::advance(Context &world) {
    if (!held_) {
        return Err(std::string("the physics worlds are not held"));
    }
    if (auto opened = openIntervals(world, held_->time_step); !opened) {
        return opened;
    }
    Loaded &step = *loaded_[held_->tier];
    if (auto ran = step.batch->submit(); !ran) {
        return ran;
    }
    if (held_->forced) {
        held_->forced = false;
        for (const char *name : {"model.wrench", "control.force"}) {
            const BatchStorage *forces = step.batch->find(name);
            if (forces == nullptr) {
                continue;
            }
            usize count = 1;
            for (const u64 extent : forces->shape) {
                count *= static_cast<usize>(extent);
            }
            if (auto cleared = step.batch->writeReals(name, std::vector<f64>(count, 0.0)); !cleared) {
                return cleared;
            }
        }
    }
    if (auto closed = closeIntervals(world, held_->time_step, false); !closed) {
        return closed;
    }
    // Reading the counts waits for the device, so they are checked once per `held_check_steps`, and at release.
    if (++held_->unchecked < held_check_steps) {
        return Ok(unit);
    }
    return checkHeldPairs();
}

Result<Unit, std::string> PhysicsSystem::checkHeldPairs() {
    held_->unchecked = 0;
    Loaded &step = *loaded_[held_->tier];
    auto counts = step.batch->read<u32>("pair_counts");
    if (!counts) {
        return Err(std::move(counts).unwrap_err());
    }
    auto found = step.batch->read<u32>("contact_found");
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    const WorldTier &capacities = tiers_.tiers[held_->tier];
    pairs_found_ = counts.unwrap().at(1);
    sdf_pairs_found_ = found.unwrap().at(0);
    if (pairs_found_ > capacities.pairs || sdf_pairs_found_ > capacities.sdf_pairs) {
        return Err("the held step found " + std::to_string(pairs_found_) + " candidate pairs and " +
                   std::to_string(sdf_pairs_found_) + " SDF pairs, more than " + capacities.program_id + "'s " +
                   std::to_string(capacities.pairs) + " and " + std::to_string(capacities.sdf_pairs) +
                   "; hold with a larger pair budget");
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::release(Context &world) {
    if (!held_) {
        return Err(std::string("the physics worlds are not held"));
    }
    const usize tier = held_->tier;
    Loaded &step = *loaded_[tier];
    // The worlds are released even when the last steps overflowed, and the overflow is reported after.
    Option<std::string> overflow;
    if (held_->unchecked != 0) {
        if (auto checked = checkHeldPairs(); !checked) {
            overflow = std::move(checked).unwrap_err();
        }
    }
    held_ = none;
    pair_budget_ = 0;
    if (auto read = readBack(step, tier); !read) {
        return read;
    }
    // A caller may have written any storage, so the next upload writes every row.
    step.shadow.clear();
    step.tables = 0;
    step.values = none;
    if (auto stored = store(world); !stored) {
        return stored;
    }
    // Held openings select on the device alone, so the colliders the components name are read back once here.
    if (auto read = readSelections(); !read) {
        return read;
    }
    if (auto stored = storeDeformables(world); !stored) {
        return stored;
    }
    if (auto stored = storeContinua(world); !stored) {
        return stored;
    }
    synced_ = false;
    if (overflow) {
        return Err(std::move(*overflow));
    }
    return Ok(unit);
}

BatchPhysics *PhysicsSystem::heldBatch() { return held_ ? loaded_[held_->tier]->batch.get() : nullptr; }

Option<u32> PhysicsSystem::heldRow(world::Entity root) const {
    if (!held_ || trees_.count(root) == 0) {
        return none;
    }
    return tree_rows_[held_->tier].row(root);
}

Option<u32> PhysicsSystem::heldBody(world::Entity entity) const {
    const auto at = rows_.body_rows.find(entity);
    if (!held_ || at == rows_.body_rows.end()) {
        return none;
    }
    return at->second;
}

Result<std::vector<SceneHit>, std::string> PhysicsSystem::query(const std::vector<SceneQuery> &queries) {
    const Option<usize> at = held_ ? Option<usize>(held_->tier) : tier_;
    if (!at || loaded_[*at] == nullptr) {
        return Err(std::string("the physics System has stepped no world to query"));
    }
    if (queries.empty()) {
        return Ok(std::vector<SceneHit>{});
    }
    const usize tier = *at;
    BatchPhysics &batch = *loaded_[tier]->batch;
    const usize n = queries.size();
    std::vector<i32> worlds(n);
    std::vector<i32> kinds(n);
    std::vector<f64> geometry(n * WorldRows::geometry_width);
    std::vector<f64> casts(n * 4);
    std::vector<i32> filters(n * 3);
    for (usize i = 0; i < n; ++i) {
        const SceneQuery &query = queries[i];
        const std::string described = "scene query " + std::to_string(i);
        if (query.world >= tiers_.tiers[tier].worlds) {
            return Err(described + " asks world " + std::to_string(query.world) + ", past the tier's " +
                       std::to_string(tiers_.tiers[tier].worlds));
        }
        if (!query.direction.allFinite() || query.direction.squaredNorm() == 0.0 || !std::isfinite(query.distance) ||
            query.distance < 0.0 || !query.size.allFinite() || !query.origin.allFinite() ||
            !query.rotation.coeffs().allFinite() || query.rotation.squaredNorm() == 0.0) {
            return Err(described + " has no finite pose, direction or distance");
        }
        i32 body = -1;
        if (query.ignore_body) {
            const auto row = rows_.body_rows.find(*query.ignore_body);
            if (row == rows_.body_rows.end()) {
                return Err(described + " passes " + world::describe(*query.ignore_body) + ", which is no body");
            }
            body = static_cast<i32>(row->second);
        }
        i32 articulation = -1;
        if (query.ignore_articulation) {
            Option<u32> row;
            if (trees_.count(*query.ignore_articulation) != 0) {
                row = tree_rows_[tier].row(*query.ignore_articulation);
            }
            if (!row) {
                return Err(described + " passes " + world::describe(*query.ignore_articulation) +
                           ", which roots no articulation");
            }
            articulation = static_cast<i32>(*row);
        }
        worlds[i] = static_cast<i32>(query.world);
        kinds[i] = static_cast<i32>(query.kind);
        const Eigen::Quaterniond rotation = query.rotation.normalized();
        const std::array<f64, WorldRows::geometry_width> row{
            query.size.x(),   query.size.y(), query.size.z(), query.origin.x(), query.origin.y(),
            query.origin.z(), rotation.w(),   rotation.x(),   rotation.y(),     rotation.z()};
        std::copy(row.begin(), row.end(), geometry.begin() + static_cast<std::ptrdiff_t>(i * row.size()));
        std::copy_n(query.direction.data(), 3, casts.begin() + static_cast<std::ptrdiff_t>(i * 4));
        casts[(i * 4) + 3] = query.distance;
        filters[i * 3] = query.mask;
        filters[(i * 3) + 1] = body;
        filters[(i * 3) + 2] = articulation;
    }

    const VernonDataType real = batch.real();
    const usize r = realBytes(real);
    const BatchStorage *held = batch.find("queries.world");
    if (held == nullptr) {
        return Err(tiers_.tiers[tier].queries_id + " reads no queries");
    }
    const std::tuple<const char *, std::vector<u8>, usize> columns[] = {
        {"queries.world", bytesOf(worlds), sizeof(i32)},
        {"queries.kind", bytesOf(kinds), sizeof(i32)},
        {"queries.geometry", encode(geometry, real), WorldRows::geometry_width * r},
        {"queries.casts", encode(casts, real), 4 * r},
        {"queries.filters", bytesOf(filters), 3 * sizeof(i32)},
        {"hits.rows", {}, 2 * sizeof(i32)},
        {"hits.values", {}, 7 * r},
    };
    if (held->shape.at(0) < n) {
        // The batch grows by powers of two, so a caller asking a few more queries each time reallocates rarely.
        u64 capacity = 1;
        while (capacity < n) {
            capacity *= 2;
        }
        for (const auto &[name, bytes, row_bytes] : columns) {
            std::vector<u64> shape = batch.find(name)->shape;
            shape[0] = capacity;
            std::vector<u8> data(static_cast<usize>(capacity) * row_bytes, 0);
            std::copy(bytes.begin(), bytes.end(), data.begin());
            if (auto resized = batch.resize(name, std::move(shape), data.data(), data.size()); !resized) {
                return Err(std::string(name) + ": " + std::move(resized).unwrap_err());
            }
        }
    } else {
        for (const auto &[name, bytes, row_bytes] : columns) {
            if (bytes.empty()) {
                continue;
            }
            if (auto written = batch.writeRange(name, bytes.data(), bytes.size(), 0); !written) {
                return Err(std::string(name) + ": " + std::move(written).unwrap_err());
            }
        }
    }
    const u32 count = static_cast<u32>(n);
    if (auto set = batch.setValue("query_count", count); !set) {
        return Err(std::move(set).unwrap_err());
    }
    if (auto set = batch.setValue("query_groups", (count + query_lanes - 1) / query_lanes); !set) {
        return Err(std::move(set).unwrap_err());
    }
    if (auto ran = batch.run("queries"); !ran) {
        return Err(std::move(ran).unwrap_err());
    }
    std::vector<i32> found(n * 2);
    if (auto read = batch.readRange("hits.rows", found.data(), found.size() * sizeof(i32), 0); !read) {
        return Err(std::move(read).unwrap_err());
    }
    auto values = batch.readRealRange("hits.values", 0, n * 7);
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    std::vector<SceneHit> hits(n);
    for (usize i = 0; i < n; ++i) {
        SceneHit &hit = hits[i];
        const i32 row = found[2 * i];
        const i32 triangle = found[(2 * i) + 1];
        if (row >= 0 && static_cast<usize>(row) < rows_.shapes.size()) {
            hit.collider = rows_.shapes[static_cast<usize>(row)];
            if (triangle >= 0 && static_cast<usize>(triangle) < rows_.triangle_numbers.size()) {
                hit.triangle = rows_.triangle_numbers[static_cast<usize>(triangle)];
            }
        }
        const f64 *value = values.unwrap().data() + (i * 7);
        hit.distance = value[0];
        hit.point = Eigen::Vector3d(value[1], value[2], value[3]);
        hit.normal = Eigen::Vector3d(value[4], value[5], value[6]);
    }
    return Ok(std::move(hits));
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
    rows_.world[row] = worldOf(world, entity).value_or(0);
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
    const auto constraints = world.get<ArticulationConstraints>(root);
    auto built = buildTreeRow(articulation, drives, base, constraints ? &constraints->get() : nullptr);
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
    tree.world = static_cast<u32>(worldOf(world, root).value_or(0));
    if (edited) {
        std::tie(tree.q, tree.v) = tree.row.state(articulation.q, articulation.v);
        tree.applied.assign(tree.row.dofs, 0.0);
        tree.sensed = none;
    }
    tree.force = articulation.tau.size() != 0 ? tree.row.forces(articulation.q, articulation.tau)
                                              : std::vector<f64>(tree.row.dofs, 0.0);
    tree.scan = none;
    if (const auto scan = world.get<HeightScan>(root)) {
        const std::vector<world::Entity> &entities = tree.row.entities;
        const auto link = std::find(entities.begin(), entities.end(), scan->get().link);
        if (link == entities.end()) {
            return Err(described + "'s height scan follows " + world::describe(scan->get().link) +
                       ", none of its links");
        }
        tree.scan = Tree::Scan{static_cast<u32>(link - entities.begin()), scan->get().rays, {}};
    }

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
        rows_.world[row] = static_cast<i32>(tree.world);
        if (edited) {
            rows_.rest[row] = 0.0;
            rows_.asleep[row] = 0;
        }
    }
    return Ok(unit);
}

i32 PhysicsSystem::materialRow(const ContactMaterial &material, i32 world) {
    const f64 dissipation =
        material.contact_stiffness > 0.0 ? material.contact_damping / material.contact_stiffness : 0.0;
    const f64 pressure_slope =
        material.hydroelastic_modulus > 0.0 ? material.hydroelastic_modulus / material.hydroelastic_thickness : 0.0;
    std::vector<f64> fields{material.dynamic_friction,
                            material.torsional_friction,
                            material.rolling_friction,
                            material.restitution,
                            material.contact_stiffness,
                            dissipation,
                            static_cast<f64>(material.friction_combine),
                            static_cast<f64>(material.restitution_combine),
                            pressure_slope,
                            material.hydroelastic_dissipation,
                            static_cast<f64>(material.priority)};
    // A zero timeconst, which MuJoCo rejects, is a material without a soft constraint.
    const SoftConstraint soft =
        material.soft_constraint.value_or(SoftConstraint{{0.0, 0.0}, {0.0, 0.0, 0.0, 0.0, 0.0}, 0.0});
    fields.insert(fields.end(), soft.solref.begin(), soft.solref.end());
    fields.insert(fields.end(), soft.solimp.begin(), soft.solimp.end());
    fields.push_back(soft.impratio);
    const auto [at, added] =
        material_rows_.try_emplace({world, fields}, static_cast<i32>(rows_.materials.size() / material_fields));
    if (added) {
        rows_.materials.insert(rows_.materials.end(), fields.begin(), fields.end());
        ++tables_;
    }
    return at->second;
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
    std::vector<i32> static_filter;
    std::vector<i32> static_report;
    std::vector<i32> dynamic_filter;
    std::vector<i32> dynamic_report;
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
        std::array<i32, WorldRows::filter_width> filter{static_cast<i32>(collider.filter.groups),
                                                        static_cast<i32>(collider.filter.mask), -1};
        const i32 report = world.has<ContactReport>(entity) ? 1 : 0;
        Option<world::Entity> body = colliderBody(world, entity);
        Option<world::Entity> root;
        if (body && world.has<Articulation>(*body)) {
            root = *body;
            body = none;
            for (world::Entity at = entity; at != *root; at = world.get<ParentFromLocal>(at)->get().parent) {
                if (rows_.body_rows.count(at) != 0) {
                    body = at;
                    break;
                }
            }
        }
        if (!body) {
            const ShapeRow row = shapeRow(collider.shape, pose.unwrap().linear(), pose.unwrap().translation());
            const i32 shared = worldOf(world, entity).value_or(WorldRows::every_world);
            statics.push_back(StaticKey{entity, row.kind, row.geometry, materialRow(collider.material, shared),
                                        row.data, collider.shape, shared});
            static_filter.insert(static_filter.end(), filter.begin(), filter.end());
            static_report.push_back(report);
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
        if (root) {
            filter[2] = WorldRows::apart;
            if (world.has<SelfCollision>(*root)) {
                const auto link = static_cast<usize>(rows_.link[(2 * found->second) + 1]);
                filter[2] = trees_.at(*root).row.joints[link * tree::joint_fields];
            }
        }
        dynamic_filter.insert(dynamic_filter.end(), filter.begin(), filter.end());
        dynamic_report.push_back(report);
        const ShapeRow row = shapeRow(collider.shape, rotation, position);
        dynamics.push_back(entity);
        dynamic_body.push_back(static_cast<i32>(found->second));
        dynamic_kind.push_back(row.kind);
        dynamic_material.push_back(materialRow(collider.material, rows_.world[found->second]));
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
        rows_.shape_world.clear();
        rows_.shape_body.clear();
        rows_.kind.clear();
        rows_.material.clear();
        rows_.geometry.clear();
        rows_.hull.clear();
        rows_.sdf.clear();
        for (const StaticKey &key : statics_) {
            rows_.shapes.push_back(key.entity);
            rows_.shape_world.push_back(key.world);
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
    rows_.shape_world.resize(statics_count);
    rows_.shape_body.resize(statics_count);
    rows_.kind.resize(statics_count);
    rows_.material.resize(statics_count);
    rows_.geometry.resize(statics_count * WorldRows::geometry_width);
    rows_.hull.resize(statics_count);
    rows_.sdf.resize(statics_count);
    rows_.shapes.insert(rows_.shapes.end(), dynamics.begin(), dynamics.end());
    for (const i32 body : dynamic_body) {
        rows_.shape_world.push_back(rows_.world[static_cast<usize>(body)]);
    }
    rows_.shape_body.insert(rows_.shape_body.end(), dynamic_body.begin(), dynamic_body.end());
    rows_.kind.insert(rows_.kind.end(), dynamic_kind.begin(), dynamic_kind.end());
    rows_.material.insert(rows_.material.end(), dynamic_material.begin(), dynamic_material.end());
    rows_.geometry.insert(rows_.geometry.end(), dynamic_geometry.begin(), dynamic_geometry.end());
    rows_.hull.insert(rows_.hull.end(), dynamic_hull.begin(), dynamic_hull.end());
    rows_.sdf.insert(rows_.sdf.end(), dynamic_sdf.begin(), dynamic_sdf.end());
    // Statics that did not change keep their order, so their filters and reports line up with their rows either way.
    rows_.filter = std::move(static_filter);
    rows_.filter.insert(rows_.filter.end(), dynamic_filter.begin(), dynamic_filter.end());
    rows_.report = std::move(static_report);
    rows_.report.insert(rows_.report.end(), dynamic_report.begin(), dynamic_report.end());
    structural = structural || statics_changed || dynamics_changed;
    return Ok(unit);
}

void PhysicsSystem::buildStatics() {
    std::vector<f64> boxes;
    std::vector<i32> leaves;
    std::vector<i32> worlds;
    rows_.triangles.clear();
    rows_.triangle_edges.clear();
    rows_.triangle_owners.clear();
    rows_.triangle_numbers.clear();
    for (u32 row = 0; row < rows_.static_shapes; ++row) {
        const f64 *geometry = rows_.geometry.data() + (row * WorldRows::geometry_width);
        if (rows_.kind[row] != kind::mesh) {
            const std::array<f64, box_width> box = staticBox(rows_.kind[row], geometry);
            boxes.insert(boxes.end(), box.begin(), box.end());
            leaves.push_back(static_cast<i32>(row));
            worlds.push_back(rows_.shape_world[row]);
            continue;
        }
        const Eigen::Matrix3d rotation = rotationOf(geometry + 6);
        const Eigen::Vector3d position(geometry[3], geometry[4], geometry[5]);
        u32 number = 0;
        for (const geometry::MeshTriangle<f32> &triangle : surfaceTriangles(statics_[row].shape)) {
            const u32 numbered = number++;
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
            rows_.triangle_numbers.push_back(numbered);
            const Eigen::Vector3d low = corners[0].cwiseMin(corners[1]).cwiseMin(corners[2]);
            const Eigen::Vector3d high = corners[0].cwiseMax(corners[1]).cwiseMax(corners[2]);
            boxes.insert(boxes.end(), {low.x(), low.y(), low.z(), high.x(), high.y(), high.z()});
            leaves.push_back(leaf);
            worlds.push_back(rows_.shape_world[row]);
        }
    }
    // A world's tree holds every world's leaves besides its own, so the worlds without leaves of their own share one.
    const auto tree_of = [&](i32 w) {
        std::vector<f64> member_boxes;
        std::vector<i32> member_leaves;
        for (usize item = 0; item < leaves.size(); ++item) {
            if (worlds[item] == WorldRows::every_world || worlds[item] == w) {
                member_boxes.insert(member_boxes.end(), boxes.begin() + static_cast<std::ptrdiff_t>(item * box_width),
                                    boxes.begin() + static_cast<std::ptrdiff_t>((item + 1) * box_width));
                member_leaves.push_back(leaves[item]);
            }
        }
        return buildStaticTree(member_boxes, member_leaves, rows_.tree_bounds, rows_.tree_links);
    };
    rows_.tree_bounds.clear();
    rows_.tree_links.clear();
    rows_.shared_root = tree_of(WorldRows::every_world);
    i32 highest = 0;
    for (const i32 w : worlds) {
        highest = std::max(highest, w);
    }
    rows_.tree_roots.assign(2 * static_cast<usize>(highest + 1), 0);
    for (i32 w = 0; w <= highest; ++w) {
        const bool own = std::find(worlds.begin(), worlds.end(), w) != worlds.end();
        const std::array<i32, 2> root = own ? tree_of(w) : rows_.shared_root;
        rows_.tree_roots[2 * static_cast<usize>(w)] = root[0];
        rows_.tree_roots[(2 * static_cast<usize>(w)) + 1] = root[1];
    }
    if (rows_.tree_links.empty()) {
        rows_.tree_bounds.assign(box_width, 0.0);
        rows_.tree_links.assign(2, 0);
    }
    ++tables_;
}

Result<std::unique_ptr<PhysicsSystem::Loaded>, std::string> PhysicsSystem::loadTier(usize tier) const {
    const WorldTier &capacities = tiers_.tiers[tier];
    const auto failed = [&](const std::string &error) -> Result<std::unique_ptr<Loaded>, std::string> {
        return Err(capacities.program_id + ": " + error);
    };
    auto executable = BatchPhysics::program(capacities.program_id, options_.device);
    if (!executable) {
        return failed(std::move(executable).unwrap_err());
    }
    auto queries = BatchPhysics::program(capacities.queries_id, options_.device);
    if (!queries) {
        return failed(std::move(queries).unwrap_err());
    }
    BatchHeader header;
    header.worlds = capacities.worlds;
    header.substeps = tiers_.substeps;
    header.real = options_.device == backend::DeviceRole::Host ? VERNON_DATA_F64 : VERNON_DATA_F32;
    auto storages = tierStorages({executable.unwrap().get(), queries.unwrap().get()}, capacities, header.real);
    if (!storages) {
        return failed(std::move(storages).unwrap_err());
    }
    for (const BatchStorageSpec &storage : storages.unwrap()) {
        if (storage.name == "impulses" && (storage.shape.size() != 2 || storage.shape[1] != tiers_.cone)) {
            return failed("its step was not cooked for the tier file's cones of " + std::to_string(tiers_.cone) +
                          " rows");
        }
    }
    // The values change with the rows; `upload` sets them before every step, and `query` its own before each batch.
    std::vector<std::pair<std::string, u32>> values{{"body_rows", 0},  {"shape_rows", 0},  {"body_groups", 1},
                                                    {"tet_groups", 1}, {"query_count", 0}, {"query_groups", 1}};
    auto batch = BatchPhysics::create(
        {BatchProgram{"step", std::move(executable).unwrap()}, BatchProgram{"queries", std::move(queries).unwrap()}},
        std::move(header), std::move(storages).unwrap(), std::move(values));
    if (!batch) {
        return failed(std::move(batch).unwrap_err());
    }
    auto loaded = std::make_unique<Loaded>();
    loaded->batch = std::move(batch).unwrap();
    return Ok(std::move(loaded));
}

Result<Unit, std::string> PhysicsSystem::stepAt(usize tier, f64 time_step) {
    std::unique_ptr<Loaded> &slot = loaded_[tier];
    if (!slot) {
        auto loaded = loadTier(tier);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        slot = std::move(loaded).unwrap();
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
    if (pairs_found_ > tiers_.tiers[tier].pairs || sdf_pairs_found_ > tiers_.tiers[tier].sdf_pairs) {
        // The step dropped pairs, so it is redone from the host's rows; the device's state is no longer the shadow's.
        for (const char *name : {"state.q", "state.v", "state.rest", "state.asleep", "tree_state.q", "tree_state.v"}) {
            step.shadow.erase(name);
        }
        return Ok(unit);
    }
    tier_ = tier;
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::stage(Context &world, const std::vector<std::pair<world::Entity, u32>> &widths,
                                               f64 time_step, bool sensed) {
    const Option<usize> fitting = fittingTier(widths);
    if (!fitting) {
        return Err(exceedsTiers(widths));
    }
    const usize tier = *fitting;
    if (auto assigned = tree_rows_[tier].assign(widths); !assigned) {
        return assigned;
    }
    std::unique_ptr<Loaded> &slot = loaded_[tier];
    if (!slot) {
        auto loaded = loadTier(tier);
        if (!loaded) {
            return Err(std::move(loaded).unwrap_err());
        }
        slot = std::move(loaded).unwrap();
    }
    if (auto uploaded = upload(*slot, tier, time_step); !uploaded) {
        return uploaded;
    }
    tier_ = tier;
    // A link proxy's row holds where its link was a substep ago, so the pools pose a link by its row of link poses
    // (origin, w, x, y, z), which a step and a response sense; before either, in another row, or after the
    // components moved it, its articulation's state holds it.
    const BatchStorage *poses = slot->batch->find("sensors.link_poses");
    if (sensed && poses != nullptr && poses->shape.size() == 3) {
        const usize links = poses->shape[1];
        std::vector<BodyPose> placed(rows_.bodyCount());
        for (auto &[root, tree] : trees_) {
            const std::pair<usize, usize> at{tier, *tree_rows_[tier].row(root)};
            if (tree.sensed && *tree.sensed == at) {
                continue;
            }
            linkPoses(world, root, tree, placed);
            std::vector<f64> values(links * 7, 0.0);
            for (u32 link = 0; link < tree.row.linkCount() && link < links; ++link) {
                const BodyPose &pose = placed[rows_.body_rows.at(tree.row.entities[link])];
                const std::array<f64, 7> held = {pose[4], pose[5], pose[6], pose[0], pose[1], pose[2], pose[3]};
                std::copy(held.begin(), held.end(), values.begin() + static_cast<std::ptrdiff_t>(link * 7));
            }
            if (auto written = slot->batch->writeRealRange("sensors.link_poses", at.second * links * 7, values);
                !written) {
                return written;
            }
            tree.sensed = Option<std::pair<usize, usize>>(at);
        }
    }
    bindPools();
    return Ok(unit);
}

void PhysicsSystem::bindPools() {
    BatchPhysics *rigid = tier_ && loaded_[*tier_] ? loaded_[*tier_]->batch.get() : nullptr;
    if (pools_ != nullptr) {
        pools_->bindRigid(rigid, options_.device);
    }
    if (continuum_pools_ != nullptr) {
        continuum_pools_->bindRigid(rigid, options_.device);
    }
}

bool PhysicsSystem::poolsMeet() const { return !spawned_.empty() && !filled_.empty() && continuum_pools_ != nullptr; }

f64 PhysicsSystem::deformableStep() const { return poolsMeet() ? settings_.continuum_step : settings_.deformable_step; }

Result<Unit, std::string> PhysicsSystem::openIntervals(Context &world, f64 time_step) {
    if (!deformable_interval_.open) {
        const f64 interval = std::max(deformableStep(), time_step);
        const bool repacked = deformable_interval_.repacked;
        if (auto opened =
                held_ ? reopenDeformables(world, interval, repacked) : openDeformables(world, interval, repacked);
            !opened) {
            return opened;
        }
        deformable_interval_ = Interval{true, 0.0, false};
    }
    if (!continuum_interval_.open) {
        const f64 interval = std::max(settings_.continuum_step, time_step);
        const bool repacked = continuum_interval_.repacked;
        if (auto opened = held_ ? reopenContinua(world, interval, repacked) : openContinua(world, interval, repacked);
            !opened) {
            return opened;
        }
        continuum_interval_ = Interval{true, 0.0, false};
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::closeIntervals(Context &world, f64 time_step, bool store) {
    deformable_interval_.elapsed += time_step;
    continuum_interval_.elapsed += time_step;
    // Half a step's slack closes an interval that steps of another length do not divide on the step nearest its end.
    const bool continuum_closes =
        continuum_interval_.elapsed >= std::max(settings_.continuum_step, time_step) - (time_step / 2.0);
    // Deformables that meet continua close with them, so that the intervals align from the next on.
    const bool meet = poolsMeet();
    const bool closes = meet
                            ? continuum_closes
                            : deformable_interval_.elapsed >= std::max(deformableStep(), time_step) - (time_step / 2.0);
    const bool deformables = closes && !spawned_.empty();
    const bool continua = continuum_closes && !filled_.empty();
    // The continua meet the deformables' surfaces over a step both close over; one that opened apart does not.
    const bool surfaces =
        meet && deformables && continua && deformable_interval_.elapsed == continuum_interval_.elapsed;
    // The pools read the articulations' inertia off the rigid step that closes their interval and respond in its
    // state, so they close after it, which a held step may still be running, and before its state is read back.
    if ((deformables || continua) && tier_ && loaded_[*tier_]) {
        if (auto finished = loaded_[*tier_]->batch->finish(); !finished) {
            return finished;
        }
    }
    bindPools();
    if (continuum_pools_ != nullptr) {
        if (surfaces) {
            if (auto opened = pools_->openSurfaces(continuum_interval_.elapsed); !opened) {
                return Err("the deformables: " + std::move(opened).unwrap_err());
            }
        }
        if (auto bound = continuum_pools_->bindDeformables(surfaces ? &pools_->storages() : nullptr, options_.device);
            !bound) {
            return Err("the continua: " + std::move(bound).unwrap_err());
        }
    }
    if (continuum_closes) {
        const f64 elapsed = continuum_interval_.elapsed;
        continuum_interval_ = Interval{false, 0.0, continuum_interval_.repacked};
        if (auto stepped = stepContinua(elapsed); !stepped) {
            return stepped;
        }
        if (store) {
            if (auto stored = storeContinua(world); !stored) {
                return stored;
            }
        }
    }
    if (closes) {
        const f64 elapsed = deformable_interval_.elapsed;
        deformable_interval_ = Interval{false, 0.0, deformable_interval_.repacked};
        if (auto stepped = stepDeformables(elapsed); !stepped) {
            return stepped;
        }
        if (store) {
            if (auto stored = storeDeformables(world); !stored) {
                return stored;
            }
        }
    }
    return Ok(unit);
}

std::vector<PhysicsSystem::BodyPose> PhysicsSystem::hostPoses(Context &world) const {
    std::vector<BodyPose> poses(rows_.bodyCount());
    for (usize b = 0; b < poses.size(); ++b) {
        std::copy_n(rows_.q.begin() + static_cast<std::ptrdiff_t>(b * WorldRows::q_width), WorldRows::q_width,
                    poses[b].begin());
    }
    // A link proxy's row holds where its link was a substep ago, so a link's pose comes from its articulation's state.
    for (const auto &[root, tree] : trees_) {
        linkPoses(world, root, tree, poses);
    }
    return poses;
}

void PhysicsSystem::linkPoses(Context &world, world::Entity root, const Tree &tree,
                              std::vector<BodyPose> &poses) const {
    const Articulation &articulation = world.get<Articulation>(root)->get();
    const Eigen::VectorXd q = tree.row.modelState(tree.q, tree.v, articulation.q).first;
    const auto placed = articulation.model->kinematicGraph().basePoses(q);
    for (u32 link = 0; link < tree.row.linkCount(); ++link) {
        const kinematics::JointPose pose = tree.base * placed[tree.row.links[link].bone];
        const std::array<f64, 4> turn = quaternionOf(pose.linear());
        BodyPose &out = poses[rows_.body_rows.at(tree.row.entities[link])];
        std::copy(turn.begin(), turn.end(), out.begin());
        out[4] = pose.translation().x();
        out[5] = pose.translation().y();
        out[6] = pose.translation().z();
    }
}

Result<std::vector<PhysicsSystem::BodyPose>, std::string> PhysicsSystem::heldPoses() const {
    const usize tier = held_->tier;
    const BatchPhysics &batch = *loaded_[tier]->batch;
    auto q = batch.readReals("state.q");
    if (!q) {
        return Err(std::move(q).unwrap_err());
    }
    std::vector<BodyPose> poses(rows_.bodyCount());
    for (usize b = 0; b < poses.size(); ++b) {
        std::copy_n(q.unwrap().begin() + static_cast<std::ptrdiff_t>(b * WorldRows::q_width), WorldRows::q_width,
                    poses[b].begin());
    }
    const BatchStorage *sensed = batch.find("sensors.link_poses");
    if (trees_.empty() || sensed == nullptr || sensed->shape.size() != 3) {
        return Ok(std::move(poses));
    }
    auto values = batch.readReals("sensors.link_poses");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    // A sensed link pose is (origin, w, x, y, z).
    const usize links = sensed->shape[1];
    for (const auto &[root, tree] : trees_) {
        const usize row = *tree_rows_[tier].row(root);
        for (u32 link = 0; link < tree.row.linkCount() && link < links; ++link) {
            const f64 *at = values.unwrap().data() + (((row * links) + link) * 7);
            poses[rows_.body_rows.at(tree.row.entities[link])] = {at[3], at[4], at[5], at[6], at[0], at[1], at[2]};
        }
    }
    return Ok(std::move(poses));
}

Option<PhysicsSystem::Region> PhysicsSystem::extentRegion(const Option<CoupledExtent> &extent, f64 near, f64 interval,
                                                          f64 shift) {
    if (!extent) {
        return none;
    }
    const Eigen::Vector3d grown(shift, shift, 0.0);
    return Option<Region>(Region{extent->low - grown, extent->high + grown, near + (extent->speed * interval)});
}

template <typename Pools>
Result<Unit, std::string> PhysicsSystem::readSelection(const Pools &pools,
                                                       std::vector<std::unique_ptr<CoupledWorld>> &worlds,
                                                       const char *family) const {
    for (u32 w = 0; w < worlds.size() && w < pools.worlds(); ++w) {
        CoupledWorld &coupled = *worlds[w];
        auto slots = pools.slotShapes(w);
        auto bodies = pools.bodyRows(w);
        if (!slots || !bodies) {
            return Err(utils::format("the {} of world {}: cannot read their colliders back", family, w));
        }
        coupled.slots.clear();
        for (const i32 row : slots.unwrap()) {
            coupled.slots.push_back(row >= 0 ? rows_.shapes[static_cast<usize>(row)] : world::Entity{});
        }
        coupled.bodies.clear();
        for (const i32 row : bodies.unwrap()) {
            coupled.bodies.push_back(row >= 0 ? rows_.bodies[static_cast<usize>(row)] : world::Entity{});
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::readSelections() {
    if (pools_ != nullptr) {
        if (auto read = readSelection(*pools_, deformable_worlds_, "deformables"); !read) {
            return read;
        }
    }
    if (continuum_pools_ != nullptr) {
        return readSelection(*continuum_pools_, continuum_worlds_, "continua");
    }
    return Ok(unit);
}

std::vector<u32> PhysicsSystem::responseDofs() const {
    std::vector<u32> dofs(rows_.bodyCount(), 0);
    const auto massive = [&](usize b) { return rows_.inertia[b * WorldRows::inertia_width] > 0.0; };
    for (usize b = 0; b < dofs.size(); ++b) {
        if (rows_.link[2 * b] == -1 && massive(b)) {
            dofs[b] = 6;
        }
    }
    for (const auto &[root, tree] : trees_) {
        for (u32 link = 0; link < tree.row.linkCount(); ++link) {
            const usize b = rows_.body_rows.at(tree.row.entities[link]);
            if (massive(b)) {
                dofs[b] = tree.row.dofs;
            }
        }
    }
    return dofs;
}

std::string PhysicsSystem::exceedsTiers(const std::vector<std::pair<world::Entity, u32>> &widths) const {
    return "the " + std::to_string(rows_.worldCount()) + " worlds' " + std::to_string(rows_.bodyCount()) + " bodies, " +
           std::to_string(rows_.shapeCount()) + " shapes, " + std::to_string(std::max(pairs_found_, pair_budget_)) +
           " candidate pairs, " + std::to_string(sdf_pairs_found_) + " SDF pairs and " + std::to_string(widths.size()) +
           " articulations exceed every physics tier";
}

Result<Unit, std::string> PhysicsSystem::readBack(Loaded &step, usize tier) {
    const VernonDataType real = step.batch->real();
    const usize n = rows_.bodyCount();
    if (!trees_.empty()) {
        const TreeLayout &layout = tiers_.tiers[tier].articulations;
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
        const bool scanned =
            std::any_of(trees_.begin(), trees_.end(), [](const auto &entry) { return entry.second.scan.has_value(); });
        std::vector<f64> heights;
        usize width = 0;
        if (scanned) {
            const BatchStorage *storage = step.batch->find("sensors.heights");
            if (storage == nullptr || storage->shape.size() != 2) {
                return Err(std::string("the physics step has no height scan"));
            }
            width = static_cast<usize>(storage->shape[1]);
            auto read = step.fetch("sensors.heights", rows, width * realBytes(real));
            if (!read) {
                return Err(std::move(read).unwrap_err());
            }
            heights = decode(read.unwrap(), real);
        }
        for (auto &[root, tree] : trees_) {
            const usize row = *tree_rows_[tier].row(root);
            const auto slice = [&](const std::vector<f64> &values, usize stride, usize count) {
                const auto first = values.begin() + static_cast<std::ptrdiff_t>(row * stride);
                return std::vector<f64>(first, first + static_cast<std::ptrdiff_t>(count));
            };
            tree.q = slice(configurations, layout.configs, tree.row.configs);
            tree.v = slice(velocities, layout.dofs, tree.row.dofs);
            tree.applied = slice(forces, layout.dofs, tree.row.dofs);
            tree.sensed = Option<std::pair<usize, usize>>(std::pair<usize, usize>{tier, row});
            if (tree.scan) {
                tree.scan->heights = slice(heights, width, tree.scan->rays.size());
            }
        }
    }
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
    return readReport(step);
}

Result<Unit, std::string> PhysicsSystem::readReport(Loaded &step) {
    touches_.clear();
    if (std::none_of(rows_.report.begin(), rows_.report.end(), [](i32 report) { return report != 0; })) {
        return Ok(unit);
    }
    const VernonDataType real = step.batch->real();
    const BatchStorage *storage = step.batch->find("report.shapes");
    auto count = step.fetch("report.count", 1, sizeof(u32));
    if (storage == nullptr || storage->shape.empty() || !count) {
        return Err(std::string("cannot read the physics step's contact report back"));
    }
    u32 found = 0;
    std::memcpy(&found, count.unwrap().data(), sizeof(u32));
    const usize points = std::min<usize>(found, static_cast<usize>(storage->shape.front()));
    if (points == 0) {
        return Ok(unit);
    }
    auto pairs = step.fetch("report.shapes", points, 2 * sizeof(i32));
    auto read = step.fetch("report.values", points, report_fields * realBytes(real));
    if (!pairs || !read) {
        return Err(std::string("cannot read the physics step's contact report back"));
    }
    std::vector<i32> shapes(2 * points);
    std::memcpy(shapes.data(), pairs.unwrap().data(), shapes.size() * sizeof(i32));
    const std::vector<f64> values = decode(read.unwrap(), real);
    for (usize k = 0; k < points; ++k) {
        const i32 leaf = shapes[(2 * k) + 1];
        const std::array<usize, 2> rows{
            static_cast<usize>(shapes[2 * k]),
            static_cast<usize>(leaf < -1 ? rows_.triangle_owners[static_cast<usize>(-2 - leaf)] : leaf)};
        const f64 *value = values.data() + (k * report_fields);
        const Eigen::Vector3d point(value[0], value[1], value[2]);
        const Eigen::Vector3d normal(value[3], value[4], value[5]);
        const Eigen::Vector3d force(value[6], value[7], value[8]);
        for (usize side = 0; side < 2; ++side) {
            if (rows_.report[rows[side]] == 0) {
                continue;
            }
            // The normal and force are side A's; side B takes them reversed. The touches sum their points until the
            // loop below averages them.
            const f64 sign = side == 0 ? 1.0 : -1.0;
            const world::Entity other = rows_.shapes[rows[1 - side]];
            std::vector<ContactTouch> &touches = touches_[rows_.shapes[rows[side]]];
            auto touch = std::find_if(touches.begin(), touches.end(),
                                      [&](const ContactTouch &known) { return known.other == other; });
            if (touch == touches.end()) {
                touch = touches.insert(touches.end(), ContactTouch{other});
            }
            ++touch->points;
            touch->point += point;
            touch->normal += sign * normal;
            touch->force += sign * force;
        }
    }
    for (auto &entry : touches_) {
        std::vector<ContactTouch> &touches = entry.second;
        for (ContactTouch &touch : touches) {
            touch.point /= static_cast<f64>(touch.points);
            touch.normal.normalize();
        }
        std::sort(touches.begin(), touches.end(),
                  [](const ContactTouch &a, const ContactTouch &b) { return before(a.other, b.other); });
    }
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
    std::vector<f64> settings(settings_count, 0.0);
    settings[set_step] = time_step / substeps;
    settings[set_relative_tolerance] = tiers_.solver.relative_tolerance;
    settings[set_absolute_tolerance] = tiers_.solver.absolute_tolerance;
    settings[set_newton_iterations] = tiers_.solver.newton_iterations;
    settings[set_search_iterations] = tiers_.solver.search_iterations;
    settings[set_search_tolerance] = tiers_.solver.search_tolerance;
    settings[set_frame_step] = time_step;
    settings[set_sleep_time] = settings_.rest_time;
    settings[set_sleep_speed] = settings_.still_speed;
    settings[set_sleep_spin] = settings_.still_spin;
    const usize worlds = tiers_.tiers[tier].worlds;
    std::vector<f64> gravity(3 * worlds);
    for (usize w = 0; w < worlds; ++w) {
        std::copy_n(settings_.gravity.data(), 3, gravity.begin() + static_cast<std::ptrdiff_t>(3 * w));
    }
    const usize n = rows_.bodyCount();
    const usize m = rows_.shapeCount();
    const std::vector<i32> ones_n(n, 1);
    const std::vector<i32> ones_m(m, 1);
    const std::pair<const char *, std::pair<std::vector<u8>, usize>> columns[] = {
        {"settings", {encode(settings, real), r}},
        {"gravity", {encode(gravity, real), 3 * r}},
        {"state.q", {encode(rows_.q, real), WorldRows::q_width * r}},
        {"state.v", {encode(rows_.v, real), WorldRows::v_width * r}},
        {"state.rest", {encode(rows_.rest, real), r}},
        {"state.asleep", {bytesOf(rows_.asleep), sizeof(i32)}},
        {"model.inertia", {encode(rows_.inertia, real), WorldRows::inertia_width * r}},
        {"model.wrench", {encode(rows_.wrench, real), 6 * r}},
        {"model.world", {bytesOf(rows_.world), sizeof(i32)}},
        {"model.active", {bytesOf(ones_n), sizeof(i32)}},
        {"model.link", {bytesOf(rows_.link), 2 * sizeof(i32)}},
        {"shapes.body", {bytesOf(rows_.shape_body), sizeof(i32)}},
        {"shapes.kind", {bytesOf(rows_.kind), sizeof(i32)}},
        {"shapes.material", {bytesOf(rows_.material), sizeof(i32)}},
        {"shapes.filter", {bytesOf(rows_.filter), WorldRows::filter_width * sizeof(i32)}},
        {"shapes.geometry", {encode(rows_.geometry, real), WorldRows::geometry_width * r}},
        {"shapes.hull", {bytesOf(rows_.hull), sizeof(i32)}},
        {"shapes.sdf", {bytesOf(rows_.sdf), sizeof(i32)}},
        {"shapes.world", {bytesOf(rows_.shape_world), sizeof(i32)}},
        {"shapes.active", {bytesOf(ones_m), sizeof(i32)}},
        {"shapes.report", {bytesOf(rows_.report), sizeof(i32)}},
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
        // A smaller cone than the materials make has no rows for their torsional or rolling friction.
        if (const u32 cone = coneRows(rows_.materials); cone > tiers_.cone) {
            return Err("the materials make cones of " + std::to_string(cone) + " rows, but the physics tiers step " +
                       std::to_string(tiers_.cone));
        }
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
        std::vector<i32> roots(2 * worlds);
        for (usize w = 0; w < worlds; ++w) {
            const bool own = (2 * w) < rows_.tree_roots.size();
            roots[2 * w] = own ? rows_.tree_roots[2 * w] : rows_.shared_root[0];
            roots[(2 * w) + 1] = own ? rows_.tree_roots[(2 * w) + 1] : rows_.shared_root[1];
        }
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
            {"tree.roots", worlds, bytesOf(roots)},
            {"tree.owners", owners.size(), bytesOf(owners)},
        };
        for (const auto &[name, rows, bytes] : tables) {
            if (auto replaced = step.replace(name, rows, bytes); !replaced) {
                return Err(std::string(name) + ": " + std::move(replaced).unwrap_err());
            }
        }
        step.tables = tables_;
    }

    // The System promotes no solids, so the empty solid table it allocated stands and one group of tets suffices.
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
    std::vector<f64> weights(rows * links * tree::weight_fields, 0.0);
    const usize loop_count = layout.loops;
    const usize coupling_count = layout.couplings;
    const usize tendon_count = layout.tendons;
    std::vector<i32> loops(rows * loop_count * tree::loop_ints, 0);
    std::vector<f64> loop_frames(rows * loop_count * tree::loop_frame_fields, 0.0);
    for (usize at = 0; at < loop_frames.size(); at += tree::loop_frame_fields) {
        loop_frames[at + 3] = 1.0;
        loop_frames[at + 10] = 1.0;
    }
    std::vector<f64> couplings(rows * coupling_count * 2 * dofs, 0.0);
    std::vector<f64> coupling_fields(rows * coupling_count * tree::coupling_fields, 0.0);
    std::vector<f64> tendons(rows * tendon_count * dofs, 0.0);
    std::vector<f64> tendon_fields(rows * tendon_count * tree::tendon_fields, 0.0);
    std::vector<i32> link_rows(rows * links, -1);
    std::vector<f64> inertia(rows * links * tree::inertia_fields, 0.0);
    std::vector<f64> dof_parameters(rows * dofs * tree::dof_fields, 0.0);
    std::vector<f64> actuators(rows * dofs * tree::act_fields, 0.0);
    std::vector<f64> gravity(rows * 3, 0.0);
    for (usize row = 0; row < rows; ++row) {
        std::copy_n(settings_.gravity.data(), 3, gravity.begin() + static_cast<std::ptrdiff_t>(row * 3));
    }
    std::vector<f64> q(rows * configs, 0.0);
    std::vector<f64> v(rows * dofs, 0.0);
    std::vector<f64> force(rows * dofs, 0.0);
    std::vector<f64> command(rows * dofs, 0.0);
    std::vector<f64> wrench(rows * links * 6, 0.0);
    // A command's latency is only a held batch's caller's to write (`control.delay`); packed commands act at once.
    const std::vector<f64> previous(rows * dofs, 0.0);
    const std::vector<f64> delay(rows, 0.0);
    const auto place = [](const auto &values, auto &column, usize row, usize stride) {
        std::copy(values.begin(), values.end(), column.begin() + static_cast<std::ptrdiff_t>(row * stride));
    };
    usize width = 1;
    for (const auto &entry : trees_) {
        width = std::max(width, entry.second.scan ? entry.second.scan->rays.size() : usize{0});
    }
    for (const char *name : {"sensor_layout.rays", "sensors.heights"}) {
        if (auto widened = step.widen(name, width); !widened) {
            return Err(std::string(name) + ": " + std::move(widened).unwrap_err());
        }
    }
    std::vector<i32> sensor_counts(rows * 2, 0);
    std::vector<i32> ray_links(rows, 0);
    std::vector<f64> rays(rows * width * 3, 0.0);
    for (const auto &[root, tree] : trees_) {
        const usize row = *trees.row(root);
        const TreeRow &packed = tree.row;
        sizes[(row * tree::size_fields) + tree::size_links] = static_cast<i32>(packed.linkCount());
        sizes[(row * tree::size_fields) + tree::size_dofs] = static_cast<i32>(packed.dofs);
        sizes[(row * tree::size_fields) + tree::size_configs] = static_cast<i32>(packed.configs);
        if (packed.loopCount() > loop_count || packed.couplingCount() > coupling_count ||
            packed.tendonCount() > tendon_count) {
            return Err("articulation " + world::describe(root) +
                       " has more loops, couplings or tendons than a row of " + "its tier takes");
        }
        sizes[(row * tree::size_fields) + tree::size_loops] = static_cast<i32>(packed.loopCount());
        sizes[(row * tree::size_fields) + tree::size_couplings] = static_cast<i32>(packed.couplingCount());
        sizes[(row * tree::size_fields) + tree::size_tendons] = static_cast<i32>(packed.tendonCount());
        place(packed.joints, joints, row, links * tree::joint_fields);
        place(packed.frames, frames, row, links * tree::frame_fields);
        place(packed.spans, spans, row, links);
        place(packed.dof_links, dof_links, row, dofs);
        place(packed.weights, weights, row, links * tree::weight_fields);
        place(packed.loops, loops, row, loop_count * tree::loop_ints);
        place(packed.loop_frames, loop_frames, row, loop_count * tree::loop_frame_fields);
        place(packed.coupling_fields, coupling_fields, row, coupling_count * tree::coupling_fields);
        place(packed.tendon_fields, tendon_fields, row, tendon_count * tree::tendon_fields);
        // A row's dof coefficients widen to the layout's dofs.
        for (usize side = 0; side < 2 * static_cast<usize>(packed.couplingCount()); ++side) {
            std::copy_n(packed.couplings.begin() + static_cast<std::ptrdiff_t>(side * packed.dofs), packed.dofs,
                        couplings.begin() + static_cast<std::ptrdiff_t>((((row * coupling_count * 2) + side) * dofs)));
        }
        for (usize t = 0; t < packed.tendonCount(); ++t) {
            std::copy_n(packed.tendons.begin() + static_cast<std::ptrdiff_t>(t * packed.dofs), packed.dofs,
                        tendons.begin() + static_cast<std::ptrdiff_t>((((row * tendon_count) + t) * dofs)));
        }
        place(packed.inertia, inertia, row, links * tree::inertia_fields);
        place(packed.dof_parameters, dof_parameters, row, dofs * tree::dof_fields);
        place(packed.actuators, actuators, row, dofs * tree::act_fields);
        place(tree.q, q, row, configs);
        place(tree.v, v, row, dofs);
        place(tree.force, force, row, dofs);
        place(packed.command, command, row, dofs);
        for (u32 link = 0; link < packed.linkCount(); ++link) {
            link_rows[(row * links) + link] = static_cast<i32>(rows_.body_rows.at(packed.entities[link]));
        }
        if (tree.scan) {
            sensor_counts[(row * 2) + 1] = static_cast<i32>(tree.scan->rays.size());
            ray_links[row] = static_cast<i32>(tree.scan->link);
            for (usize k = 0; k < tree.scan->rays.size(); ++k) {
                std::copy_n(tree.scan->rays[k].data(), 3,
                            rays.begin() + static_cast<std::ptrdiff_t>((((row * width) + k) * 3)));
            }
        }
    }
    const std::pair<const char *, std::pair<std::vector<u8>, usize>> columns[] = {
        {"topology.sizes", {bytesOf(sizes), tree::size_fields * sizeof(i32)}},
        {"topology.joints", {bytesOf(joints), links * tree::joint_fields * sizeof(i32)}},
        {"topology.frames", {encode(frames, real), links * tree::frame_fields * r}},
        {"topology.spans", {bytesOf(spans), links * sizeof(i32)}},
        {"topology.dof_links", {bytesOf(dof_links), dofs * sizeof(i32)}},
        {"topology.weights", {encode(weights, real), links * tree::weight_fields * r}},
        {"topology.loops", {bytesOf(loops), loop_count * tree::loop_ints * sizeof(i32)}},
        {"topology.loop_frames", {encode(loop_frames, real), loop_count * tree::loop_frame_fields * r}},
        {"topology.couplings", {encode(couplings, real), coupling_count * 2 * dofs * r}},
        {"topology.coupling_fields", {encode(coupling_fields, real), coupling_count * tree::coupling_fields * r}},
        {"topology.tendons", {encode(tendons, real), tendon_count * dofs * r}},
        {"topology.tendon_fields", {encode(tendon_fields, real), tendon_count * tree::tendon_fields * r}},
        {"parameters.inertia", {encode(inertia, real), links * tree::inertia_fields * r}},
        {"parameters.dofs", {encode(dof_parameters, real), dofs * tree::dof_fields * r}},
        {"parameters.actuators", {encode(actuators, real), dofs * tree::act_fields * r}},
        {"parameters.gravity", {encode(gravity, real), 3 * r}},
        {"tree_state.q", {encode(q, real), configs * r}},
        {"tree_state.v", {encode(v, real), dofs * r}},
        {"control.force", {encode(force, real), dofs * r}},
        {"control.command", {encode(command, real), dofs * r}},
        {"control.wrench", {encode(wrench, real), links * 6 * r}},
        {"control.previous", {encode(previous, real), dofs * r}},
        {"control.delay", {encode(delay, real), r}},
        {"link_rows", {bytesOf(link_rows), links * sizeof(i32)}},
        {"sensor_layout.counts", {bytesOf(sensor_counts), 2 * sizeof(i32)}},
        {"sensor_layout.ray_links", {bytesOf(ray_links), sizeof(i32)}},
        {"sensor_layout.rays", {encode(rays, real), width * 3 * r}},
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
    if (auto trees = storeTrees(world); !trees) {
        return trees;
    }
    return storeReports(world);
}

Result<Unit, std::string> PhysicsSystem::storeReports(Context &world) {
    const auto touched = [](const std::vector<ContactTouch> &touches, world::Entity other) {
        return std::any_of(touches.begin(), touches.end(),
                           [&](const ContactTouch &touch) { return touch.other == other; });
    };
    for (u32 row = 0; row < rows_.shapeCount(); ++row) {
        if (rows_.report[row] == 0) {
            continue;
        }
        const world::Entity entity = rows_.shapes[row];
        std::vector<ContactTouch> touches;
        if (const auto found = touches_.find(entity); found != touches_.end()) {
            touches = std::move(found->second);
        }
        const ContactReport &last = world.get<ContactReport>(entity)->get();
        if (touches.empty() && last.touches.empty() && last.ended.empty()) {
            continue;
        }
        std::vector<world::Entity> ended;
        for (const ContactTouch &touch : last.touches) {
            if (!touched(touches, touch.other)) {
                ended.push_back(touch.other);
            }
        }
        for (ContactTouch &touch : touches) {
            touch.began = !touched(last.touches, touch.other);
        }
        ContactReport &written = world.write<ContactReport>(entity)->get();
        written.touches = std::move(touches);
        written.ended = std::move(ended);
    }
    touches_.clear();
    return Ok(unit);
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
        if (tree.scan && !tree.scan->heights.empty()) {
            const auto scan = world.get<HeightScan>(root);
            if (scan && scan->get().heights != tree.scan->heights) {
                world.write<HeightScan>(root)->get().heights = tree.scan->heights;
            }
        }
        const Articulation &stored = world.get<Articulation>(root)->get();
        tree.known = true;
        tree.written_q = stored.q;
        tree.written_v = stored.v;
    }
    return Ok(unit);
}

namespace {

bool sameDeformable(const Deformable &a, const Deformable &b) {
    return a.kind == b.kind && a.mesh == b.mesh && a.derivation == b.derivation && a.material == b.material &&
           a.mass.has_value() == b.mass.has_value() && (!a.mass || *a.mass == *b.mass) && a.drag == b.drag &&
           a.self_contact == b.self_contact;
}

bool sameAttachments(const std::vector<DeformableAttachment> &a, const std::vector<DeformableAttachment> &b) {
    return std::equal(
        a.begin(), a.end(), b.begin(), b.end(), [](const DeformableAttachment &x, const DeformableAttachment &y) {
            return x.name == y.name && x.low == y.low && x.high == y.high && x.to == y.to && x.stiffness == y.stiffness;
        });
}

} // namespace

Result<Unit, std::string> PhysicsSystem::openDeformables(Context &world, f64 interval, bool repacked) {
    struct Found {
        world::Entity entity;
        const Deformable *deformable{};
        std::vector<DeformableAttachment> attachments;
        i32 world{};
    };
    std::vector<Found> found;
    world.each<Deformable>([&](world::Entity entity, const Deformable &deformable) {
        found.push_back(Found{entity, &deformable, {}, 0});
    });
    if (found.empty() && spawned_.empty()) {
        return Ok(unit);
    }
    std::sort(found.begin(), found.end(), [](const Found &a, const Found &b) { return before(a.entity, b.entity); });
    for (Found &entry : found) {
        if (const auto held = world.get<DeformableAttachments>(entry.entity)) {
            entry.attachments = held->get().attachments;
        }
        entry.world = worldOf(world, entry.entity).value_or(0);
    }
    if (pools_ == nullptr) {
        auto tiers = DeformablePools::tiers(options_.deformable_tiers, options_.deformable_device);
        if (!tiers) {
            return Err(std::move(tiers).unwrap_err());
        }
        auto created = DeformablePools::create(std::move(tiers).unwrap(), 1, options_.deformable_device,
                                               options_.record_deformables);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        pools_ = std::move(created).unwrap();
    }
    bindPools();
    pools_->setResponseDofs(responseDofs());
    // Those that went or changed leave first, so that their rows are free for those that come.
    std::vector<Spawned> kept;
    for (Spawned &spawned : spawned_) {
        const auto match = std::find_if(found.begin(), found.end(),
                                        [&](const Found &entry) { return entry.entity == spawned.entity; });
        if (match != found.end() && match->world == spawned.world &&
            sameDeformable(*match->deformable, spawned.deformable) &&
            sameAttachments(match->attachments, spawned.attachments)) {
            kept.push_back(std::move(spawned));
        } else if (auto gone = pools_->despawn(spawned.id); !gone) {
            return Err("deformable " + world::describe(spawned.entity) + ": " + std::move(gone).unwrap_err());
        }
    }
    spawned_ = std::move(kept);

    // What each deformable that comes spawns from: its holds, and per hold the collider it pins, invalid for one to
    // the world.
    struct Coming {
        const Found *found{};
        DeformableSpawn spawn;
        std::vector<world::Entity> targets;
        std::vector<world::Entity> held_to;
        Eigen::Vector3d low{Eigen::Vector3d::Zero()};
        Eigen::Vector3d high{Eigen::Vector3d::Zero()};
    };
    std::vector<Coming> coming;
    for (const Found &entry : found) {
        if (std::any_of(spawned_.begin(), spawned_.end(),
                        [&](const Spawned &spawned) { return spawned.entity == entry.entity; })) {
            continue;
        }
        const std::string described = "deformable " + world::describe(entry.entity);
        auto derived = asset::AssetService::load<DerivedDeformableAsset>(entry.deformable->derivation);
        auto material = asset::AssetService::load<PhysicsMaterialAsset>(entry.deformable->material);
        if (!derived || !material) {
            return Err(described + ": " + (derived ? material.unwrap_err() : derived.unwrap_err()));
        }
        Coming &next = coming.emplace_back();
        next.found = &entry;
        next.spawn.derived = std::move(derived).unwrap();
        next.spawn.material = *material.unwrap();
        next.spawn.drag = entry.deformable->drag;
        next.spawn.mass = entry.deformable->mass;
        next.spawn.self_contact = entry.deformable->self_contact;
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        if (const auto placed = world.get<WorldFromLocal>(entry.entity)) {
            const auto rigid = transformAs<ColliderPose>(placed->get().transform);
            if (!rigid) {
                return Err(described + " is not placed by a rigid transform");
            }
            rotation = rigid->get().linear();
            next.spawn.position = rigid->get().translation();
        }
        next.spawn.orientation = quaternionOf(rotation);
        const std::vector<Eigen::Vector3d> &rest = next.spawn.derived->rest;
        next.low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::max());
        next.high = -next.low;
        for (const Eigen::Vector3d &point : rest) {
            const Eigen::Vector3d placed = (rotation * point) + next.spawn.position;
            next.low = next.low.cwiseMin(placed);
            next.high = next.high.cwiseMax(placed);
        }
        // A vertex in the boxes of several hard attachments to one place is held once; to two places, not at all.
        std::vector<Option<usize>> hard(rest.size());
        for (const DeformableAttachment &attachment : entry.attachments) {
            const std::string of = described + "'s attachment " + attachment.name;
            std::vector<u32> vertices =
                pointsInBoxes(rest, {geometry::AxisAlignedBound3d(attachment.low, attachment.high)});
            if (vertices.empty()) {
                Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::max());
                Eigen::Vector3d high = -low;
                for (const Eigen::Vector3d &point : rest) {
                    low = low.cwiseMin(point);
                    high = high.cwiseMax(point);
                }
                return Err(utils::format(
                    "{} from ({:.17g}, {:.17g}, {:.17g}) to ({:.17g}, {:.17g}, {:.17g}) holds none of its vertices, "
                    "which lie from ({:.17g}, {:.17g}, {:.17g}) to ({:.17g}, {:.17g}, {:.17g}) at rest",
                    of, attachment.low.x(), attachment.low.y(), attachment.low.z(), attachment.high.x(),
                    attachment.high.y(), attachment.high.z(), low.x(), low.y(), low.z(), high.x(), high.y(), high.z()));
            }
            world::Entity target;
            if (attachment.to.valid()) {
                const auto body = rows_.body_rows.find(attachment.to);
                if (body == rows_.body_rows.end()) {
                    return Err(of + " is to " + world::describe(attachment.to) + ", which is not a body");
                }
                for (u32 row = 0; row < rows_.shapeCount() && !target.valid(); ++row) {
                    if (rows_.shape_body[row] == static_cast<i32>(body->second)) {
                        target = rows_.shapes[row];
                    }
                }
                if (!target.valid()) {
                    return Err(of + " is to " + world::describe(attachment.to) + ", which has no collider");
                }
                if (std::find(next.held_to.begin(), next.held_to.end(), attachment.to) == next.held_to.end()) {
                    next.held_to.push_back(attachment.to);
                }
            }
            if (attachment.stiffness > 0.0) {
                next.spawn.holds.push_back({std::move(vertices), none, attachment.stiffness});
                next.targets.push_back(target);
                continue;
            }
            usize hold = 0;
            while (hold < next.targets.size() &&
                   (next.spawn.holds[hold].stiffness > 0.0 || !(next.targets[hold] == target))) {
                ++hold;
            }
            if (hold == next.targets.size()) {
                next.spawn.holds.push_back({{}, none, 0.0});
                next.targets.push_back(target);
            }
            for (const u32 v : vertices) {
                if (hard[v]) {
                    if (*hard[v] != hold) {
                        return Err(of + " holds vertex " + std::to_string(v) + ", which another holds elsewhere");
                    }
                    continue;
                }
                hard[v] = Option<usize>(hold);
                next.spawn.holds[hold].vertices.push_back(v);
            }
        }
    }

    i32 last = -1;
    for (const Spawned &spawned : spawned_) {
        last = std::max(last, spawned.world);
    }
    for (const Coming &next : coming) {
        last = std::max(last, next.found->world);
    }
    if (last < 0) {
        return Ok(unit);
    }
    const u32 worlds = static_cast<u32>(last) + 1;
    if (auto reserved = pools_->reserve(worlds); !reserved) {
        return reserved;
    }
    if (deformable_worlds_.size() < worlds) {
        deformable_worlds_.resize(worlds);
    }
    auto extents = pools_->extents();
    if (!extents) {
        return Err(std::move(extents).unwrap_err());
    }
    std::vector<Option<Region>> regions(worlds);
    std::vector<std::vector<Coming *>> arrivals(worlds);
    for (u32 w = 0; w < worlds; ++w) {
        const i32 index = static_cast<i32>(w);
        std::vector<Coming *> &arriving = arrivals[w];
        for (Coming &next : coming) {
            if (next.found->world == index) {
                arriving.push_back(&next);
            }
        }
        const auto lives = [&](const Spawned &spawned) { return spawned.world == index; };
        if (deformable_worlds_[w] == nullptr) {
            deformable_worlds_[w] = std::make_unique<CoupledWorld>();
        }
        CoupledWorld &coupled = *deformable_worlds_[w];
        // A pin that no deformable holds to any more frees its slot; the slots after it keep theirs.
        const auto held = [&](world::Entity collider) {
            return std::any_of(spawned_.begin(), spawned_.end(), [&](const Spawned &spawned) {
                return lives(spawned) &&
                       std::find(spawned.pins.begin(), spawned.pins.end(), collider) != spawned.pins.end();
            });
        };
        for (world::Entity &pin : coupled.pinned) {
            if (pin.valid() && !held(pin)) {
                pin = world::Entity{};
            }
        }
        while (!coupled.pinned.empty() && !coupled.pinned.back().valid()) {
            coupled.pinned.pop_back();
        }
        for (const Coming *next : arriving) {
            for (const world::Entity &target : next->targets) {
                if (!target.valid() ||
                    std::find(coupled.pinned.begin(), coupled.pinned.end(), target) != coupled.pinned.end()) {
                    continue;
                }
                const auto free_slot = std::find(coupled.pinned.begin(), coupled.pinned.end(), world::Entity{});
                if (free_slot == coupled.pinned.end()) {
                    coupled.pinned.push_back(target);
                } else {
                    *free_slot = target;
                }
            }
        }
        if (arriving.empty() && std::none_of(spawned_.begin(), spawned_.end(), lives)) {
            continue;
        }
        if (coupled.pinned.size() > pools_->tier().colliders.colliders) {
            return Err(utils::format("the deformables of world {} hold to {} colliders, more than its {} slots", w,
                                     coupled.pinned.size(), pools_->tier().colliders.colliders));
        }
        // Those that stay lie where the last step left them, which is no further than the extent a despawn left.
        const Option<Region> staying =
            std::any_of(spawned_.begin(), spawned_.end(), lives) && w < extents.unwrap().size()
                ? extentRegion(extents.unwrap()[w], pools_->query(), interval, 0.0)
                : none;
        Region region = staying ? *staying
                                : Region{Eigen::Vector3d::Constant(std::numeric_limits<f64>::max()),
                                         Eigen::Vector3d::Constant(-std::numeric_limits<f64>::max()), pools_->query()};
        for (const Coming *next : arriving) {
            region.low = region.low.cwiseMin(next->low);
            region.high = region.high.cwiseMax(next->high);
        }
        regions[w] = Option<Region>(region);
        if (!coupled.gravity || *coupled.gravity != settings_.gravity) {
            if (auto written = pools_->setWorld(w, settings_.gravity, none); !written) {
                return written;
            }
            coupled.gravity = Option<Eigen::Vector3d>(settings_.gravity);
        }
    }
    if (library_ == nullptr) {
        library_ = std::make_unique<Library>();
    }
    auto library = buildLibrary(world, *library_, regions, deformable_worlds_, pools_->tier().library, repacked);
    if (!library) {
        return Err(std::move(library).unwrap_err());
    }
    if (library.unwrap()) {
        if (auto written = pools_->setLibrary(std::move(*library.unwrap())); !written) {
            return written;
        }
    }
    std::unordered_map<world::Entity, u32> shape_rows;
    for (u32 row = 0; row < rows_.shapeCount(); ++row) {
        shape_rows.emplace(rows_.shapes[row], row);
    }
    for (u32 w = 0; w < deformable_worlds_.size(); ++w) {
        CoupledWorld &coupled = *deformable_worlds_[w];
        if (w >= worlds || !regions[w]) {
            coupled.pinned.clear();
        }
        std::vector<i32> pins;
        for (const world::Entity &pin : coupled.pinned) {
            const auto row = pin.valid() ? shape_rows.find(pin) : shape_rows.end();
            if (pin.valid() && row == shape_rows.end()) {
                return Err("held collider " + world::describe(pin) + " is not in world " + std::to_string(w));
            }
            pins.push_back(pin.valid() ? static_cast<i32>(row->second) : -1);
        }
        if (w < pools_->worlds()) {
            if (auto written = pools_->setPins(w, pins); !written) {
                return written;
            }
        }
    }
    // A deformable does not meet the colliders of the bodies it is held to, which the opening reads off the holders.
    const auto hold = [&](Spawned &spawned) -> Result<Unit, std::string> {
        std::vector<i32> holders;
        for (const world::Entity &body : spawned.held_to) {
            if (const auto row = rows_.body_rows.find(body); row != rows_.body_rows.end()) {
                holders.push_back(static_cast<i32>(row->second));
            }
        }
        if (holders == spawned.holders) {
            return Ok(unit);
        }
        spawned.holders = holders;
        return pools_->setHolders(spawned.id, holders);
    };
    for (Spawned &spawned : spawned_) {
        if (auto held = hold(spawned); !held) {
            return held;
        }
    }
    if (auto opened = pools_->open(interval); !opened) {
        return opened;
    }
    // A spawn reads its held slots' frames off their poses, which the opening wrote; the second opening bounds the
    // spawned particles and gives their blocks their ignores.
    bool arrived = false;
    for (u32 w = 0; w < worlds; ++w) {
        const i32 index = static_cast<i32>(w);
        CoupledWorld &coupled = *deformable_worlds_[w];
        for (Coming *next : arrivals[w]) {
            Spawned spawned;
            spawned.entity = next->found->entity;
            for (usize h = 0; h < next->targets.size(); ++h) {
                const world::Entity &target = next->targets[h];
                if (!target.valid()) {
                    continue;
                }
                const auto slot = std::find(coupled.pinned.begin(), coupled.pinned.end(), target);
                next->spawn.holds[h].slot = Option<u32>(static_cast<u32>(slot - coupled.pinned.begin()));
                if (std::find(spawned.pins.begin(), spawned.pins.end(), target) == spawned.pins.end()) {
                    spawned.pins.push_back(target);
                }
            }
            auto id = pools_->spawn(w, next->spawn);
            if (!id) {
                return Err("deformable " + world::describe(spawned.entity) + ": " + std::move(id).unwrap_err());
            }
            spawned.deformable = *next->found->deformable;
            spawned.attachments = next->found->attachments;
            spawned.world = index;
            spawned.id = id.unwrap();
            spawned.held_to = next->held_to;
            if (auto held = hold(spawned); !held) {
                return Err("deformable " + world::describe(spawned.entity) + ": " + std::move(held).unwrap_err());
            }
            spawned_.push_back(std::move(spawned));
            arrived = true;
        }
    }
    std::sort(spawned_.begin(), spawned_.end(),
              [](const Spawned &a, const Spawned &b) { return before(a.entity, b.entity); });
    if (arrived) {
        if (auto opened = pools_->open(interval); !opened) {
            return opened;
        }
    }
    // The slots name rows of this packing, so their entities are read while it lasts.
    return readSelection(*pools_, deformable_worlds_, "deformables");
}

Result<Unit, std::string> PhysicsSystem::reopenDeformables(Context &world, f64 interval, bool repacked) {
    if (spawned_.empty()) {
        return Ok(unit);
    }
    bindPools();
    auto extents = pools_->extents();
    if (!extents) {
        return Err(std::move(extents).unwrap_err());
    }
    i32 last = -1;
    for (const Spawned &spawned : spawned_) {
        last = std::max(last, spawned.world);
    }
    std::vector<Option<Region>> regions(static_cast<usize>(last) + 1);
    for (const Spawned &spawned : spawned_) {
        const usize w = static_cast<usize>(spawned.world);
        if (w < extents.unwrap().size()) {
            regions[w] = extentRegion(extents.unwrap()[w], pools_->query(), interval, 0.0);
        }
    }
    auto library = buildLibrary(world, *library_, regions, deformable_worlds_, pools_->tier().library, repacked);
    if (!library) {
        return Err(std::move(library).unwrap_err());
    }
    if (library.unwrap()) {
        if (auto written = pools_->setLibrary(std::move(*library.unwrap())); !written) {
            return written;
        }
    }
    return pools_->open(interval);
}

Result<Option<ColliderLibrary>, std::string>
PhysicsSystem::buildLibrary(Context &world, Library &library, const std::vector<Option<Region>> &regions,
                            const std::vector<std::unique_ptr<CoupledWorld>> &coupled, u32 capacity, bool repacked) {
    const auto pins = [&](usize w) -> const std::vector<world::Entity> & {
        static const std::vector<world::Entity> none_pinned;
        return w < coupled.size() && coupled[w] != nullptr ? coupled[w]->pinned : none_pinned;
    };
    const auto holds = [](const std::vector<world::Entity> &held, world::Entity entity) {
        return std::find(held.begin(), held.end(), entity) != held.end();
    };
    bool stale = repacked || !library.built || library.regions.size() != regions.size();
    for (usize w = 0; w < regions.size() && !stale; ++w) {
        if (static_cast<bool>(regions[w]) != static_cast<bool>(library.regions[w])) {
            stale = true;
            continue;
        }
        if (!regions[w]) {
            continue;
        }
        const Region &needed = *regions[w];
        const Region &built = *library.regions[w];
        stale = ((needed.low.array() - needed.reach) < built.low.array()).any() ||
                ((needed.high.array() + needed.reach) > built.high.array()).any();
        for (const world::Entity &pin : pins(w)) {
            stale = stale || (pin.valid() && !holds(library.shared, pin) && !holds(library.own[w], pin));
        }
    }
    if (!stale) {
        return Ok(Option<ColliderLibrary>());
    }
    if (repacked) {
        library.meshes.clear();
    }
    // A library holds a world's shapes within its region grown by its size, so the deformables move within it for a
    // while before it is built again; the shapes every world shares lie within every world's.
    std::vector<Option<Region>> built(regions.size());
    Option<Region> every;
    for (usize w = 0; w < regions.size(); ++w) {
        if (!regions[w]) {
            continue;
        }
        const Region &region = *regions[w];
        const Eigen::Vector3d grown =
            ((region.high - region.low) / 2.0).cwiseMax(Eigen::Vector3d::Constant(region.reach)) +
            Eigen::Vector3d::Constant(region.reach);
        Region box{region.low - grown, region.high + grown, 0.0};
        built[w] = Option<Region>(box);
        if (every) {
            box.low = box.low.cwiseMin(every->low);
            box.high = box.high.cwiseMax(every->high);
        }
        every = Option<Region>(box);
    }
    // While held the rows' poses are the device's.
    auto placements = held_ ? heldPoses() : Result<std::vector<BodyPose>, std::string>(Ok(hostPoses(world)));
    if (!placements) {
        return Err(std::move(placements).unwrap_err());
    }
    const std::vector<BodyPose> &poses = placements.unwrap();
    const auto pose = [&](i32 body) -> BodyPose {
        return body < 0 ? BodyPose{1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0} : poses[static_cast<usize>(body)];
    };
    struct Candidate {
        u32 row{};
        bool kept{};
        f64 distance{};
        ColliderMesh mesh;
    };
    std::vector<std::vector<Candidate>> listed(regions.size() + 1);
    for (u32 row = 0; row < rows_.shapeCount() && every; ++row) {
        const i32 owner = rows_.shape_world[row];
        const bool shared = row < rows_.static_shapes && owner == WorldRows::every_world;
        if (!shared && (owner < 0 || static_cast<usize>(owner) >= regions.size() || !built[owner])) {
            continue;
        }
        const Region &region = shared ? *every : *built[owner];
        const world::Entity entity = rows_.shapes[row];
        bool pinned = false;
        for (usize w = 0; w < regions.size(); ++w) {
            if (shared || static_cast<usize>(owner) == w) {
                pinned = pinned || holds(pins(w), entity);
            }
        }
        const i32 kind = rows_.kind[row];
        const auto placed = placedGeometry(
            pose(rows_.shape_body[row]), rows_.geometry.data() + (static_cast<usize>(row) * WorldRows::geometry_width));
        Candidate candidate{
            row,
            pinned || kind == kind::plane,
            (Eigen::Vector3d(placed[3], placed[4], placed[5]) - ((region.low + region.high) / 2.0)).squaredNorm(),
            {}};
        if (kind != kind::plane) {
            const auto collider = world.get<Collider>(entity);
            if (!collider) {
                return Err("shape row " + std::to_string(row) + " has no collider");
            }
            if (kind == kind::mesh || kind == kind::sdf) {
                // A surface's mesh holds its triangles within the region, cropped again when the library is.
                const auto [low, high] = boxInShape(placed.data(), region.low, region.high);
                auto mesh = colliderMesh(collider->get().shape, geometry::AxisAlignedBound3d(low, high));
                if (!mesh) {
                    return Err(std::move(mesh).unwrap_err());
                }
                candidate.mesh = std::move(mesh).unwrap();
                if (candidate.mesh.triangles.empty() && !pinned) {
                    continue;
                }
            } else {
                auto cached = library.meshes.find(entity);
                if (cached == library.meshes.end()) {
                    auto mesh = colliderMesh(collider->get().shape);
                    if (!mesh) {
                        return Err(std::move(mesh).unwrap_err());
                    }
                    cached = library.meshes.emplace(entity, std::move(mesh).unwrap()).first;
                }
                candidate.mesh = cached->second;
            }
        }
        listed[shared ? 0 : static_cast<usize>(owner) + 1].push_back(std::move(candidate));
    }
    // Over the capacity the pinned colliders and the planes stay, then the nearest.
    ColliderLibrary out;
    out.worlds.resize(regions.size());
    library.shared.clear();
    library.own.assign(regions.size(), {});
    for (usize list = 0; list < listed.size(); ++list) {
        std::vector<Candidate> &candidates = listed[list];
        if (candidates.size() > capacity) {
            std::sort(candidates.begin(), candidates.end(), [](const Candidate &a, const Candidate &b) {
                if (a.kept != b.kept) {
                    return a.kept;
                }
                return a.distance != b.distance ? a.distance < b.distance : a.row < b.row;
            });
            if (candidates[capacity].kept) {
                return Err(
                    utils::format("the colliders held to and the planes are more than the library's {}", capacity));
            }
            candidates.resize(capacity);
            std::sort(candidates.begin(), candidates.end(),
                      [](const Candidate &a, const Candidate &b) { return a.row < b.row; });
        }
        std::vector<LibraryEntry> &entries = list == 0 ? out.shared : out.worlds[list - 1];
        std::vector<world::Entity> &held = list == 0 ? library.shared : library.own[list - 1];
        for (Candidate &candidate : candidates) {
            held.push_back(rows_.shapes[candidate.row]);
            entries.push_back(LibraryEntry{static_cast<i32>(candidate.row), std::move(candidate.mesh)});
        }
    }
    library.regions = std::move(built);
    library.built = true;
    return Ok(Option<ColliderLibrary>(std::move(out)));
}

std::pair<std::vector<i32>, std::vector<i32>> PhysicsSystem::slotRows(const CoupledWorld &coupled) const {
    std::unordered_map<world::Entity, u32> shape_rows;
    for (u32 row = 0; row < rows_.shapeCount(); ++row) {
        shape_rows.emplace(rows_.shapes[row], row);
    }
    std::vector<i32> shapes;
    for (const world::Entity &slot : coupled.slots) {
        const auto row = slot.valid() ? shape_rows.find(slot) : shape_rows.end();
        shapes.push_back(row == shape_rows.end() ? -1 : static_cast<i32>(row->second));
    }
    std::vector<i32> bodies;
    for (const world::Entity &body : coupled.bodies) {
        const auto row = body.valid() ? rows_.body_rows.find(body) : rows_.body_rows.end();
        bodies.push_back(row == rows_.body_rows.end() ? -1 : static_cast<i32>(row->second));
    }
    return {std::move(shapes), std::move(bodies)};
}

namespace {

/// A continuum region's half extents along its own axes.
Eigen::Vector3d regionHalf(const ContinuumRegion &region) {
    if (const auto *box = std::get_if<geometry::Box3f>(&region)) {
        return box->halfExtent().cast<f64>();
    }
    if (const auto *sphere = std::get_if<geometry::Sphere3f>(&region)) {
        return Eigen::Vector3d::Constant(sphere->radius());
    }
    const auto *capsule = std::get_if<geometry::Capsule3f>(&region);
    const f64 radius = capsule->radius();
    return {radius, radius, radius + (static_cast<f64>(capsule->length()) / 2.0)};
}

bool sameContinuum(const Continuum &a, const Continuum &b) {
    return a.material == b.material && a.velocity == b.velocity && a.bed == b.bed &&
           a.region.index() == b.region.index() && regionHalf(a.region) == regionHalf(b.region);
}

} // namespace

Result<Unit, std::string> PhysicsSystem::openContinua(Context &world, f64 interval, bool repacked) {
    struct Found {
        world::Entity entity;
        const Continuum *continuum{};
        i32 world{};
    };
    std::vector<Found> found;
    world.each<Continuum>(
        [&](world::Entity entity, const Continuum &continuum) { found.push_back(Found{entity, &continuum, 0}); });
    if (found.empty() && filled_.empty()) {
        return Ok(unit);
    }
    std::sort(found.begin(), found.end(), [](const Found &a, const Found &b) { return before(a.entity, b.entity); });
    for (Found &entry : found) {
        entry.world = worldOf(world, entry.entity).value_or(0);
    }
    if (continuum_pools_ == nullptr) {
        auto tiers = ContinuumPools::tiers(options_.continuum_tiers, options_.continuum_device);
        if (!tiers) {
            return Err(std::move(tiers).unwrap_err());
        }
        auto created = ContinuumPools::create(std::move(tiers).unwrap(), 1, options_.continuum_device);
        if (!created) {
            return Err(std::move(created).unwrap_err());
        }
        continuum_pools_ = std::move(created).unwrap();
        continuum_library_ = std::make_unique<Library>();
    }
    bindPools();
    ContinuumPools &pools = *continuum_pools_;
    // A grid of another spacing samples every region anew, so every continuum fills again; those that went or changed
    // leave first, so that their rows are free for those that come.
    const bool regrid =
        pools.spacing() != settings_.continuum_spacing || pools.perAxis() != settings_.continuum_per_axis;
    std::vector<Filled> kept;
    for (Filled &filled : filled_) {
        const auto match =
            std::find_if(found.begin(), found.end(), [&](const Found &entry) { return entry.entity == filled.entity; });
        if (!regrid && match != found.end() && match->world == filled.world &&
            sameContinuum(*match->continuum, filled.continuum)) {
            kept.push_back(std::move(filled));
        } else if (auto gone = pools.despawn(filled.id); !gone) {
            return Err("continuum " + world::describe(filled.entity) + ": " + std::move(gone).unwrap_err());
        }
    }
    filled_ = std::move(kept);
    if (regrid) {
        if (auto set = pools.setGrid(settings_.continuum_spacing, settings_.continuum_per_axis); !set) {
            return Err("the PhysicsSettings' continuum grid: " + std::move(set).unwrap_err());
        }
    }

    struct Coming {
        const Found *found{};
        ContinuumSpawn spawn;
        Eigen::Vector3d low{Eigen::Vector3d::Zero()};
        Eigen::Vector3d high{Eigen::Vector3d::Zero()};
    };
    std::vector<Coming> coming;
    for (const Found &entry : found) {
        if (std::any_of(filled_.begin(), filled_.end(),
                        [&](const Filled &filled) { return filled.entity == entry.entity; })) {
            continue;
        }
        const std::string described = "continuum " + world::describe(entry.entity);
        auto material = asset::AssetService::load<PhysicsMaterialAsset>(entry.continuum->material);
        if (!material) {
            return Err(described + ": " + material.unwrap_err());
        }
        Coming &next = coming.emplace_back();
        next.found = &entry;
        next.spawn.region = entry.continuum->region;
        next.spawn.material = *material.unwrap();
        next.spawn.velocity = entry.continuum->velocity;
        next.spawn.follows = entry.continuum->bed;
        Eigen::Matrix3d rotation = Eigen::Matrix3d::Identity();
        if (const auto placed = world.get<WorldFromLocal>(entry.entity)) {
            const auto rigid = transformAs<ColliderPose>(placed->get().transform);
            if (!rigid) {
                return Err(described + " is not placed by a rigid transform");
            }
            rotation = rigid->get().linear();
            next.spawn.position = rigid->get().translation();
        }
        next.spawn.orientation = quaternionOf(rotation);
        const Eigen::Vector3d reach = rotation.cwiseAbs() * regionHalf(entry.continuum->region);
        next.low = next.spawn.position - reach;
        next.high = next.spawn.position + reach;
    }

    i32 last = -1;
    for (const Filled &filled : filled_) {
        last = std::max(last, filled.world);
    }
    for (const Coming &next : coming) {
        last = std::max(last, next.found->world);
    }
    if (last < 0) {
        return Ok(unit);
    }
    const u32 worlds = static_cast<u32>(last) + 1;
    if (auto reserved = pools.reserve(worlds); !reserved) {
        return reserved;
    }
    if (continuum_worlds_.size() < worlds) {
        continuum_worlds_.resize(worlds);
    }
    auto extents = pools.extents();
    if (!extents) {
        return Err(std::move(extents).unwrap_err());
    }
    std::vector<Option<Region>> regions = continuumRegions(extents.unwrap(), worlds, interval);
    for (u32 w = 0; w < worlds; ++w) {
        const i32 index = static_cast<i32>(w);
        if (continuum_worlds_[w] == nullptr) {
            continuum_worlds_[w] = std::make_unique<CoupledWorld>();
        }
        CoupledWorld &coupled = *continuum_worlds_[w];
        bool lives = static_cast<bool>(regions[w]);
        Region region = lives ? *regions[w]
                              : Region{Eigen::Vector3d::Constant(std::numeric_limits<f64>::max()),
                                       Eigen::Vector3d::Constant(-std::numeric_limits<f64>::max()), pools.spacing()};
        for (const Coming &next : coming) {
            if (next.found->world == index) {
                region.low = region.low.cwiseMin(next.low);
                region.high = region.high.cwiseMax(next.high);
                lives = true;
            }
        }
        if (!lives) {
            continue;
        }
        regions[w] = Option<Region>(region);
        if (!coupled.gravity || *coupled.gravity != settings_.gravity) {
            if (auto written = pools.setWorld(w, settings_.gravity); !written) {
                return written;
            }
            coupled.gravity = Option<Eigen::Vector3d>(settings_.gravity);
        }
    }
    for (Coming &next : coming) {
        auto id = pools.spawn(static_cast<u32>(next.found->world), next.spawn);
        if (!id) {
            return Err("continuum " + world::describe(next.found->entity) + ": " + std::move(id).unwrap_err());
        }
        Filled filled;
        filled.entity = next.found->entity;
        filled.continuum = *next.found->continuum;
        filled.world = next.found->world;
        filled.id = id.unwrap();
        filled_.push_back(std::move(filled));
    }
    std::sort(filled_.begin(), filled_.end(),
              [](const Filled &a, const Filled &b) { return before(a.entity, b.entity); });
    auto library = buildLibrary(world, *continuum_library_, regions, continuum_worlds_, pools.tier().library, repacked);
    if (!library) {
        return Err(std::move(library).unwrap_err());
    }
    if (library.unwrap()) {
        if (auto written = pools.setLibrary(std::move(*library.unwrap())); !written) {
            return written;
        }
    }
    for (Filled &filled : filled_) {
        if (!filled.continuum.bed) {
            continue;
        }
        const auto entry =
            std::find_if(found.begin(), found.end(), [&](const Found &held) { return held.entity == filled.entity; });
        const auto row = std::find(rows_.bodies.begin(), rows_.bodies.end(), entry->continuum->follow);
        const i32 body = entry->continuum->follow.valid() && row != rows_.bodies.end()
                             ? static_cast<i32>(row - rows_.bodies.begin())
                             : -1;
        if (body != filled.followed) {
            if (auto followed = pools.follow(static_cast<u32>(filled.world), body); !followed) {
                return followed;
            }
            filled.followed = body;
        }
    }
    if (auto opened = pools.open(interval); !opened) {
        return opened;
    }
    return readSelection(pools, continuum_worlds_, "continua");
}

std::vector<Option<PhysicsSystem::Region>>
PhysicsSystem::continuumRegions(const std::vector<Option<CoupledExtent>> &extents, u32 worlds, f64 interval) const {
    std::vector<Option<Region>> regions(worlds);
    const f64 spacing = continuum_pools_->spacing();
    for (const Filled &filled : filled_) {
        const usize w = static_cast<usize>(filled.world);
        if (w >= worlds || w >= extents.size() || regions[w]) {
            continue;
        }
        // A bed's window shifts by a cell, at most a spacing, before its points meet anything.
        const bool bed = std::any_of(filled_.begin(), filled_.end(), [&](const Filled &other) {
            return other.world == filled.world && other.continuum.bed;
        });
        regions[w] = extentRegion(extents[w], spacing, interval, bed ? spacing : 0.0);
    }
    return regions;
}

Result<Unit, std::string> PhysicsSystem::reopenContinua(Context &world, f64 interval, bool repacked) {
    if (filled_.empty()) {
        return Ok(unit);
    }
    bindPools();
    ContinuumPools &pools = *continuum_pools_;
    auto extents = pools.extents();
    if (!extents) {
        return Err(std::move(extents).unwrap_err());
    }
    i32 last = -1;
    for (const Filled &filled : filled_) {
        last = std::max(last, filled.world);
    }
    const std::vector<Option<Region>> regions =
        continuumRegions(extents.unwrap(), static_cast<u32>(last) + 1, interval);
    auto library = buildLibrary(world, *continuum_library_, regions, continuum_worlds_, pools.tier().library, repacked);
    if (!library) {
        return Err(std::move(library).unwrap_err());
    }
    if (library.unwrap()) {
        if (auto written = pools.setLibrary(std::move(*library.unwrap())); !written) {
            return written;
        }
    }
    return pools.open(interval);
}

Result<Unit, std::string> PhysicsSystem::stepDeformables(f64 elapsed) {
    if (spawned_.empty()) {
        return Ok(unit);
    }
    // Rows packed anew within the interval name other shapes and bodies, so each slot and responding body finds its
    // row again by its entity; one that went holds nothing.
    if (deformable_interval_.repacked) {
        for (u32 w = 0; w < deformable_worlds_.size() && w < pools_->worlds(); ++w) {
            const auto [shapes, bodies] = slotRows(*deformable_worlds_[w]);
            if (auto written = pools_->setSlotRows(w, shapes, bodies); !written) {
                return written;
            }
        }
    }
    if (auto stepped = pools_->step(elapsed); !stepped) {
        return Err("the deformables: " + std::move(stepped).unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::storeDeformables(Context &world) {
    if (spawned_.empty()) {
        return Ok(unit);
    }
    for (u32 w = 0; w < deformable_worlds_.size() && w < pools_->worlds(); ++w) {
        const CoupledWorld &coupled = *deformable_worlds_[w];
        auto reactions = pools_->reactions(w);
        if (!reactions) {
            return Err("the deformables of world " + std::to_string(w) + ": " + std::move(reactions).unwrap_err());
        }
        usize live = coupled.slots.size();
        while (live > 0 && !coupled.slots[live - 1].valid()) {
            --live;
        }
        const std::vector<world::Entity> colliders(coupled.slots.begin(),
                                                   coupled.slots.begin() + static_cast<std::ptrdiff_t>(live));
        const std::vector<Eigen::Matrix<f64, 6, 1>> impulses(
            reactions.unwrap().begin(), reactions.unwrap().begin() + static_cast<std::ptrdiff_t>(live));
        for (Spawned &spawned : spawned_) {
            if (spawned.world != static_cast<i32>(w)) {
                continue;
            }
            auto positions = pools_->positions(spawned.id);
            auto velocities = pools_->velocities(spawned.id);
            if (!positions || !velocities) {
                return Err("deformable " + world::describe(spawned.entity) + ": cannot read its step back");
            }
            // A deformable that went within the interval leaves when the next one opens.
            if (!world.get<Deformable>(spawned.entity)) {
                continue;
            }
            DeformableState state{std::move(positions).unwrap(), std::move(velocities).unwrap(), colliders, impulses};
            if (auto written = world.set(spawned.entity, std::move(state)); !written) {
                return written;
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::stepContinua(f64 elapsed) {
    if (filled_.empty() || continuum_pools_ == nullptr) {
        return Ok(unit);
    }
    ContinuumPools &pools = *continuum_pools_;
    // Rows packed anew within the interval name other shapes and bodies, so each slot and responding body finds its
    // row again by its entity; one that went holds nothing.
    if (continuum_interval_.repacked) {
        for (u32 w = 0; w < continuum_worlds_.size() && w < pools.worlds(); ++w) {
            const auto [shapes, bodies] = slotRows(*continuum_worlds_[w]);
            if (auto written = pools.setSlotRows(w, shapes, bodies); !written) {
                return written;
            }
        }
    }
    if (auto stepped = pools.step(elapsed); !stepped) {
        return Err("the continua: " + std::move(stepped).unwrap_err());
    }
    return Ok(unit);
}

Result<Unit, std::string> PhysicsSystem::storeContinua(Context &world) {
    if (filled_.empty() || continuum_pools_ == nullptr) {
        return Ok(unit);
    }
    ContinuumPools &pools = *continuum_pools_;
    for (u32 w = 0; w < continuum_worlds_.size() && w < pools.worlds(); ++w) {
        const CoupledWorld &coupled = *continuum_worlds_[w];
        auto reactions = pools.reactions(w);
        if (!reactions) {
            return Err("the continua of world " + std::to_string(w) + ": " + std::move(reactions).unwrap_err());
        }
        usize live = coupled.slots.size();
        while (live > 0 && !coupled.slots[live - 1].valid()) {
            --live;
        }
        const std::vector<world::Entity> colliders(coupled.slots.begin(),
                                                   coupled.slots.begin() + static_cast<std::ptrdiff_t>(live));
        const std::vector<Eigen::Matrix<f64, 6, 1>> impulses(
            reactions.unwrap().begin(), reactions.unwrap().begin() + static_cast<std::ptrdiff_t>(live));
        for (Filled &filled : filled_) {
            if (filled.world != static_cast<i32>(w)) {
                continue;
            }
            auto positions = pools.positions(filled.id);
            auto velocities = pools.velocities(filled.id);
            if (!positions || !velocities) {
                return Err("continuum " + world::describe(filled.entity) + ": cannot read its step back");
            }
            // A continuum that went within the interval leaves when the next one opens.
            if (!world.get<Continuum>(filled.entity)) {
                continue;
            }
            if (filled.kinds == nullptr || filled.kinds->size() != positions.unwrap().size()) {
                filled.kinds = std::make_shared<const std::vector<i32>>(positions.unwrap().size(), pools.kind());
            }
            ContinuumState state{std::move(positions).unwrap(), std::move(velocities).unwrap(), filled.kinds, colliders,
                                 impulses};
            if (auto written = world.set(filled.entity, std::move(state)); !written) {
                return written;
            }
        }
    }
    return Ok(unit);
}

} // namespace vernon::physics
