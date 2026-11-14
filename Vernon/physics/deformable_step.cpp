#include "physics/deformable_step.h"

#include "geometry/common/polyline.hpp"
#include "geometry/volume_mesh/tet_mesh.h"
#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <type_traits>
#include <utility>

namespace vernon::physics {
namespace {

/// The substep's row fields (deformable_assets.py `layout`), which `load` holds each world file to.
constexpr usize settings_fields = 16;
constexpr usize set_step = 0;
constexpr usize set_plane_normal = 4;
constexpr usize set_plane_offset = 7;
constexpr usize set_contact = 12;
constexpr usize set_decay = 13;
constexpr usize set_query = 14;
constexpr usize pose_fields = 18;
constexpr usize pose_rotation = 0;
constexpr usize pose_position = 9;
constexpr usize pose_linear = 12;
constexpr usize pose_angular = 15;
constexpr usize body_fields = 19;
constexpr usize body_inverse_mass = 0;
constexpr usize body_inverse_inertia = 1;
constexpr usize body_center = 7;
constexpr usize body_linear = 10;
constexpr usize body_turned = 13;
constexpr usize body_pushed = 16;
constexpr usize reaction_fields = 6;

Result<Unit, std::string> checkFields(const nlohmann::json &layout) {
    const std::pair<const char *, usize> constants[] = {
        {"/settings/fields", settings_fields},
        {"/settings/step", set_step},
        {"/settings/plane_normal", set_plane_normal},
        {"/settings/plane_offset", set_plane_offset},
        {"/settings/contact", set_contact},
        {"/settings/decay", set_decay},
        {"/settings/query", set_query},
        {"/triangle/fields", ColliderTables::triangle_fields},
        {"/triangle/corners", 0},
        {"/triangle/edge_owned", 3},
        {"/triangle/vertex_owned", 6},
        {"/pose/fields", pose_fields},
        {"/pose/rotation", pose_rotation},
        {"/pose/position", pose_position},
        {"/pose/linear", pose_linear},
        {"/pose/angular", pose_angular},
        {"/body/fields", body_fields},
        {"/body/inverse_mass", body_inverse_mass},
        {"/body/inverse_inertia", body_inverse_inertia},
        {"/body/center", body_center},
        {"/body/linear", body_linear},
        {"/body/turned", body_turned},
        {"/body/pushed", body_pushed},
    };
    for (const auto &[pointer, value] : constants) {
        const nlohmann::json::json_pointer at(pointer);
        if (!layout.contains(at) || !layout.at(at).is_number_unsigned() || layout.at(at).get<usize>() != value) {
            return Err(std::string("its layout's ") + pointer + " is not " + std::to_string(value));
        }
    }
    return Ok(unit);
}

void putVector(std::vector<f64> &row, usize at, const Eigen::Vector3d &value) {
    row[at] = value.x();
    row[at + 1] = value.y();
    row[at + 2] = value.z();
}

Eigen::Vector3d vectorAt(const std::vector<f64> &row, usize at) { return {row[at], row[at + 1], row[at + 2]}; }

/// `object[field]`, a flat list of numbers, as rows of N.
template <typename Scalar, int N>
Result<std::vector<Eigen::Matrix<Scalar, N, 1>>, std::string> rowsOf(const nlohmann::json &object, const char *field) {
    const auto found = object.find(field);
    if (found == object.end() || !found->is_array() || found->size() % N != 0) {
        return Err(std::string(field) + " is not rows of " + std::to_string(N));
    }
    std::vector<Eigen::Matrix<Scalar, N, 1>> rows(found->size() / N);
    for (usize i = 0; i < found->size(); ++i) {
        const nlohmann::json &value = (*found)[i];
        if (std::is_integral_v<Scalar> ? !value.is_number_integer() : !value.is_number()) {
            return Err(std::string(field) + " holds a value that is not a " +
                       (std::is_integral_v<Scalar> ? "whole number" : "number"));
        }
        rows[i / N][static_cast<Eigen::Index>(i % N)] = value.get<Scalar>();
    }
    return Ok(std::move(rows));
}

/// The layout's render mesh, over `particles` particles.
Result<DeformableRender, std::string> renderOf(const nlohmann::json &layout, u32 particles) {
    const auto found = layout.find("render");
    if (found == layout.end() || !found->is_object()) {
        return Err(std::string("its layout has no render mesh"));
    }
    const nlohmann::json &render = *found;
    auto positions = rowsOf<f32, 3>(render, "positions");
    auto uvs = rowsOf<f32, 2>(render, "uvs");
    auto triangles = rowsOf<i64, 3>(render, "triangles");
    auto corners = rowsOf<i32, 4>(render, "corners");
    auto weights = rowsOf<f32, 4>(render, "weights");
    auto offsets = rowsOf<f32, 3>(render, "offsets");
    auto axes = rowsOf<f32, 3>(render, "axes");
    auto rings = rowsOf<i32, 4>(render, "rings");
    const auto error = [](const auto &rows) { return rows ? nullptr : &rows.unwrap_err(); };
    for (const std::string *failed : {error(positions), error(uvs), error(triangles), error(corners), error(weights),
                                      error(offsets), error(axes), error(rings)}) {
        if (failed != nullptr) {
            return Err("its render mesh's " + *failed);
        }
    }
    DeformableRender mesh;
    mesh.positions = std::move(positions).unwrap();
    mesh.uvs = std::move(uvs).unwrap();
    mesh.embedding = geometry::MeshEmbedding{particles,
                                             std::move(corners).unwrap(),
                                             std::move(weights).unwrap(),
                                             std::move(offsets).unwrap(),
                                             std::move(axes).unwrap(),
                                             std::move(rings).unwrap()};
    if (auto valid = mesh.embedding.validate(); !valid) {
        return Err("its render mesh: " + std::move(valid).unwrap_err());
    }
    const usize points = mesh.positions.size();
    if (mesh.uvs.size() != points || mesh.embedding.pointCount() != points || triangles.unwrap().empty()) {
        return Err(std::string("its render mesh's columns do not span its points, or it has no triangles"));
    }
    for (const Eigen::Matrix<i64, 3, 1> &triangle : triangles.unwrap()) {
        if ((triangle.array() < 0).any() || (triangle.array() >= static_cast<i64>(points)).any()) {
            return Err(std::string("a render triangle names a point that does not exist"));
        }
        for (Eigen::Index k = 0; k < 3; ++k) {
            mesh.triangles.push_back(static_cast<u32>(triangle[k]));
        }
    }
    return Ok(std::move(mesh));
}

/// Checks the layout's simulation mesh over the rest particles: a solid's tets make a `TetMesh` and a rod's strands a
/// `Polyline`; a cloth's triangles are the substep's own.
Result<Unit, std::string> checkMesh(const nlohmann::json &layout, const std::vector<Eigen::Vector3d> &rest) {
    const auto found = layout.find("mesh");
    if (found == layout.end() || !found->is_object() || !found->contains("kind") || !found->at("kind").is_string()) {
        return Err(std::string("its layout has no simulation mesh"));
    }
    const std::string kind = found->at("kind").get<std::string>();
    if (kind == "cloth") {
        return Ok(unit);
    }
    if (kind == "solid") {
        auto tets = rowsOf<i64, 4>(*found, "tets");
        if (!tets) {
            return Err("its mesh's " + std::move(tets).unwrap_err());
        }
        std::vector<std::array<u32, 4>> corners;
        for (const Eigen::Matrix<i64, 4, 1> &tet : tets.unwrap()) {
            if ((tet.array() < 0).any()) {
                return Err(std::string("a tet names a negative particle"));
            }
            corners.push_back({static_cast<u32>(tet[0]), static_cast<u32>(tet[1]), static_cast<u32>(tet[2]),
                               static_cast<u32>(tet[3])});
        }
        auto mesh = geometry::TetMesh::create(rest, std::move(corners));
        if (!mesh) {
            return Err("its tets: " + std::move(mesh).unwrap_err());
        }
        return Ok(unit);
    }
    if (kind == "rod") {
        auto strands = rowsOf<i64, 1>(*found, "strands");
        if (!strands) {
            return Err("its mesh's " + std::move(strands).unwrap_err());
        }
        std::vector<u32> offsets;
        for (const Eigen::Matrix<i64, 1, 1> &offset : strands.unwrap()) {
            if (offset[0] < 0) {
                return Err(std::string("a strand starts at a negative particle"));
            }
            offsets.push_back(static_cast<u32>(offset[0]));
        }
        auto line = geometry::Polyline::create(rest, std::move(offsets));
        if (!line) {
            return Err("its strands: " + std::move(line).unwrap_err());
        }
        return Ok(unit);
    }
    return Err("its mesh is a " + kind + ", not a cloth, solid or rod");
}

} // namespace

Result<std::unique_ptr<DeformableStep>, std::string> DeformableStep::load(const std::filesystem::path &world_file) {
    const auto failed = [&](const std::string &error) -> Result<std::unique_ptr<DeformableStep>, std::string> {
        return Err(world_file.string() + ": " + error);
    };
    auto text = utils::readFile(world_file);
    if (!text) {
        return Err(std::move(text).unwrap_err());
    }
    const nlohmann::json world = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!world.is_object() || !world.contains("id") || !world.contains("layout") || !world.at("layout").is_object()) {
        return failed("not a cooked deformable");
    }
    const nlohmann::json &layout = world.at("layout");
    if (auto checked = checkFields(layout); !checked) {
        return failed(std::move(checked).unwrap_err());
    }
    std::unique_ptr<DeformableStep> step(new DeformableStep());
    step->particles_ = layout.value("particles", 0U);
    step->reacting_ = layout.value("reacting", false);
    step->drag_ = layout.value("drag", 0.0);
    if (step->particles_ == 0) {
        return failed("a cooked deformable has particles");
    }
    auto render = renderOf(layout, step->particles_);
    if (!render) {
        return failed(std::move(render).unwrap_err());
    }
    step->render_ = std::make_shared<const DeformableRender>(std::move(render).unwrap());
    const nlohmann::json capacity = layout.value("capacity", nlohmann::json::object());
    step->capacity_ = ColliderCapacity{capacity.value("colliders", 0U), capacity.value("vertices", 0U),
                                       capacity.value("triangles", 0U), capacity.value("nodes", 0U),
                                       capacity.value("neighbors", 0U), capacity.value("bodies", 0U)};
    auto batch = BatchPhysics::load(world.at("id").get<std::string>(), world_file);
    if (!batch) {
        return Err(std::move(batch).unwrap_err());
    }
    step->batch_ = std::move(batch).unwrap();
    auto rest = step->points("state.x");
    if (!rest) {
        return failed(std::move(rest).unwrap_err());
    }
    if (auto checked = checkMesh(layout, rest.unwrap()); !checked) {
        return failed(std::move(checked).unwrap_err());
    }
    auto settings = step->batch_->readReals("settings");
    if (!settings || settings.unwrap().size() != settings_fields) {
        return failed("its settings are not a row of " + std::to_string(settings_fields));
    }
    step->settings_ = std::move(settings).unwrap();
    step->substep_ = step->settings_[set_step];
    step->longest_substep_ = step->substep_;
    if (!(step->longest_substep_ > 0.0)) {
        return failed("its cooked substep is not positive");
    }
    if (step->settings_[set_contact] > 0.0) {
        step->ground_ =
            DeformableGround{vectorAt(step->settings_, set_plane_normal), step->settings_[set_plane_offset]};
    }
    return Ok(std::move(step));
}

f64 DeformableStep::query() const { return settings_[set_query]; }

Result<Unit, std::string> DeformableStep::place(const utils::RigidTransform<f64, 3> &pose) {
    auto rest = batch_->readReals("state.x");
    if (!rest) {
        return Err(std::move(rest).unwrap_err());
    }
    std::vector<f64> placed = std::move(rest).unwrap();
    for (usize at = 0; at + 3 <= placed.size(); at += 3) {
        putVector(placed, at, pose.mapPoint(vectorAt(placed, at)));
    }
    // Every position the substep starts from or aims at moves with the mesh; the velocities are zero.
    for (const char *name : {"state.x", "state.previous", "state.inertial", "state.lagged"}) {
        if (batch_->find(name) == nullptr) {
            continue;
        }
        if (auto written = batch_->writeReals(name, placed); !written) {
            return written;
        }
    }
    if (batch_->find("state.v") != nullptr) {
        return batch_->writeReals("state.v", std::vector<f64>(placed.size(), 0.0));
    }
    return Ok(unit);
}

Result<Unit, std::string> DeformableStep::setColliders(const ColliderTables &tables) {
    const ColliderCapacity &c = tables.capacity;
    if (c.colliders != capacity_.colliders || c.vertices != capacity_.vertices || c.triangles != capacity_.triangles ||
        c.nodes != capacity_.nodes || c.neighbors != capacity_.neighbors || c.bodies != capacity_.bodies) {
        return Err(std::string("the collider tables are not built for the deformable's capacity"));
    }
    const auto reals = [&](const char *name, const std::vector<f64> &values) -> Result<Unit, std::string> {
        return batch_->find(name) == nullptr ? Result<Unit, std::string>(Ok(unit)) : batch_->writeReals(name, values);
    };
    const auto ints = [&](const char *name, const std::vector<i32> &values) -> Result<Unit, std::string> {
        if (batch_->find(name) == nullptr) {
            return Ok(unit);
        }
        return batch_->write(name, values.data(), values.size() * sizeof(i32));
    };
    for (const auto &[name, values] :
         {std::pair{"colliders.vertices", &tables.vertices}, std::pair{"colliders.sides", &tables.sides},
          std::pair{"colliders.bounds", &tables.bounds}}) {
        if (auto written = reals(name, *values); !written) {
            return written;
        }
    }
    for (const auto &[name, values] :
         {std::pair{"colliders.triangles", &tables.triangles},
          std::pair{"colliders.neighbor_offsets", &tables.neighbor_offsets},
          std::pair{"colliders.neighbors", &tables.neighbors}, std::pair{"colliders.links", &tables.links},
          std::pair{"colliders.roots", &tables.roots}, std::pair{"body_offsets", &tables.body_offsets},
          std::pair{"body_members", &tables.body_members}}) {
        if (auto written = ints(name, *values); !written) {
            return written;
        }
    }
    colliders_ = tables.colliders;
    bodies_ = tables.bodies;
    return Ok(unit);
}

Result<Unit, std::string> DeformableStep::step(f64 time_step, const std::vector<ColliderMotion> &motion,
                                               const std::vector<RespondingBody> &bodies,
                                               const Option<DeformableGround> &ground) {
    if (motion.size() != colliders_ || bodies.size() != bodies_) {
        return Err(std::string("a deformable step moves each of its colliders and starts each responding body"));
    }
    const bool responds =
        std::any_of(bodies.begin(), bodies.end(), [](const RespondingBody &body) { return body.inverse_mass > 0.0; });
    const f64 longest = responds ? std::min(longest_substep_, longest_coupled_substep) : longest_substep_;
    // A relative slack keeps a step the longest substep's multiple from rounding up to one more substep.
    const u32 substeps = std::max(1U, static_cast<u32>(std::ceil(time_step / longest * (1.0 - 1e-9))));
    const f64 substep = time_step / substeps;
    const bool same_ground =
        static_cast<bool>(ground) == static_cast<bool>(ground_) && (!ground || *ground == *ground_);
    if (substep != substep_ || !same_ground) {
        settings_[set_step] = substep;
        settings_[set_decay] = std::exp(-drag_ * substep);
        settings_[set_contact] = ground ? 1.0 : 0.0;
        putVector(settings_, set_plane_normal, ground ? ground->normal : Eigen::Vector3d::UnitZ());
        settings_[set_plane_offset] = ground ? ground->offset : 0.0;
        if (auto written = batch_->writeReals("settings", settings_); !written) {
            return written;
        }
        substep_ = substep;
        ground_ = ground;
    }
    if (capacity_.colliders > 0) {
        // The slots past the live colliders hold empty trees; their motion only needs to be a frame.
        std::vector<f64> rows(static_cast<usize>(capacity_.colliders) * pose_fields, 0.0);
        for (usize c = 0; c < capacity_.colliders; ++c) {
            const ColliderMotion still;
            const ColliderMotion &moved = c < motion.size() ? motion[c] : still;
            const usize at = c * pose_fields;
            for (int row = 0; row < 3; ++row) {
                for (int col = 0; col < 3; ++col) {
                    rows[at + pose_rotation + (3 * row) + col] = moved.rotation(row, col);
                }
            }
            putVector(rows, at + pose_position, moved.origin);
            putVector(rows, at + pose_linear, moved.linear);
            putVector(rows, at + pose_angular, moved.angular);
        }
        if (auto written = batch_->writeReals("colliders.motion", rows); !written) {
            return written;
        }
        if (reacting_) {
            const std::vector<f64> cleared(static_cast<usize>(capacity_.colliders) * reaction_fields, 0.0);
            if (auto written = batch_->writeReals("reactions", cleared); !written) {
                return written;
            }
        }
    }
    if (capacity_.bodies > 0 && batch_->find("bodies") != nullptr) {
        std::vector<f64> rows(static_cast<usize>(capacity_.bodies) * body_fields, 0.0);
        for (usize b = 0; b < bodies.size(); ++b) {
            const usize at = b * body_fields;
            const RespondingBody &body = bodies[b];
            rows[at + body_inverse_mass] = body.inverse_mass;
            const Eigen::Matrix3d &i = body.inverse_inertia;
            const f64 inertia[] = {i(0, 0), i(1, 1), i(2, 2), i(0, 1), i(0, 2), i(1, 2)};
            std::copy(std::begin(inertia), std::end(inertia),
                      rows.begin() + static_cast<std::ptrdiff_t>(at + body_inverse_inertia));
            putVector(rows, at + body_center, body.center);
            putVector(rows, at + body_linear, body.linear);
            putVector(rows, at + body_turned, body.turned);
            putVector(rows, at + body_pushed, body.pushed);
        }
        if (auto written = batch_->writeReals("bodies", rows); !written) {
            return written;
        }
    }
    for (u32 substep_index = 0; substep_index < substeps; ++substep_index) {
        if (auto ran = batch_->step(); !ran) {
            return ran;
        }
    }
    return Ok(unit);
}

Result<std::vector<Eigen::Vector3d>, std::string> DeformableStep::points(const std::string &name) const {
    auto values = batch_->readReals(name);
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    if (values.unwrap().size() != 3 * static_cast<usize>(particles_)) {
        return Err(name + " does not hold " + std::to_string(particles_) + " particles");
    }
    std::vector<Eigen::Vector3d> points(particles_);
    for (u32 p = 0; p < particles_; ++p) {
        points[p] = vectorAt(values.unwrap(), 3 * static_cast<usize>(p));
    }
    return Ok(std::move(points));
}

Result<std::vector<Eigen::Vector3d>, std::string> DeformableStep::positions() const { return points("state.x"); }

Result<std::vector<Eigen::Vector3d>, std::string> DeformableStep::velocities() const { return points("state.v"); }

Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> DeformableStep::reactions() const {
    std::vector<Eigen::Matrix<f64, 6, 1>> reactions(colliders_, Eigen::Matrix<f64, 6, 1>::Zero());
    if (!reacting_ || reactions.empty()) {
        return Ok(std::move(reactions));
    }
    auto values = batch_->readReals("reactions");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    for (usize c = 0; c < reactions.size(); ++c) {
        for (usize k = 0; k < reaction_fields; ++k) {
            reactions[c][static_cast<Eigen::Index>(k)] = values.unwrap()[(c * reaction_fields) + k];
        }
    }
    return Ok(std::move(reactions));
}

Result<std::vector<RespondingBody>, std::string> DeformableStep::respondingBodies() const {
    std::vector<RespondingBody> bodies(bodies_);
    if (bodies.empty()) {
        return Ok(std::move(bodies));
    }
    auto values = batch_->readReals("bodies");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    const std::vector<f64> &rows = values.unwrap();
    for (usize b = 0; b < bodies.size(); ++b) {
        const usize at = b * body_fields;
        RespondingBody &body = bodies[b];
        body.inverse_mass = rows[at + body_inverse_mass];
        const f64 *i = rows.data() + at + body_inverse_inertia;
        body.inverse_inertia << i[0], i[3], i[4], i[3], i[1], i[5], i[4], i[5], i[2];
        body.center = vectorAt(rows, at + body_center);
        body.linear = vectorAt(rows, at + body_linear);
        body.turned = vectorAt(rows, at + body_turned);
        body.pushed = vectorAt(rows, at + body_pushed);
    }
    return Ok(std::move(bodies));
}

Result<std::vector<ColliderMotion>, std::string> DeformableStep::ends() const {
    std::vector<ColliderMotion> ends(colliders_);
    if (ends.empty()) {
        return Ok(std::move(ends));
    }
    auto values = batch_->readReals("colliders.motion");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    const std::vector<f64> &rows = values.unwrap();
    for (usize c = 0; c < ends.size(); ++c) {
        const usize at = c * pose_fields;
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                ends[c].rotation(row, col) = rows[at + pose_rotation + (3 * row) + col];
            }
        }
        ends[c].origin = vectorAt(rows, at + pose_position);
        ends[c].linear = vectorAt(rows, at + pose_linear);
        ends[c].angular = vectorAt(rows, at + pose_angular);
    }
    return Ok(std::move(ends));
}

} // namespace vernon::physics
