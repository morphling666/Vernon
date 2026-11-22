#include "physics/pool_tables.h"

#include "utils/file_io.h"
#include "utils/format.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <tuple>

namespace vernon::physics {

RowRanges::RowRanges(u32 capacity) : capacity_(capacity) {
    if (capacity > 0) {
        free_.emplace_back(0, capacity);
    }
}

Option<u32> RowRanges::take(u32 count) {
    if (count == 0) {
        return Option<u32>(0U);
    }
    for (auto range = free_.begin(); range != free_.end(); ++range) {
        if (range->second < count) {
            continue;
        }
        const u32 start = range->first;
        if (range->second == count) {
            free_.erase(range);
        } else {
            *range = {start + count, range->second - count};
        }
        return Option<u32>(start);
    }
    return none;
}

void RowRanges::give(u32 start, u32 count) {
    if (count == 0) {
        return;
    }
    free_.emplace_back(start, count);
    std::sort(free_.begin(), free_.end());
    std::vector<std::pair<u32, u32>> merged;
    for (const auto &[first, size] : free_) {
        if (!merged.empty() && merged.back().first + merged.back().second == first) {
            merged.back().second += size;
        } else {
            merged.emplace_back(first, size);
        }
    }
    free_ = std::move(merged);
}

bool LayoutFields::has(const std::string &pointer, bool found) {
    if (!found && missing_.empty()) {
        missing_ = pointer;
    }
    return found;
}

u32 LayoutFields::operator()(const std::string &pointer) {
    const nlohmann::json::json_pointer at(pointer);
    if (!has(pointer, document_.contains(at) && document_.at(at).is_number_unsigned())) {
        return 0;
    }
    return document_.at(at).get<u32>();
}

i32 LayoutFields::integer(const std::string &pointer) {
    const nlohmann::json::json_pointer at(pointer);
    if (!has(pointer, document_.contains(at) && document_.at(at).is_number_integer())) {
        return 0;
    }
    return document_.at(at).get<i32>();
}

f64 LayoutFields::real(const std::string &pointer) {
    const nlohmann::json::json_pointer at(pointer);
    if (!has(pointer, document_.contains(at) && document_.at(at).is_number())) {
        return 0.0;
    }
    return document_.at(at).get<f64>();
}

Result<nlohmann::json, std::string> readTierDocument(const std::filesystem::path &file) {
    auto text = utils::readFile(file);
    if (!text) {
        return Err(std::move(text).unwrap_err());
    }
    nlohmann::json document = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!document.is_object() || !document.contains("layout") || !document.at("layout").is_object()) {
        return Err(file.string() + " is not a pool tier's world file");
    }
    return Ok(std::move(document));
}

std::array<f64, 9> poseRotation(const std::array<f64, 4> &orientation) {
    f64 w = orientation[0];
    f64 x = orientation[1];
    f64 y = orientation[2];
    f64 z = orientation[3];
    const f64 length = std::sqrt((w * w) + (x * x) + (y * y) + (z * z));
    w = w / length;
    x = x / length;
    y = y / length;
    z = z / length;
    return {1 - (2 * ((y * y) + (z * z))), 2 * ((x * y) - (w * z)),       2 * ((x * z) + (w * y)),
            2 * ((x * y) + (w * z)),       1 - (2 * ((x * x) + (z * z))), 2 * ((y * z) - (w * x)),
            2 * ((x * z) - (w * y)),       2 * ((y * z) + (w * x)),       1 - (2 * ((x * x) + (y * y)))};
}

Eigen::Vector3d vectorAt(const std::vector<f64> &values, usize at) {
    return {values[at], values[at + 1], values[at + 2]};
}

void putVector(std::vector<f64> &values, usize at, const Eigen::Vector3d &value) {
    values[at] = value.x();
    values[at + 1] = value.y();
    values[at + 2] = value.z();
}

Result<Unit, std::string> putRows(BatchPhysics &batch, const std::string &name, const std::vector<f64> &values,
                                  std::vector<u64> shape) {
    const BatchStorage *storage = batch.find(name);
    if (storage == nullptr) {
        return Err("the tier has no storage " + name);
    }
    if (storage->shape == shape) {
        return batch.writeReals(name, values);
    }
    std::vector<u8> bytes;
    if (storage->dtype == VERNON_DATA_F64) {
        bytes.resize(values.size() * sizeof(f64));
        std::memcpy(bytes.data(), values.data(), bytes.size());
    } else {
        std::vector<f32> narrowed(values.begin(), values.end());
        bytes.resize(narrowed.size() * sizeof(f32));
        std::memcpy(bytes.data(), narrowed.data(), bytes.size());
    }
    return batch.resize(name, std::move(shape), bytes.data(), bytes.size());
}

Result<Unit, std::string> putRows(BatchPhysics &batch, const std::string &name, const std::vector<i32> &values,
                                  std::vector<u64> shape) {
    const BatchStorage *storage = batch.find(name);
    if (storage == nullptr) {
        return Err("the tier has no storage " + name);
    }
    if (storage->shape == shape) {
        return batch.write(name, values.data(), values.size() * sizeof(i32));
    }
    return batch.resize(name, std::move(shape), values.data(), values.size() * sizeof(i32));
}

namespace {

/// The leading extent of storage `name`, 0 without it.
u32 rowsOf(const BatchPhysics &batch, const char *name) {
    const BatchStorage *storage = batch.find(name);
    return storage == nullptr || storage->shape.empty() ? 0 : static_cast<u32>(storage->shape.front());
}

} // namespace

Result<Unit, std::string> writeLibraryTables(BatchPhysics &batch, const ColliderLibrary &library, u32 worlds,
                                             u32 per_world, bool normals) {
    if (library.worlds.size() > worlds) {
        return Err(utils::format("a collider library of {} worlds for the tier's {}", library.worlds.size(), worlds));
    }
    if (library.shared.size() > per_world ||
        std::any_of(library.worlds.begin(), library.worlds.end(),
                    [&](const std::vector<LibraryEntry> &own) { return own.size() > per_world; })) {
        return Err(utils::format("a collider library holds more than the tier's {} entries per world", per_world));
    }
    // The pooled tables' capacity is the storages': every entry's mesh within them.
    const ColliderCapacity pooled{rowsOf(batch, "library.shapes"),      rowsOf(batch, "colliders.vertices"),
                                  rowsOf(batch, "colliders.triangles"), rowsOf(batch, "colliders.links"),
                                  rowsOf(batch, "colliders.neighbors"), 0};
    std::vector<const ColliderMesh *> meshes;
    std::vector<i32> shapes(std::max<u32>(pooled.colliders, 1), -1);
    std::vector<i32> offsets(static_cast<usize>(worlds) + 2, 0);
    const auto add = [&](const std::vector<LibraryEntry> &listed) {
        for (const LibraryEntry &entry : listed) {
            shapes[meshes.size()] = entry.shape;
            meshes.push_back(&entry.mesh);
        }
    };
    add(library.shared);
    offsets[1] = static_cast<i32>(meshes.size());
    for (u32 w = 0; w < worlds; ++w) {
        if (w < library.worlds.size()) {
            add(library.worlds[w]);
        }
        offsets[w + 2] = static_cast<i32>(meshes.size());
    }
    auto built = colliderTables(meshes, {}, pooled);
    if (!built) {
        return Err(std::move(built).unwrap_err());
    }
    const ColliderTables &tables = built.unwrap();
    for (const auto &[name, values] :
         {std::pair{"colliders.vertices", &tables.vertices}, std::pair{"colliders.sides", &tables.sides},
          std::pair{"colliders.bounds", &tables.bounds}}) {
        if (auto written = batch.writeReals(name, *values); !written) {
            return written;
        }
    }
    using Named = std::pair<const char *, const std::vector<i32> *>;
    for (const auto &[name, values] : {Named{"colliders.triangles", &tables.triangles},
                                       Named{"colliders.neighbor_offsets", &tables.neighbor_offsets},
                                       Named{"colliders.neighbors", &tables.neighbors},
                                       Named{"colliders.links", &tables.links}, Named{"library.roots", &tables.roots},
                                       Named{"library.shapes", &shapes}, Named{"library.offsets", &offsets}}) {
        if (auto written = batch.write(name, values->data(), values->size() * sizeof(i32)); !written) {
            return written;
        }
    }
    if (!normals) {
        return Ok(unit);
    }
    std::vector<f64> edges(static_cast<usize>(std::max<u32>(pooled.triangles, 1)) * 9, 0.0);
    std::vector<f64> corners(static_cast<usize>(std::max<u32>(pooled.vertices, 1)) * 3, 0.0);
    pseudoNormals(meshes, edges, corners);
    for (const auto &[name, values] : {std::pair{"normals.edges", &edges}, std::pair{"normals.corners", &corners}}) {
        if (auto written = batch.writeReals(name, *values); !written) {
            return written;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> CoupledRigidRows::validate() const {
    const usize bodies = rest.size();
    const usize shapes = shape_body.size();
    if (q.size() != bodies * 7 || v.size() != bodies * 6 || asleep.size() != bodies || inertia.size() != bodies * 10 ||
        link.size() != bodies * 2 || link_columns == 0 ||
        link_poses.size() % (static_cast<usize>(link_columns) * 7) != 0 || shape_kind.size() != shapes ||
        geometry.size() != shapes * 10 || shape_friction.size() != shapes) {
        return Err(std::string("the coupled rigid rows are not rows of their bodies and shapes"));
    }
    return Ok(unit);
}

Result<Unit, std::string> writeRigidRows(BatchPhysics &batch, const CoupledRigidRows &r) {
    if (auto valid = r.validate(); !valid) {
        return valid;
    }
    const u64 bodies = std::max<u64>(r.rest.size(), 1);
    const u64 shapes = std::max<u64>(r.shape_body.size(), 1);
    const u64 columns = r.link_columns;
    const u64 links = std::max<u64>(r.link_poses.size() / (columns * 7), 1);
    const auto padded = [](std::vector<f64> values, u64 size) {
        values.resize(size, 0.0);
        return values;
    };
    const auto padded_ints = [](std::vector<i32> values, u64 size) {
        values.resize(size, -1);
        return values;
    };
    std::vector<f64> q = padded(r.q, bodies * 7);
    if (r.rest.empty()) {
        q[0] = 1.0;
    }
    for (const auto &[name, values, shape] :
         {std::tuple{"rigid.q", q, std::vector<u64>{bodies, 7}},
          std::tuple{"rigid.v", padded(r.v, bodies * 6), std::vector<u64>{bodies, 6}},
          std::tuple{"rigid.rest", padded(r.rest, bodies), std::vector<u64>{bodies}},
          std::tuple{"rigid.inertia", padded(r.inertia, bodies * 10), std::vector<u64>{bodies, 10}},
          std::tuple{"rigid.link_poses", padded(r.link_poses, links * columns * 7),
                     std::vector<u64>{links, columns, 7}},
          std::tuple{"rigid.geometry", padded(r.geometry, shapes * 10), std::vector<u64>{shapes, 10}}}) {
        if (auto written = putRows(batch, name, values, shape); !written) {
            return written;
        }
    }
    // A deformable tier's contact takes the particles' friction alone and has no shape friction.
    if (batch.find("rigid.shape_friction") != nullptr) {
        if (auto written = putRows(batch, "rigid.shape_friction", padded(r.shape_friction, shapes), {shapes});
            !written) {
            return written;
        }
    }
    std::vector<i32> asleep = r.asleep;
    asleep.resize(bodies, 0);
    for (const auto &[name, values, shape] :
         {std::tuple{"rigid.asleep", asleep, std::vector<u64>{bodies}},
          std::tuple{"rigid.link", padded_ints(r.link, bodies * 2), std::vector<u64>{bodies, 2}},
          std::tuple{"rigid.shape_body", padded_ints(r.shape_body, shapes), std::vector<u64>{shapes}},
          std::tuple{"rigid.shape_kind", padded_ints(r.shape_kind, shapes), std::vector<u64>{shapes}}}) {
        if (auto written = putRows(batch, name, values, shape); !written) {
            return written;
        }
    }
    return Ok(unit);
}

Result<std::vector<BodyResponse>, std::string> readResponses(const BatchPhysics &batch, const CoupledRigidRows &rigid,
                                                             u32 per_world, bool wrenches) {
    std::vector<BodyResponse> responses;
    if (per_world == 0 || rigid.rest.empty()) {
        return Ok(std::move(responses));
    }
    auto rows = batch.read<i32>("coupling.body_rows");
    auto q = batch.readReals("rigid.q");
    auto v = batch.readReals("rigid.v");
    auto rest = batch.readReals("rigid.rest");
    auto asleep = batch.read<i32>("rigid.asleep");
    auto wrench = batch.readReals("coupling.wrench");
    if (!rows || !q || !v || !rest || !asleep || !wrench) {
        return Err(std::string("cannot read the responding bodies back"));
    }
    for (usize g = 0; g < rows.unwrap().size(); ++g) {
        const i32 body = rows.unwrap()[g];
        const usize b = static_cast<usize>(body);
        if (body < 0 || b >= rigid.rest.size()) {
            continue;
        }
        BodyResponse &response = responses.emplace_back();
        response.world = static_cast<u32>(g / per_world);
        response.body = body;
        std::copy_n(q.unwrap().begin() + static_cast<std::ptrdiff_t>(7 * b), 7, response.q.begin());
        std::copy_n(v.unwrap().begin() + static_cast<std::ptrdiff_t>(6 * b), 6, response.v.begin());
        response.rest = rest.unwrap()[b];
        response.asleep = asleep.unwrap()[b];
        if (wrenches) {
            for (Eigen::Index k = 0; k < 6; ++k) {
                response.wrench[k] = wrench.unwrap()[(6 * g) + static_cast<usize>(k)];
            }
        }
    }
    return Ok(std::move(responses));
}

Result<std::vector<i32>, std::string> worldRows(const BatchPhysics &batch, const std::string &name, u32 world,
                                                u32 count) {
    std::vector<i32> rows(count, -1);
    const BatchStorage *storage = batch.find(name);
    if (count == 0 || storage == nullptr || (static_cast<usize>(world) + 1) * count * sizeof(i32) > storage->bytes) {
        return Ok(std::move(rows));
    }
    if (auto read = batch.readRange(name, rows.data(), rows.size() * sizeof(i32),
                                    static_cast<usize>(world) * count * sizeof(i32));
        !read) {
        return Err(std::move(read).unwrap_err());
    }
    return Ok(std::move(rows));
}

Result<Unit, std::string> writeSlotRows(BatchPhysics &batch, u32 world, const ColliderCapacity &c,
                                        const std::vector<i32> &shapes, const std::vector<i32> &bodies) {
    if (shapes.size() != c.colliders || bodies.size() != c.bodies) {
        return Err(
            utils::format("world {}'s slot rows are not its {} slots' and {} bodies'", world, c.colliders, c.bodies));
    }
    const usize first = static_cast<usize>(world) * c.colliders;
    if (c.colliders > 0) {
        auto roots = batch.read<i32>("colliders.roots");
        if (!roots) {
            return Err(std::move(roots).unwrap_err());
        }
        std::vector<i32> &all = roots.unwrap();
        for (usize slot = 0; slot < shapes.size(); ++slot) {
            if (shapes[slot] < 0) {
                all[2 * (first + slot)] = 0;
                all[(2 * (first + slot)) + 1] = 0;
            }
        }
        if (auto written = batch.write("colliders.roots", all.data(), all.size() * sizeof(i32)); !written) {
            return written;
        }
        if (auto written = batch.writeRange("coupling.slot_shapes", shapes.data(), shapes.size() * sizeof(i32),
                                            first * sizeof(i32));
            !written) {
            return written;
        }
    }
    if (c.bodies == 0) {
        return Ok(unit);
    }
    return batch.writeRange("coupling.body_rows", bodies.data(), bodies.size() * sizeof(i32),
                            static_cast<usize>(world) * c.bodies * sizeof(i32));
}

Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> readReactions(const BatchPhysics &batch, u32 world,
                                                                         u32 slots) {
    constexpr usize fields = 6;
    std::vector<Eigen::Matrix<f64, 6, 1>> reactions(slots, Eigen::Matrix<f64, 6, 1>::Zero());
    if (slots == 0) {
        return Ok(std::move(reactions));
    }
    auto values = batch.readRealRange("reactions", static_cast<usize>(world) * slots * fields,
                                      static_cast<usize>(slots) * fields);
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    for (usize s = 0; s < slots; ++s) {
        for (usize k = 0; k < fields; ++k) {
            reactions[s][static_cast<Eigen::Index>(k)] = values.unwrap()[(s * fields) + k];
        }
    }
    return Ok(std::move(reactions));
}

} // namespace vernon::physics
