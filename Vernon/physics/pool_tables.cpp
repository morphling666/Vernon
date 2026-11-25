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

const std::array<StorageView, 23> rigid_views = {{
    {"rigid.q", "state.q", true},
    {"rigid.v", "state.v", true},
    {"rigid.rest", "state.rest", true},
    {"rigid.asleep", "state.asleep", true},
    {"rigid.inertia", "model.inertia", false},
    {"rigid.link", "model.link", false},
    {"rigid.link_poses", "sensors.link_poses", true},
    {"rigid.shape_body", "shapes.body", false},
    {"rigid.shape_kind", "shapes.kind", false},
    {"rigid.geometry", "shapes.geometry", false},
    {"rigid.shape_material", "shapes.material", false},
    {"rigid.materials", "materials", false},
    {"trees.sizes", "topology.sizes", false},
    {"trees.joints", "topology.joints", false},
    {"trees.frames", "topology.frames", false},
    {"trees.spans", "topology.spans", false},
    {"trees.dof_links", "topology.dof_links", false},
    {"trees.mass", "dynamics.mass", false},
    {"trees.inverse", "dynamics.inverse", false},
    {"trees.poses", "dynamics.poses", false},
    {"trees.columns", "dynamics.columns", false},
    {"trees.q", "tree_state.q", true},
    {"trees.v", "tree_state.v", true},
}};

const std::array<StorageView, 12> surface_views = {{
    {"surfaces.start", "opening.x", false},
    {"surfaces.end", "opening.end", false},
    {"surfaces.bounds", "opening.bounds", false},
    {"surfaces.layout", "opening.layout", false},
    {"surfaces.pushed", "state.pushed", true},
    {"surfaces.inverse_mass", "model.inverse_mass", false},
    {"surfaces.pinned", "model.pinned", false},
    {"surfaces.vertices", "elements.vertices", false},
    {"surfaces.faces", "surface.faces", false},
    {"surfaces.trees", "surface.trees", false},
    {"surfaces.links", "surface.links", false},
    {"surfaces.settings", "settings", false},
}};

Result<Unit, std::string> StorageSource::pull(BatchPhysics &pool) const {
    if (source_ == nullptr) {
        return Ok(unit);
    }
    std::vector<BatchStorage> shared;
    for (const StorageView &view : views_) {
        const BatchStorage *source = source_->find(view.source);
        if (source == nullptr || pool.find(view.pool) == nullptr) {
            continue;
        }
        if (shared_) {
            BatchStorage &bound = shared.emplace_back(*source);
            bound.name = view.pool;
            continue;
        }
        Result<Unit, std::string> copied = Ok(unit);
        if (source->dtype == VERNON_DATA_I32) {
            auto values = source_->read<i32>(view.source);
            copied = values ? putRows(pool, view.pool, values.unwrap(), source->shape) : Err(values.unwrap_err());
        } else {
            auto values = source_->readReals(view.source);
            copied = values ? putRows(pool, view.pool, values.unwrap(), source->shape) : Err(values.unwrap_err());
        }
        if (!copied) {
            return Err(std::string(view.pool) + ": " + std::move(copied).unwrap_err());
        }
    }
    return shared_ ? pool.share(shared) : Ok(unit);
}

Result<Unit, std::string> StorageSource::push(const BatchPhysics &pool) const {
    if (source_ == nullptr || shared_) {
        return Ok(unit);
    }
    for (const StorageView &view : views_) {
        const BatchStorage *source = source_->find(view.source);
        if (!view.written || source == nullptr || pool.find(view.pool) == nullptr) {
            continue;
        }
        Result<Unit, std::string> copied = Ok(unit);
        if (source->dtype == VERNON_DATA_I32) {
            auto values = pool.read<i32>(view.pool);
            copied = values ? source_->write(view.source, values.unwrap().data(), values.unwrap().size() * sizeof(i32))
                            : Err(values.unwrap_err());
        } else {
            auto values = pool.readReals(view.pool);
            copied = values ? source_->writeReals(view.source, values.unwrap()) : Err(values.unwrap_err());
        }
        if (!copied) {
            return Err(std::string(view.source) + ": " + std::move(copied).unwrap_err());
        }
    }
    return Ok(unit);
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

Result<std::vector<Option<CoupledExtent>>, std::string> readExtents(const BatchPhysics &batch,
                                                                    const ExtentFields &fields, usize worlds) {
    auto values = batch.readReals("coupling.extents");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    std::vector<Option<CoupledExtent>> extents(worlds);
    for (usize w = 0; w < worlds; ++w) {
        const usize at = w * fields.fields;
        // A world without points has a negative speed.
        if (at + fields.fields > values.unwrap().size() || values.unwrap()[at + fields.speed] < 0.0) {
            continue;
        }
        CoupledExtent extent;
        extent.low = vectorAt(values.unwrap(), at + fields.low);
        extent.high = vectorAt(values.unwrap(), at + fields.high);
        extent.speed = values.unwrap()[at + fields.speed];
        extents[w] = Option<CoupledExtent>(extent);
    }
    return Ok(std::move(extents));
}

} // namespace vernon::physics
