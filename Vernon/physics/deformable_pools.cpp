#include "physics/deformable_pools.h"

#include "utils/file_io.h"
#include "utils/format.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <tuple>
#include <utility>

namespace vernon::physics {
namespace {

/// The pools a world's deformables take rows from (deformable_pool.py `POOLS`), in its order.
enum Pool : usize { Particles, Rows, Faces, Edges, Entries, Neighbors, Nodes, Attachments, pool_count };

constexpr std::array<const char *, element_kinds> solve_kinds = {"springs", "triangles", "hinges", "tets", "rods"};
constexpr usize hinge_kind = static_cast<usize>(ElementKind::Hinges);
/// The adjacency lists a spawn stages: the solve kinds', then the surface faces' and edges'.
constexpr usize row_kinds = element_kinds + 2;

std::array<u32, pool_count> poolCounts(const DeformableCounts &c) {
    return {c.particles, c.rows, c.faces, c.edges, c.entries, c.neighbors, c.nodes, c.attachments};
}

std::array<u32, pool_count> poolCapacities(const DeformableTier &t) {
    return {t.particles, t.rows, t.faces, t.edges, t.entries, t.neighbors, t.nodes, t.attachments};
}

/// The capacity of one storage's leading axis as the tier lays it out: at least one row.
u32 rowsOf(u32 count) { return std::max<u32>(count, 1); }

Result<DeformableTier, std::string> tierOf(const std::filesystem::path &file) {
    auto document = readTierDocument(file);
    if (!document) {
        return Err(std::move(document).unwrap_err());
    }
    LayoutFields field(document.unwrap().at("layout"));
    DeformableTier tier;
    tier.world_file = file;
    tier.worlds = field("/tier/worlds");
    tier.particles = field("/tier/particles");
    tier.rows = field("/tier/rows");
    tier.faces = field("/tier/faces");
    tier.edges = field("/tier/edges");
    tier.entries = field("/tier/entries");
    tier.neighbors = field("/tier/neighbors");
    tier.nodes = field("/tier/nodes");
    tier.attachments = field("/tier/attachments");
    tier.blocks = field("/tier/blocks");
    tier.colors = field("/tier/colors");
    tier.heights = field("/tier/heights");
    tier.colliders =
        ColliderCapacity{field("/colliders/colliders"), field("/colliders/vertices"),  field("/colliders/triangles"),
                         field("/colliders/nodes"),     field("/colliders/neighbors"), field("/colliders/bodies")};
    tier.library = field("/colliders/library");
    if (!field.missing().empty()) {
        return Err(file.string() + ": its layout has no " + field.missing());
    }
    if (tier.worlds == 0 || tier.particles == 0) {
        return Err(file.string() + ": a tier holds a world and a particle");
    }
    return Ok(std::move(tier));
}

} // namespace

/// The fields of the rows a spawn stages and the System writes, read off the tier world file's layout
/// (deformable_tiers.py `layout`), each the index of its first value in its row.
struct DeformablePools::Layout {
    u32 max_blocks{};
    f64 longest_substep{};
    bool reacting{};
    i32 empty{};
    u32 first_row{};
    struct {
        u32 fields, particles, rows, faces, edges, neighbors, nodes, soft, particle_base, row_base, face_base,
            edge_base, entry_base, neighbor_base, node_base, block, entry_starts, reals, material, rotation,
            translation, drag, mass;
    } stage{};
    struct {
        u32 fields, density, young, poisson, damping, thickness, shell_bending, radius, rod_bending;
    } material{};
    i32 hold_none{};
    i32 hold_world{};
    struct {
        u32 fields, vertex, collider, row;
    } soft{};
    struct {
        u32 fields, escape, face, height;
    } node{};
    struct {
        u32 fields, particles, rows, faces, edges, nodes, attachments;
    } clear{};
    struct {
        u32 fields, step, query;
    } settings{};
    struct {
        u32 fields, gravity, plane_normal, plane_offset, contact;
    } world{};
    struct {
        u32 fields, interval, elapsed, extent_fields, extent_low, extent_high, extent_speed;
    } coupling{};

    /// The material row of `m`'s density and elastic, shell and rod sections, a missing one zero.
    std::vector<f64> materialRow(const PhysicsMaterialAsset &m) const {
        std::vector<f64> row(material.fields, 0.0);
        row[material.density] = m.density.value_or(0.0);
        if (m.elastic) {
            row[material.young] = m.elastic->young;
            row[material.poisson] = m.elastic->poisson;
            row[material.damping] = m.elastic->damping;
        }
        if (m.shell) {
            row[material.thickness] = m.shell->thickness;
            row[material.shell_bending] = m.shell->bending;
        }
        if (m.rod) {
            row[material.radius] = m.rod->radius;
            row[material.rod_bending] = m.rod->bending;
        }
        return row;
    }

    static Result<Layout, std::string> read(const nlohmann::json &layout) {
        LayoutFields f(layout);
        Layout l;
        l.max_blocks = f("/max_blocks");
        l.empty = f.integer("/empty");
        l.first_row = f("/tier/first_row");
        l.stage = {f("/stage/fields"),        f("/stage/particles"),     f("/stage/rows"),      f("/stage/faces"),
                   f("/stage/edges"),         f("/stage/neighbors"),     f("/stage/nodes"),     f("/stage/soft"),
                   f("/stage/particle_base"), f("/stage/row_base"),      f("/stage/face_base"), f("/stage/edge_base"),
                   f("/stage/entry_base"),    f("/stage/neighbor_base"), f("/stage/node_base"), f("/stage/block"),
                   f("/stage/entry_starts"),  f("/stage/reals"),         f("/stage/material"),  f("/stage/rotation"),
                   f("/stage/translation"),   f("/stage/drag"),          f("/stage/mass")};
        l.material = {f("/material/fields"),        f("/material/density"), f("/material/young"),
                      f("/material/poisson"),       f("/material/damping"), f("/material/thickness"),
                      f("/material/shell_bending"), f("/material/radius"),  f("/material/rod_bending")};
        l.hold_none = f.integer("/hold/none");
        l.hold_world = f.integer("/hold/world");
        l.soft = {f("/soft/fields"), f("/soft/vertex"), f("/soft/collider"), f("/soft/row")};
        l.node = {f("/node/fields"), f("/node/escape"), f("/node/face"), f("/node/height")};
        l.clear = {f("/clear/fields"), f("/clear/particles"), f("/clear/rows"),       f("/clear/faces"),
                   f("/clear/edges"),  f("/clear/nodes"),     f("/clear/attachments")};
        l.settings = {f("/settings/fields"), f("/settings/step"), f("/settings/query")};
        l.world = {f("/world/fields"), f("/world/gravity"), f("/world/plane_normal"), f("/world/plane_offset"),
                   f("/world/contact")};
        l.coupling = {f("/coupling/fields"),        f("/coupling/interval"),   f("/coupling/elapsed"),
                      f("/coupling/extent_fields"), f("/coupling/extent_low"), f("/coupling/extent_high"),
                      f("/coupling/extent_speed")};
        // The collider tables are `colliderTables`' and the triangle fields its own.
        const u32 triangle_fields = f("/triangle/fields");
        const u32 corners = f("/triangle/corners");
        const u32 edge_owned = f("/triangle/edge_owned");
        const u32 vertex_owned = f("/triangle/vertex_owned");
        if (!f.missing().empty()) {
            return Err("its layout has no " + f.missing());
        }
        if (!layout.contains("longest_substep") || !layout.at("longest_substep").is_number() ||
            !layout.contains("reacting") || !layout.at("reacting").is_boolean()) {
            return Err(std::string("its layout has no longest substep or reacting flag"));
        }
        l.longest_substep = layout.at("longest_substep").get<f64>();
        l.reacting = layout.at("reacting").get<bool>();
        if (triangle_fields != ColliderTables::triangle_fields || corners != 0 || edge_owned != 3 ||
            vertex_owned != 6) {
            return Err(std::string("its collider triangle rows are not the collider tables'"));
        }
        const nlohmann::json kinds = layout.value("kinds", nlohmann::json::object());
        std::vector<std::string> rows(solve_kinds.begin(), solve_kinds.end());
        if (kinds.value("solve", std::vector<std::string>{}) != rows) {
            return Err(std::string("its solve kinds are not the derivation's element kinds"));
        }
        rows.emplace_back("surface faces");
        rows.emplace_back("surface edges");
        if (kinds.value("rows", std::vector<std::string>{}) != rows) {
            return Err(std::string("its row kinds are not the solve kinds and the surface's"));
        }
        if (l.node.fields != 3 || l.soft.fields != 3 ||
            l.coupling.fields <= std::max(l.coupling.interval, l.coupling.elapsed) ||
            l.coupling.extent_fields <= l.coupling.extent_speed ||
            l.coupling.extent_fields < std::max(l.coupling.extent_low, l.coupling.extent_high) + 3 ||
            l.world.fields <= l.world.contact || l.material.fields <= l.material.rod_bending ||
            l.stage.reals <= l.stage.mass || l.stage.fields < l.stage.entry_starts + row_kinds ||
            l.clear.fields < l.clear.attachments + 2 ||
            l.settings.fields <= std::max(l.settings.step, l.settings.query)) {
            return Err(std::string("its layout's fields do not hold their rows"));
        }
        if (!(l.longest_substep > 0.0)) {
            return Err(std::string("its longest substep is not positive"));
        }
        return Ok(std::move(l));
    }
};

/// A spawned deformable: its world, its block among the world's, per pool its first row (global, a surface face or
/// edge counted among the faces or the edges) and its count, what it was spawned from, which a rebind spawns again,
/// and the body rows it is held to.
struct DeformablePools::Block {
    Id id{};
    u32 world{};
    u32 block{};
    std::array<std::pair<u32, u32>, pool_count> rows{};
    DeformableCounts counts;
    DeformableSpawn spawn;
    std::vector<i32> holders;
};

/// A world's slabs and blocks, and what the System last wrote of it, which a rebind writes again: its row and per
/// collider slot the shape row pinned to it, -1 for none.
struct DeformablePools::World {
    std::vector<RowRanges> ranges;
    std::vector<Option<Id>> blocks;
    std::vector<f64> row;
    std::vector<i32> pins;
};

DeformablePools::~DeformablePools() = default;

Result<std::vector<DeformableTier>, std::string> DeformablePools::tiers(const std::filesystem::path &directory,
                                                                        program::DeviceRole role) {
    const std::string suffix = role == program::DeviceRole::Host ? "_f64.world.json" : "_f32.world.json";
    std::vector<DeformableTier> tiers;
    for (usize index = 0;; ++index) {
        const std::filesystem::path file = directory / ("tier" + std::to_string(index) + suffix);
        if (!std::filesystem::exists(file)) {
            break;
        }
        auto tier = tierOf(file);
        if (!tier) {
            return Err(std::move(tier).unwrap_err());
        }
        tiers.push_back(std::move(tier).unwrap());
    }
    if (tiers.empty()) {
        return Err("no deformable tier is cooked under " + directory.string());
    }
    return Ok(std::move(tiers));
}

DeformableCounts DeformablePools::counts(const DeformableDerivation &derived, bool self_contact) {
    DeformableCounts c;
    c.particles = derived.particles;
    c.rows = static_cast<u32>(derived.springs.size() + derived.triangles.size() + derived.hinges.size() +
                              derived.tets.size() + derived.rods.size());
    c.faces = static_cast<u32>(derived.surface.faces.size());
    c.edges = static_cast<u32>(derived.surface.edges.size());
    for (const VertexAdjacency &adjacency : derived.adjacency) {
        c.entries += static_cast<u32>(adjacency.entries.size());
    }
    for (const VertexAdjacency &adjacency : derived.surface.adjacency) {
        c.entries += static_cast<u32>(adjacency.entries.size());
    }
    c.colors = static_cast<u32>(derived.colorCount());
    const Option<SelfContactTables> &tables = derived.surface.self_contact;
    c.self_contact = self_contact && tables && !tables->tree_heights.empty();
    if (c.self_contact) {
        c.neighbors = static_cast<u32>(tables->neighbors.size());
        c.nodes = static_cast<u32>(tables->tree_heights.size());
        c.heights = *std::max_element(tables->tree_heights.begin(), tables->tree_heights.end()) + 1;
    }
    return c;
}

Result<std::unique_ptr<DeformablePools>, std::string>
DeformablePools::create(std::vector<DeformableTier> tiers, u32 worlds, program::DeviceRole role, bool recording) {
    const auto fitting =
        std::find_if(tiers.begin(), tiers.end(), [&](const DeformableTier &tier) { return tier.worlds >= worlds; });
    if (fitting == tiers.end()) {
        return Err("no deformable tier holds " + std::to_string(worlds) + " worlds");
    }
    std::unique_ptr<DeformablePools> pools(new DeformablePools());
    pools->tiers_ = std::move(tiers);
    pools->role_ = role;
    pools->recording_on_ = recording;
    const usize index = static_cast<usize>(fitting - pools->tiers_.begin());
    if (auto loaded = pools->load(index); !loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    pools->record({{"op", "pools"},
                   {"tier", index},
                   {"real", role == program::DeviceRole::Host ? "f64" : "f32"},
                   {"worlds", pools->tier().worlds}});
    return Ok(std::move(pools));
}

Result<Unit, std::string> DeformablePools::load(usize tier) {
    const DeformableTier &t = tiers_[tier];
    const auto failed = [&](const std::string &error) -> Result<Unit, std::string> {
        return Err(t.world_file.string() + ": " + error);
    };
    auto document = readTierDocument(t.world_file);
    if (!document) {
        return Err(std::move(document).unwrap_err());
    }
    auto layout = Layout::read(document.unwrap().at("layout"));
    if (!layout) {
        return failed(std::move(layout).unwrap_err());
    }
    if (layout.unwrap().max_blocks < t.blocks) {
        return failed("its tier holds more deformables than a world's ignore bits name");
    }
    auto batch = BatchPhysics::load(t.world_file, role_);
    if (!batch) {
        return Err(std::move(batch).unwrap_err());
    }
    auto settings = batch.unwrap()->readReals("settings");
    if (!settings || settings.unwrap().size() != layout.unwrap().settings.fields) {
        return failed("its settings are not a row of its settings fields");
    }
    layout_ = std::make_unique<Layout>(std::move(layout).unwrap());
    batch_ = std::move(batch).unwrap();
    settings_ = std::move(settings).unwrap();
    substep_ = settings_[layout_->settings.step];
    tier_ = tier;
    const Layout &l = *layout_;
    const ColliderCapacity &c = t.colliders;
    std::vector<World> worlds(t.worlds);
    for (World &world : worlds) {
        for (const u32 capacity : poolCapacities(t)) {
            world.ranges.emplace_back(capacity);
        }
        world.blocks.assign(t.blocks, none);
        world.row.assign(l.world.fields, 0.0);
        world.pins.assign(c.colliders, -1);
    }
    worlds_ = std::move(worlds);
    responds_ = false;
    return writeSystemTables();
}

void DeformablePools::record(nlohmann::json event) {
    if (recording_on_) {
        recording_.push_back(std::move(event));
    }
}

Result<Unit, std::string> DeformablePools::reserve(u32 worlds) {
    if (worlds <= tier().worlds) {
        return Ok(unit);
    }
    return rebind(worlds, none);
}

Result<Unit, std::string> DeformablePools::writeWorldRow(u32 world) {
    return batch_->writeRealRange("worlds", static_cast<usize>(world) * layout_->world.fields, worlds_[world].row);
}

Result<Unit, std::string> DeformablePools::setWorld(u32 world, const Eigen::Vector3d &gravity,
                                                    const Option<DeformableGround> &ground) {
    if (world >= worlds_.size()) {
        return Err("world " + std::to_string(world) + " is beyond the tier's " + std::to_string(worlds_.size()));
    }
    const Layout &l = *layout_;
    std::vector<f64> row(l.world.fields, 0.0);
    putVector(row, l.world.gravity, gravity);
    if (ground) {
        putVector(row, l.world.plane_normal, ground->normal);
        row[l.world.plane_offset] = ground->offset;
        row[l.world.contact] = 1.0;
    }
    worlds_[world].row = row;
    record({{"op", "world"}, {"world", world}, {"row", row}});
    return writeWorldRow(world);
}

Result<Unit, std::string> DeformablePools::setLibrary(ColliderLibrary library) {
    const DeformableTier &t = tier();
    if (library.worlds.size() > t.worlds) {
        return Err(utils::format("a collider library of {} worlds for the tier's {}", library.worlds.size(), t.worlds));
    }
    if (library.shared.size() > t.library ||
        std::any_of(library.worlds.begin(), library.worlds.end(),
                    [&](const std::vector<LibraryEntry> &own) { return own.size() > t.library; })) {
        return Err(utils::format("a collider library holds more than the tier's {} entries per world", t.library));
    }
    nlohmann::json shapes = nlohmann::json::array();
    shapes.push_back(nlohmann::json::array());
    for (const LibraryEntry &entry : library.shared) {
        shapes.back().push_back(entry.shape);
    }
    for (const std::vector<LibraryEntry> &own : library.worlds) {
        shapes.push_back(nlohmann::json::array());
        for (const LibraryEntry &entry : own) {
            shapes.back().push_back(entry.shape);
        }
    }
    record({{"op", "library"}, {"shapes", std::move(shapes)}});
    library_ = std::move(library);
    return writeLibrary();
}

Result<Unit, std::string> DeformablePools::writeLibrary() {
    const DeformableTier &t = tier();
    return writeLibraryTables(*batch_, library_, t.worlds, t.library, false);
}

Result<Unit, std::string> DeformablePools::setRigid(CoupledRigidRows rows) {
    if (auto valid = rows.validate(); !valid) {
        return valid;
    }
    record({{"op", "rigid"}, {"bodies", rows.rest.size()}, {"shapes", rows.shape_body.size()}});
    rigid_ = std::move(rows);
    return writeRigidRows(*batch_, rigid_);
}

Result<Unit, std::string> DeformablePools::setPins(u32 world, const std::vector<i32> &shapes) {
    if (world >= worlds_.size()) {
        return Err("world " + std::to_string(world) + " is beyond the tier's " + std::to_string(worlds_.size()));
    }
    std::vector<i32> &pins = worlds_[world].pins;
    if (shapes.size() > pins.size()) {
        return Err(utils::format("{} pinned slots exceed a world's {} collider slots", shapes.size(), pins.size()));
    }
    std::vector<i32> kept = pins;
    std::fill(pins.begin(), pins.end(), -1);
    std::copy(shapes.begin(), shapes.end(), pins.begin());
    record({{"op", "pins"}, {"world", world}, {"shapes", pins}});
    auto written = writePins(world);
    if (!written) {
        worlds_[world].pins = std::move(kept);
    }
    return written;
}

Result<Unit, std::string> DeformablePools::writePins(u32 world) {
    const DeformableTier &t = tier();
    const std::vector<i32> &pins = worlds_[world].pins;
    if (pins.empty()) {
        return Ok(unit);
    }
    // A pin names the library entry holding its shape row: the world's own, else a shared one.
    const auto entry = [&](i32 shape) -> Option<i32> {
        if (world < library_.worlds.size()) {
            const std::vector<LibraryEntry> &own = library_.worlds[world];
            for (usize e = 0; e < own.size(); ++e) {
                if (own[e].shape == shape) {
                    usize first = library_.shared.size();
                    for (u32 w = 0; w < world; ++w) {
                        first += library_.worlds[w].size();
                    }
                    return Option<i32>(static_cast<i32>(first + e));
                }
            }
        }
        for (usize e = 0; e < library_.shared.size(); ++e) {
            if (library_.shared[e].shape == shape) {
                return Option<i32>(static_cast<i32>(e));
            }
        }
        return none;
    };
    std::vector<i32> entries(pins.size(), -1);
    for (usize slot = 0; slot < pins.size(); ++slot) {
        if (pins[slot] < 0) {
            continue;
        }
        const Option<i32> found = entry(pins[slot]);
        if (!found) {
            return Err(utils::format("world {} pins shape row {}, which its collider library does not hold", world,
                                     pins[slot]));
        }
        entries[slot] = *found;
    }
    return batch_->writeRange("coupling.pins", entries.data(), entries.size() * sizeof(i32),
                              static_cast<usize>(world) * t.colliders.colliders * sizeof(i32));
}

Result<Unit, std::string> DeformablePools::setHolders(Id id, const std::vector<i32> &bodies) {
    const auto found = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id == id; });
    if (found == blocks_.end()) {
        return Err("deformable " + std::to_string(id) + " is not spawned");
    }
    if (bodies.size() > tier().colliders.colliders) {
        return Err(utils::format("{} holders exceed a deformable's {}", bodies.size(), tier().colliders.colliders));
    }
    record({{"op", "holders"}, {"id", id}, {"bodies", bodies}});
    found->holders = bodies;
    return writeHolders();
}

Result<Unit, std::string> DeformablePools::writeHolders() {
    const DeformableTier &t = tier();
    const u32 holders = t.colliders.colliders;
    std::vector<i32> rows(rowsOf(t.worlds * t.blocks * holders), -1);
    for (const Block &held : blocks_) {
        const usize first = (static_cast<usize>((held.world * t.blocks) + held.block)) * holders;
        std::copy(held.holders.begin(), held.holders.end(), rows.begin() + static_cast<std::ptrdiff_t>(first));
    }
    return batch_->write("coupling.holders", rows.data(), rows.size() * sizeof(i32));
}

Result<Unit, std::string> DeformablePools::open(f64 interval) {
    if (!(interval > 0.0)) {
        return Err(std::string("a coupling interval is of a positive time"));
    }
    record({{"op", "open"}, {"interval", interval}});
    interval_ = interval;
    return runOpen();
}

Result<Unit, std::string> DeformablePools::runOpen() {
    const Layout &l = *layout_;
    if (auto written = batch_->writeRealRange("coupling.settings", l.coupling.interval, {interval_}); !written) {
        return written;
    }
    if (auto ran = batch_->run("open"); !ran) {
        return ran;
    }
    // A free body with mass responds within the step; a link, a particle and a body without mass after it.
    auto rows = batch_->read<i32>("coupling.body_rows");
    if (!rows) {
        return Err(std::move(rows).unwrap_err());
    }
    responds_ = false;
    for (const i32 body : rows.unwrap()) {
        const usize b = static_cast<usize>(body);
        if (body >= 0 && b < rigid_.rest.size() && rigid_.link[2 * b] == -1 && rigid_.inertia[10 * b] > 0.0) {
            responds_ = true;
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> DeformablePools::writeSystemTables() {
    const DeformableTier &t = tier();
    const u32 systems = t.worlds * t.colliders.bodies;
    if (systems == 0) {
        return Ok(unit);
    }
    const auto sized = [&](const char *name) -> usize {
        const BatchStorage *storage = batch_->find(name);
        return storage == nullptr ? 0 : storage->bytes / (storage->dtype == VERNON_DATA_F64 ? 8 : 4);
    };
    // System `y` is responding body `y` alone, free; its tables (`free_pool_systems`) are written on the device from
    // its row, none for a body without mass, as a link's proxy and a responding body no shape fills are.
    std::vector<i32> offsets(sized("system.offsets"), 0);
    std::vector<i32> members(sized("system.members"), 0);
    std::vector<i32> free(sized("system.free"), -1);
    if (offsets.size() < systems + 1 || members.size() < systems || free.size() < systems) {
        return Err("the tier's system tables hold fewer than its " + std::to_string(systems) + " systems");
    }
    for (u32 y = 0; y < systems; ++y) {
        offsets[y + 1] = static_cast<i32>(y + 1);
        members[y] = static_cast<i32>(y);
        free[y] = 1;
    }
    std::fill(offsets.begin() + systems + 1, offsets.end(), offsets[systems]);
    std::vector<i32> dofs(sized("system.dofs"), 0);
    for (const auto &[name, values] : {std::pair{"system.offsets", &offsets}, std::pair{"system.members", &members},
                                       std::pair{"system.free", &free}, std::pair{"system.dofs", &dofs}}) {
        if (auto written = batch_->write(name, values->data(), values->size() * sizeof(i32)); !written) {
            return written;
        }
    }
    for (const char *name : {"system.change", "system.warm"}) {
        if (auto written = batch_->writeReals(name, std::vector<f64>(sized(name), 0.0)); !written) {
            return written;
        }
    }
    return Ok(unit);
}

Result<DeformablePools::Id, std::string> DeformablePools::spawn(u32 world, DeformableSpawn spawn) {
    if (!spawn.derived) {
        return Err(std::string("a spawn names its derived deformable"));
    }
    nlohmann::json holds = nlohmann::json::array();
    for (const DeformableHold &hold : spawn.holds) {
        holds.push_back({{"vertices", hold.vertices},
                         {"slot", hold.slot ? nlohmann::json(*hold.slot) : nlohmann::json()},
                         {"stiffness", hold.stiffness}});
    }
    const Id id = next_++;
    record({{"op", "spawn"},
            {"id", id},
            {"world", world},
            {"derived", spawn.derived.id().string()},
            {"material", layout_->materialRow(spawn.material)},
            {"orientation", spawn.orientation},
            {"position", {spawn.position.x(), spawn.position.y(), spawn.position.z()}},
            {"drag", spawn.drag},
            {"mass", spawn.mass ? nlohmann::json(*spawn.mass) : nlohmann::json()},
            {"holds", std::move(holds)},
            {"self_contact", spawn.self_contact}});
    if (world >= worlds_.size()) {
        if (auto moved = rebind(world + 1, none); !moved) {
            return Err(std::move(moved).unwrap_err());
        }
    }
    auto placed = place(id, world, spawn);
    if (!placed) {
        return Err(std::move(placed).unwrap_err());
    }
    if (!placed.unwrap()) {
        DeformableCounts extra = counts(spawn.derived->derivation, spawn.self_contact);
        for (const DeformableHold &hold : spawn.holds) {
            if (hold.stiffness > 0.0) {
                extra.attachments += static_cast<u32>(hold.vertices.size());
            }
        }
        if (auto moved = rebind(static_cast<u32>(worlds_.size()), std::pair{world, extra}); !moved) {
            return Err(std::move(moved).unwrap_err());
        }
        auto again = place(id, world, spawn);
        if (!again) {
            return Err(std::move(again).unwrap_err());
        }
        if (!again.unwrap()) {
            return Err(std::string("the deformable does not fit the tier it moved to"));
        }
    }
    return Ok(id);
}

Result<Option<Unit>, std::string> DeformablePools::place(Id id, u32 world, const DeformableSpawn &spawn) {
    const DeformableTier &t = tier();
    const Layout &l = *layout_;
    const DeformableDerivation &d = spawn.derived->derivation;
    const u32 n = d.particles;
    if (spawn.derived->rest.size() != n) {
        return Err(std::string("the rest points are not the derivation's particles"));
    }
    DeformableCounts c = counts(d, spawn.self_contact);
    World &state = worlds_[world];
    const u32 slots = t.colliders.colliders;
    std::vector<i32> holds(n, l.hold_none);
    struct Soft {
        u32 vertex;
        u32 slot;
        f64 stiffness;
    };
    std::vector<Soft> soft;
    for (const DeformableHold &hold : spawn.holds) {
        if (std::any_of(hold.vertices.begin(), hold.vertices.end(), [&](u32 v) { return v >= n; })) {
            return Err(std::string("a hold names a vertex the deformable does not have"));
        }
        if (hold.slot && (*hold.slot >= slots || state.pins[*hold.slot] < 0)) {
            return Err(std::string("a hold names a collider slot its world does not pin"));
        }
        if (hold.stiffness > 0.0) {
            if (!hold.slot) {
                return Err(std::string("a soft hold is to a collider slot"));
            }
            for (const u32 v : hold.vertices) {
                soft.push_back({v, *hold.slot, hold.stiffness});
            }
            continue;
        }
        for (const u32 v : hold.vertices) {
            if (holds[v] != l.hold_none) {
                return Err(std::string("a vertex has at most one hard hold"));
            }
            holds[v] = hold.slot ? static_cast<i32>((world * slots) + *hold.slot) : l.hold_world;
        }
    }
    c.attachments = static_cast<u32>(soft.size());
    if (spawn.mass && !(*spawn.mass > 0.0)) {
        return Err(std::string("a deformable's mass is positive"));
    }
    if ((c.self_contact && (!t.selfContact() || c.heights > t.heights)) || c.colors > t.colors) {
        return Ok(Option<Unit>());
    }
    const auto free_block =
        std::find_if(state.blocks.begin(), state.blocks.end(), [](const Option<Id> &held) { return !held; });
    if (free_block == state.blocks.end()) {
        return Ok(Option<Unit>());
    }
    const std::array<u32, pool_count> wanted = poolCounts(c);
    const std::array<u32, pool_count> capacities = poolCapacities(t);
    std::array<std::pair<u32, u32>, pool_count> rows{};
    for (usize pool = 0; pool < pool_count; ++pool) {
        const Option<u32> start = state.ranges[pool].take(wanted[pool]);
        if (!start) {
            for (usize done = 0; done < pool; ++done) {
                state.ranges[done].give(rows[done].first - (world * capacities[done]), wanted[done]);
            }
            return Ok(Option<Unit>());
        }
        rows[pool] = {(world * capacities[pool]) + *start, wanted[pool]};
    }
    Block block{id, world, static_cast<u32>(free_block - state.blocks.begin()), rows, c, spawn};
    *free_block = Option<Id>(id);

    // The staging arrays as deformable_pool.py `_stage` fills them, each at its storage's extent.
    const auto extent = [&](const char *name, usize width) -> usize {
        const BatchStorage *storage = batch_->find(name);
        return storage == nullptr ? 0 : storage->bytes / (storage->dtype == VERNON_DATA_F64 ? 8 : 4) / width;
    };
    const DeformableSurface &surface = d.surface;
    std::vector<i32> counts(l.stage.fields, 0);
    counts[l.stage.particles] = static_cast<i32>(n);
    const std::array<usize, element_kinds> kind_rows = {d.springs.size(), d.triangles.size(), d.hinges.size(),
                                                        d.tets.size(), d.rods.size()};
    for (usize k = 0; k < element_kinds; ++k) {
        counts[l.stage.rows + k] = static_cast<i32>(kind_rows[k]);
    }
    counts[l.stage.faces] = static_cast<i32>(surface.faces.size());
    counts[l.stage.edges] = static_cast<i32>(surface.edges.size());
    counts[l.stage.neighbors] = static_cast<i32>(rows[Neighbors].second);
    counts[l.stage.nodes] = static_cast<i32>(rows[Nodes].second);
    counts[l.stage.soft] = static_cast<i32>(soft.size());
    counts[l.stage.particle_base] = static_cast<i32>(rows[Particles].first);
    counts[l.stage.row_base] = static_cast<i32>(rows[Rows].first);
    counts[l.stage.face_base] = static_cast<i32>(rows[Faces].first);
    counts[l.stage.edge_base] = static_cast<i32>(rows[Edges].first);
    counts[l.stage.entry_base] = static_cast<i32>(rows[Entries].first);
    counts[l.stage.neighbor_base] = static_cast<i32>(rows[Neighbors].first);
    counts[l.stage.node_base] = static_cast<i32>(rows[Nodes].first);
    counts[l.stage.block] = static_cast<i32>((world * t.blocks) + block.block);

    const usize corner_width = extent("staging.corners", 1) / rowsOf(t.rows);
    std::vector<i32> corners(extent("staging.corners", 1), 0);
    std::vector<i32> hinge_faces(extent("staging.hinge_faces", 1), 0);
    usize r = 0;
    const auto stageKind = [&](const auto &elements, usize kind) {
        for (const auto &element : elements) {
            for (usize k = 0; k < element.size(); ++k) {
                corners[(r * corner_width) + k] = static_cast<i32>(element[k]);
            }
            if (kind == hinge_kind) {
                const usize hinge = r - kind_rows[0] - kind_rows[1];
                hinge_faces[2 * r] = static_cast<i32>(d.hinge_faces[hinge][0]);
                hinge_faces[(2 * r) + 1] = static_cast<i32>(d.hinge_faces[hinge][1]);
            }
            ++r;
        }
    };
    stageKind(d.springs, 0);
    stageKind(d.triangles, 1);
    stageKind(d.hinges, 2);
    stageKind(d.tets, 3);
    stageKind(d.rods, 4);
    std::vector<i32> surface_rows(extent("staging.surface", 1), 0);
    for (usize f = 0; f < surface.faces.size(); ++f) {
        for (usize k = 0; k < 3; ++k) {
            surface_rows[(3 * f) + k] = static_cast<i32>(surface.faces[f][k]);
        }
    }
    for (usize e = 0; e < surface.edges.size(); ++e) {
        const usize row = surface.faces.size() + e;
        surface_rows[3 * row] = static_cast<i32>(surface.edges[e][0]);
        surface_rows[(3 * row) + 1] = static_cast<i32>(surface.edges[e][1]);
    }
    const usize offsets_width = static_cast<usize>(t.particles) + 1;
    std::vector<i32> offsets(row_kinds * offsets_width, 0);
    std::vector<i32> entries(extent("staging.entries", 1), 0);
    usize start = 0;
    for (usize k = 0; k < row_kinds; ++k) {
        const VertexAdjacency &adjacency = k < element_kinds ? d.adjacency[k] : surface.adjacency[k - element_kinds];
        counts[l.stage.entry_starts + k] = static_cast<i32>(start);
        for (usize i = 0; i < adjacency.offsets.size(); ++i) {
            offsets[(k * offsets_width) + i] = static_cast<i32>(adjacency.offsets[i]);
        }
        for (const std::array<u32, 2> &entry : adjacency.entries) {
            entries[2 * start] = static_cast<i32>(entry[0]);
            entries[(2 * start) + 1] = static_cast<i32>(entry[1]);
            ++start;
        }
    }
    std::vector<i32> face_table(extent("staging.face_table", 1), 0);
    std::vector<i32> thirds(extent("staging.thirds", 1), 0);
    std::vector<i32> neighbor_offsets(extent("staging.neighbor_offsets", 1), 0);
    std::vector<i32> neighbors(extent("staging.neighbors", 1), 0);
    std::vector<i32> nodes(extent("staging.nodes", 1), 0);
    if (c.self_contact) {
        const SelfContactTables &tables = *surface.self_contact;
        for (usize f = 0; f < tables.faces.size(); ++f) {
            std::copy(tables.faces[f].begin(), tables.faces[f].end(),
                      face_table.begin() + static_cast<std::ptrdiff_t>(f * SelfContactTables::face_fields));
        }
        for (usize e = 0; e < tables.edge_thirds.size(); ++e) {
            thirds[2 * e] = tables.edge_thirds[e][0];
            thirds[(2 * e) + 1] = tables.edge_thirds[e][1];
        }
        std::copy(tables.neighbor_offsets.begin(), tables.neighbor_offsets.end(), neighbor_offsets.begin());
        std::copy(tables.neighbors.begin(), tables.neighbors.end(), neighbors.begin());
        for (usize k = 0; k < tables.tree_links.size(); ++k) {
            nodes[(k * l.node.fields) + l.node.escape] = tables.tree_links[k][0];
            nodes[(k * l.node.fields) + l.node.face] = tables.tree_links[k][1];
            nodes[(k * l.node.fields) + l.node.height] = static_cast<i32>(tables.tree_heights[k]);
        }
    }
    std::vector<i32> holds_row(extent("staging.holds", 1), l.hold_none);
    std::copy(holds.begin(), holds.end(), holds_row.begin());
    std::vector<i32> soft_rows(extent("staging.soft", 1), 0);
    std::vector<f64> stiffness(extent("staging.stiffness", 1), 0.0);
    for (usize k = 0; k < soft.size(); ++k) {
        soft_rows[(k * l.soft.fields) + l.soft.vertex] = static_cast<i32>(soft[k].vertex);
        soft_rows[(k * l.soft.fields) + l.soft.collider] = static_cast<i32>((world * slots) + soft[k].slot);
        soft_rows[(k * l.soft.fields) + l.soft.row] = static_cast<i32>(rows[Attachments].first + k);
        stiffness[k] = soft[k].stiffness;
    }
    std::vector<f64> reals(l.stage.reals, 0.0);
    const std::vector<f64> material = l.materialRow(spawn.material);
    std::copy(material.begin(), material.end(), reals.begin() + l.stage.material);
    const std::array<f64, 9> rotation = poseRotation(spawn.orientation);
    std::copy(rotation.begin(), rotation.end(), reals.begin() + l.stage.rotation);
    putVector(reals, l.stage.translation, spawn.position);
    reals[l.stage.drag] = spawn.drag;
    reals[l.stage.mass] = spawn.mass.value_or(0.0);
    std::vector<f64> positions(extent("staging.positions", 1), 0.0);
    for (u32 p = 0; p < n; ++p) {
        putVector(positions, 3 * static_cast<usize>(p), spawn.derived->rest[p]);
    }
    std::vector<i32> colors(extent("staging.colors", 1), 0);
    std::copy(d.colors.begin(), d.colors.end(), colors.begin());

    for (const auto &[name, values] :
         {std::pair{"staging.counts", &counts}, std::pair{"staging.colors", &colors},
          std::pair{"staging.holds", &holds_row}, std::pair{"staging.corners", &corners},
          std::pair{"staging.hinge_faces", &hinge_faces}, std::pair{"staging.surface", &surface_rows},
          std::pair{"staging.offsets", &offsets}, std::pair{"staging.entries", &entries},
          std::pair{"staging.face_table", &face_table}, std::pair{"staging.thirds", &thirds},
          std::pair{"staging.neighbor_offsets", &neighbor_offsets}, std::pair{"staging.neighbors", &neighbors},
          std::pair{"staging.nodes", &nodes}, std::pair{"staging.soft", &soft_rows}}) {
        if (auto written = batch_->write(name, values->data(), values->size() * sizeof(i32)); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    for (const auto &[name, values] : {std::pair{"staging.reals", &reals}, std::pair{"staging.positions", &positions},
                                       std::pair{"staging.stiffness", &stiffness}}) {
        if (auto written = batch_->writeReals(name, *values); !written) {
            return Err(std::move(written).unwrap_err());
        }
    }
    if (auto ran = batch_->run("spawn"); !ran) {
        return Err(std::move(ran).unwrap_err());
    }
    const auto after = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id > id; });
    blocks_.insert(after, std::move(block));
    return Ok(Option<Unit>(unit));
}

f64 DeformablePools::query() const { return settings_[layout_->settings.query]; }

bool DeformablePools::reacting() const { return layout_->reacting; }

Option<std::pair<u32, u32>> DeformablePools::block(Id id) const {
    const auto found = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id == id; });
    if (found == blocks_.end()) {
        return none;
    }
    return Option<std::pair<u32, u32>>(std::pair{found->world, found->block});
}

Result<Unit, std::string> DeformablePools::despawn(Id id) {
    const auto found = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id == id; });
    if (found == blocks_.end()) {
        return Err("deformable " + std::to_string(id) + " is not spawned");
    }
    record({{"op", "despawn"}, {"id", id}});
    const DeformableTier &t = tier();
    const Layout &l = *layout_;
    const Block &b = *found;
    std::vector<i32> ranges(l.clear.fields, 0);
    const auto put = [&](u32 at, u32 first, u32 count) {
        ranges[at] = static_cast<i32>(first);
        ranges[at + 1] = static_cast<i32>(count);
    };
    put(l.clear.particles, b.rows[Particles].first, b.rows[Particles].second);
    put(l.clear.rows, b.rows[Rows].first, b.rows[Rows].second);
    put(l.clear.faces, l.first_row + b.rows[Faces].first, b.rows[Faces].second);
    put(l.clear.edges, l.first_row + (t.worlds * t.faces) + b.rows[Edges].first, b.rows[Edges].second);
    put(l.clear.nodes, b.rows[Nodes].first, b.rows[Nodes].second);
    put(l.clear.attachments, b.rows[Attachments].first, b.rows[Attachments].second);
    if (auto written = batch_->write("ranges", ranges.data(), ranges.size() * sizeof(i32)); !written) {
        return written;
    }
    if (auto ran = batch_->run("clear"); !ran) {
        return ran;
    }
    World &state = worlds_[b.world];
    const std::array<u32, pool_count> capacities = poolCapacities(t);
    for (usize pool = 0; pool < pool_count; ++pool) {
        state.ranges[pool].give(b.rows[pool].first - (b.world * capacities[pool]), b.rows[pool].second);
    }
    state.blocks[b.block] = none;
    blocks_.erase(found);
    return writeHolders();
}

Result<Unit, std::string> DeformablePools::step(f64 time_step) {
    if (!(time_step > 0.0)) {
        return Err(std::string("a deformable step is of a positive time"));
    }
    const Layout &l = *layout_;
    const f64 longest = responds_ ? std::min(l.longest_substep, longest_coupled_substep) : l.longest_substep;
    // A relative slack keeps a step the longest substep's multiple from rounding up to one more substep.
    const u32 substeps = std::max(1U, static_cast<u32>(std::ceil(time_step / longest * (1.0 - 1e-9))));
    const f64 substep = time_step / substeps;
    record({{"op", "step"}, {"time_step", time_step}, {"substeps", substeps}});
    if (substep != substep_) {
        settings_[l.settings.step] = substep;
        if (auto written = batch_->writeReals("settings", settings_); !written) {
            return written;
        }
        substep_ = substep;
    }
    if (auto written = batch_->writeRealRange("coupling.settings", l.coupling.elapsed, {time_step}); !written) {
        return written;
    }
    if (auto ran = batch_->run("close"); !ran) {
        return ran;
    }
    if (l.reacting) {
        if (auto ran = batch_->run("reactions"); !ran) {
            return ran;
        }
    }
    for (u32 k = 0; k < substeps; ++k) {
        if (auto ran = batch_->step(); !ran) {
            return ran;
        }
    }
    return batch_->run("respond");
}

Result<std::vector<Eigen::Vector3d>, std::string> DeformablePools::points(const std::string &storage, Id id) const {
    const auto found = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id == id; });
    if (found == blocks_.end()) {
        return Err("deformable " + std::to_string(id) + " is not spawned");
    }
    const auto [first, count] = found->rows[Particles];
    auto values = batch_->readRealRange(storage, 3 * static_cast<usize>(first), 3 * static_cast<usize>(count));
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    std::vector<Eigen::Vector3d> points(count);
    for (u32 p = 0; p < count; ++p) {
        points[p] = vectorAt(values.unwrap(), 3 * static_cast<usize>(p));
    }
    return Ok(std::move(points));
}

Result<Unit, std::string> DeformablePools::writePoints(const std::string &storage, Id id,
                                                       const std::vector<Eigen::Vector3d> &points) {
    const auto found = std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &held) { return held.id == id; });
    if (found == blocks_.end() || points.size() != found->rows[Particles].second) {
        return Err("deformable " + std::to_string(id) + " is not spawned with as many particles");
    }
    std::vector<f64> values(3 * points.size());
    for (usize p = 0; p < points.size(); ++p) {
        putVector(values, 3 * p, points[p]);
    }
    return batch_->writeRealRange(storage, 3 * static_cast<usize>(found->rows[Particles].first), values);
}

Result<std::vector<Eigen::Vector3d>, std::string> DeformablePools::positions(Id id) const {
    return points("state.x", id);
}

Result<std::vector<Eigen::Vector3d>, std::string> DeformablePools::velocities(Id id) const {
    return points("state.v", id);
}

Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> DeformablePools::reactions(u32 world) const {
    const u32 slots = tier().colliders.colliders;
    if (!layout_->reacting) {
        return Ok(std::vector<Eigen::Matrix<f64, 6, 1>>(slots, Eigen::Matrix<f64, 6, 1>::Zero()));
    }
    return readReactions(*batch_, world, slots);
}

Result<std::vector<i32>, std::string> DeformablePools::slotShapes(u32 world) const {
    return worldRows(*batch_, "coupling.slot_shapes", world, tier().colliders.colliders);
}

Result<std::vector<i32>, std::string> DeformablePools::bodyRows(u32 world) const {
    return worldRows(*batch_, "coupling.body_rows", world, tier().colliders.bodies);
}

Result<Unit, std::string> DeformablePools::setSlotRows(u32 world, const std::vector<i32> &shapes,
                                                       const std::vector<i32> &bodies) {
    if (world >= worlds_.size()) {
        return Err("world " + std::to_string(world) + " is beyond the tier's " + std::to_string(worlds_.size()));
    }
    record({{"op", "slot_rows"}, {"world", world}, {"shapes", shapes}, {"bodies", bodies}});
    return writeSlotRows(*batch_, world, tier().colliders, shapes, bodies);
}

Result<std::vector<BodyResponse>, std::string> DeformablePools::responses() const {
    return readResponses(*batch_, rigid_, tier().colliders.bodies, true);
}

Result<std::vector<Option<DeformableExtent>>, std::string> DeformablePools::extents() const {
    const Layout &l = *layout_;
    auto values = batch_->readReals("coupling.extents");
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    std::vector<Option<DeformableExtent>> extents(worlds_.size());
    for (usize w = 0; w < worlds_.size(); ++w) {
        const usize at = w * l.coupling.extent_fields;
        if (at + l.coupling.extent_fields > values.unwrap().size() ||
            values.unwrap()[at + l.coupling.extent_speed] < 0.0) {
            continue;
        }
        DeformableExtent extent;
        extent.low = vectorAt(values.unwrap(), at + l.coupling.extent_low);
        extent.high = vectorAt(values.unwrap(), at + l.coupling.extent_high);
        extent.speed = values.unwrap()[at + l.coupling.extent_speed];
        extents[w] = Option<DeformableExtent>(extent);
    }
    return Ok(std::move(extents));
}

Result<Unit, std::string> DeformablePools::rebind(u32 worlds, const Option<std::pair<u32, DeformableCounts>> &extra) {
    const u32 needed = std::max(worlds, extra ? extra->first + 1 : 0U);
    std::vector<std::array<u32, pool_count>> totals(needed, std::array<u32, pool_count>{});
    std::vector<u32> blocks(needed, 0);
    u32 colors = 0;
    u32 heights = 0;
    bool self_contact = false;
    const auto add = [&](u32 world, const DeformableCounts &c) {
        const std::array<u32, pool_count> counts = poolCounts(c);
        for (usize pool = 0; pool < pool_count; ++pool) {
            totals[world][pool] += counts[pool];
        }
        ++blocks[world];
        colors = std::max(colors, c.colors);
        heights = std::max(heights, c.heights);
        self_contact = self_contact || c.self_contact;
    };
    for (const Block &held : blocks_) {
        add(held.world, held.counts);
    }
    if (extra) {
        add(extra->first, extra->second);
    }
    Option<usize> chosen;
    for (usize k = 0; k < tiers_.size() && !chosen; ++k) {
        const DeformableTier &t = tiers_[k];
        const std::array<u32, pool_count> capacities = poolCapacities(t);
        bool fits =
            t.worlds >= needed && colors <= t.colors && (!self_contact || (t.selfContact() && heights <= t.heights));
        for (u32 w = 0; w < needed && fits; ++w) {
            fits = blocks[w] <= t.blocks;
            for (usize pool = 0; pool < pool_count && fits; ++pool) {
                fits = totals[w][pool] <= capacities[pool];
            }
            if (w < worlds_.size()) {
                const std::vector<i32> &pins = worlds_[w].pins;
                fits = fits &&
                       std::all_of(pins.begin() + std::min<std::ptrdiff_t>(t.colliders.colliders,
                                                                           static_cast<std::ptrdiff_t>(pins.size())),
                                   pins.end(), [](i32 shape) { return shape < 0; });
            }
            if (w < library_.worlds.size()) {
                fits = fits && library_.worlds[w].size() <= t.library;
            }
        }
        fits = fits && library_.shared.size() <= t.library;
        if (fits) {
            chosen = Option<usize>(k);
        }
    }
    if (!chosen) {
        return Err(utils::format("the deformables of {} worlds fit no cooked tier: at most {} particles per world, {} "
                                 "colors and a surface tree of height {}",
                                 needed, tiers_.back().particles, tiers_.back().colors, tiers_.back().heights));
    }
    record({{"op", "rebind"}, {"tier", *chosen}});
    struct Held {
        Block block;
        std::vector<Eigen::Vector3d> positions;
        std::vector<Eigen::Vector3d> velocities;
    };
    std::vector<Held> held;
    for (const Block &block : blocks_) {
        auto positions = this->positions(block.id);
        auto velocities = this->velocities(block.id);
        if (!positions || !velocities) {
            return Err(std::string("cannot read the deformables back to move them"));
        }
        held.push_back({block, std::move(positions).unwrap(), std::move(velocities).unwrap()});
    }
    std::vector<World> kept = std::move(worlds_);
    blocks_.clear();
    if (auto loaded = load(*chosen); !loaded) {
        return loaded;
    }
    if (auto written = writeLibrary(); !written) {
        return written;
    }
    if (auto written = writeRigidRows(*batch_, rigid_); !written) {
        return written;
    }
    for (usize w = 0; w < kept.size(); ++w) {
        World &state = worlds_[w];
        state.row = kept[w].row;
        std::copy_n(kept[w].pins.begin(), std::min(kept[w].pins.size(), state.pins.size()), state.pins.begin());
        if (auto written = writeWorldRow(static_cast<u32>(w)); !written) {
            return written;
        }
        if (auto written = writePins(static_cast<u32>(w)); !written) {
            return written;
        }
    }
    // The holds' slots are posed before the deformables are placed in them; the ignores follow their new blocks once
    // they are.
    if (interval_ > 0.0) {
        if (auto opened = runOpen(); !opened) {
            return opened;
        }
    }
    for (Held &h : held) {
        auto placed = place(h.block.id, h.block.world, h.block.spawn);
        if (!placed || !placed.unwrap()) {
            return Err(std::string("a deformable does not fit the tier it moves to"));
        }
        const auto moved =
            std::find_if(blocks_.begin(), blocks_.end(), [&](const Block &block) { return block.id == h.block.id; });
        moved->holders = std::move(h.block.holders);
        for (const char *name : {"state.x", "state.previous", "state.inertial", "state.lagged"}) {
            if (auto written = writePoints(name, h.block.id, h.positions); !written) {
                return written;
            }
        }
        if (auto written = writePoints("state.v", h.block.id, h.velocities); !written) {
            return written;
        }
    }
    if (auto written = writeHolders(); !written) {
        return written;
    }
    if (interval_ > 0.0) {
        return runOpen();
    }
    return Ok(unit);
}

Result<Unit, std::string> DeformablePools::validate() const {
    const DeformableTier &t = tier();
    const std::array<u32, pool_count> capacities = poolCapacities(t);
    for (u32 w = 0; w < worlds_.size(); ++w) {
        const World &state = worlds_[w];
        for (usize pool = 0; pool < pool_count; ++pool) {
            std::vector<std::pair<u32, u32>> spans = state.ranges[pool].free();
            for (const Block &held : blocks_) {
                if (held.world == w && held.rows[pool].second > 0) {
                    spans.emplace_back(held.rows[pool].first - (w * capacities[pool]), held.rows[pool].second);
                }
            }
            std::sort(spans.begin(), spans.end());
            u32 next = 0;
            for (const auto &[first, count] : spans) {
                if (first != next) {
                    return Err(utils::format("world {}'s pool {} rows overlap or leave a gap at {}", w, pool, next));
                }
                next = first + count;
            }
            if (next != capacities[pool]) {
                return Err(
                    utils::format("world {}'s pool {} rows cover {} of its {}", w, pool, next, capacities[pool]));
            }
        }
        for (u32 b = 0; b < state.blocks.size(); ++b) {
            if (!state.blocks[b]) {
                continue;
            }
            const Option<std::pair<u32, u32>> found = block(*state.blocks[b]);
            if (!found || found->first != w || found->second != b) {
                return Err(utils::format("world {}'s block {} names a deformable that is not there", w, b));
            }
        }
    }
    auto pinned = batch_->read<i32>("model.pinned");
    auto colors = batch_->read<i32>("particle_colors");
    auto listed = batch_->read<i32>("colors.vertices");
    auto color_offsets = batch_->read<i32>("colors.offsets");
    if (!pinned || !colors || !listed || !color_offsets) {
        return Err(std::string("cannot read the particle rows back"));
    }
    const usize all = static_cast<usize>(t.worlds) * t.particles;
    std::vector<u8> held(all, 0);
    for (const Block &block : blocks_) {
        for (u32 p = 0; p < block.rows[Particles].second; ++p) {
            held[block.rows[Particles].first + p] = 1;
        }
    }
    std::vector<i32> live;
    for (usize p = 0; p < all; ++p) {
        if ((pinned.unwrap()[p] == layout_->empty) == (held[p] != 0)) {
            return Err("particle row " + std::to_string(p) + "'s occupancy disagrees with the blocks");
        }
        if (held[p] != 0) {
            if (colors.unwrap()[p] < 0) {
                return Err("held particle row " + std::to_string(p) + " has no color");
            }
            live.push_back(static_cast<i32>(p));
        }
    }
    const std::vector<i32> &offsets = color_offsets.unwrap();
    std::vector<i32> sorted(listed.unwrap().begin(), listed.unwrap().begin() + offsets.back());
    std::sort(sorted.begin(), sorted.end());
    if (sorted != live) {
        return Err(std::string("the color lists do not list exactly the held particles"));
    }
    for (usize c = 0; c + 1 < offsets.size(); ++c) {
        for (i32 at = offsets[c]; at < offsets[c + 1]; ++at) {
            const i32 member = listed.unwrap()[static_cast<usize>(at)];
            if (colors.unwrap()[static_cast<usize>(member)] != static_cast<i32>(c) ||
                (at > offsets[c] && listed.unwrap()[static_cast<usize>(at) - 1] >= member)) {
                return Err("color " + std::to_string(c) + "'s list is not its particles ascending");
            }
        }
    }
    return Ok(unit);
}

} // namespace vernon::physics
