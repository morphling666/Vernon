#include "physics/continuum_pools.h"

#include "utils/format.hpp"

#include <algorithm>
#include <cmath>
#include <tuple>
#include <variant>

namespace vernon::physics {
namespace {

/// The point state a rebind carries over, with each row's reals; a bed's empty rows are massless.
constexpr std::array<std::pair<const char *, usize>, 6> carried = {
    std::pair{"state.x", 3},      std::pair{"state.v", 3},    std::pair{"state.affine", 9},
    std::pair{"state.stress", 6}, std::pair{"model.mass", 1}, std::pair{"model.volume", 1}};
constexpr f64 pi = 3.14159265358979323846;

/// The rows a robot-local bed of lattice `cells` holds beyond its points (continuum_pool.py `bed_slack`).
u32 bedSlack(const std::array<u32, 3> &cells) { return 2 * (cells[0] + cells[1]) * cells[2]; }

Result<ContinuumTier, std::string> tierOf(const std::filesystem::path &file) {
    auto document = readTierDocument(file);
    if (!document) {
        return Err(std::move(document).unwrap_err());
    }
    LayoutFields field(document.unwrap().at("layout"));
    ContinuumTier tier;
    tier.world_file = file;
    tier.worlds = field("/tier/worlds");
    tier.points = field("/tier/points");
    tier.blocks = field("/tier/blocks");
    tier.regions = field("/tier/regions");
    tier.lattice = field("/tier/lattice");
    tier.width = field("/tier/width");
    tier.colliders = ColliderCapacity{
        field("/colliders/colliders"), field("/colliders/vertices"), field("/colliders/triangles"), 0, 0,
        field("/colliders/bodies")};
    tier.dofs = field("/colliders/dofs");
    tier.library = field("/colliders/library");
    if (!field.missing().empty()) {
        return Err(file.string() + ": its layout has no " + field.missing());
    }
    if (tier.worlds == 0 || tier.points == 0 || tier.regions == 0 || tier.lattice == 0 || tier.width == 0) {
        return Err(file.string() + ": a tier holds a world, points, regions, a spawn's lattice and a system's dof");
    }
    return Ok(std::move(tier));
}

/// `value` in the device's precision, as the device compares it.
f64 inReal(f64 value, VernonDataType real) {
    return real == VERNON_DATA_F64 ? value : static_cast<f64>(static_cast<f32>(value));
}

} // namespace

Result<RegionLattice, std::string> regionLattice(const ContinuumRegion &region, f64 step, VernonDataType real) {
    if (!(step > 0.0)) {
        return Err(std::string("a region's lattice pitch is positive"));
    }
    RegionLattice lattice;
    // `nearbyint` rounds half to even, as numpy's `round` does.
    if (const auto *box = std::get_if<geometry::Box3f>(&region)) {
        lattice.inside = 1;
        for (usize k = 0; k < 3; ++k) {
            const f64 half = static_cast<f64>(box->size()[static_cast<Eigen::Index>(k)]) / 2.0;
            if (!(half > 0.0) || !std::isfinite(half)) {
                return Err(std::string("a box region is of positive finite size"));
            }
            const f64 cells = std::max(std::nearbyint(2.0 * half / step), 1.0);
            lattice.cells[k] = static_cast<u32>(cells);
            lattice.pitch[k] = 2.0 * half / cells;
            lattice.inside *= lattice.cells[k];
        }
        return Ok(lattice);
    }
    f64 radius = 0.0;
    f64 length = 0.0;
    if (const auto *sphere = std::get_if<geometry::Sphere3f>(&region)) {
        radius = sphere->radius();
    } else if (const auto *capsule = std::get_if<geometry::Capsule3f>(&region)) {
        radius = capsule->radius();
        length = static_cast<f64>(capsule->length()) / 2.0;
    }
    if (!(radius > 0.0) || !(length >= 0.0) || !std::isfinite(radius + length)) {
        return Err(std::string("a round region is of positive finite radius"));
    }
    const i64 across = std::max<i64>(static_cast<i64>(std::floor(2.0 * radius / step)), 1);
    const i64 along = std::max<i64>(static_cast<i64>(std::floor(2.0 * (length + radius) / step)), 1);
    lattice.cells = {static_cast<u32>(across), static_cast<u32>(across), static_cast<u32>(along)};
    lattice.pitch = {step, step, step};
    lattice.axial = static_cast<i32>(std::nearbyint(2.0 * length / step));
    const f64 scaled = 2.0 * radius / step;
    lattice.threshold = inReal(scaled * scaled, real);
    // Cell offsets in half-pitches about the center: `2 i + 1 - n`.
    for (i64 x = 0; x < across; ++x) {
        for (i64 y = 0; y < across; ++y) {
            for (i64 z = 0; z < along; ++z) {
                const i64 dx = (2 * x) + 1 - across;
                const i64 dy = (2 * y) + 1 - across;
                const i64 dz = std::max<i64>(std::abs((2 * z) + 1 - along) - lattice.axial, 0);
                if (static_cast<f64>((dx * dx) + (dy * dy) + (dz * dz)) <= lattice.threshold) {
                    ++lattice.inside;
                }
            }
        }
    }
    return Ok(lattice);
}

/// The fields of the rows a spawn stages and the System writes, read off the tier world file's layout
/// (continuum_tiers.py `layout`), each the index of its first value in its row.
struct ContinuumPools::Layout {
    f64 lightest{};
    /// The times a step runs its chunk of sweeps, which reach the cooked cap of sweeps.
    u32 chunks{};
    /// Whether a world can stop short of the cap, on its residual.
    bool stops{};
    struct {
        u32 fields, interval, elapsed;
    } coupling{};
    struct {
        i32 box, sphere, capsule;
    } kinds{};
    struct {
        u32 fields, first, count, cells, kind, axial, material, reals, rotation, translation, velocity, pitch,
            threshold, mass, volume, row;
    } stage{};
    struct {
        u32 fields, first, count;
    } clear{};
    struct {
        u32 ints, first, count, material, cells, offset, shift, short_cells;
        u32 reals, axis, center, pitch, mass, volume;
    } bed{};
    struct {
        u32 fields, kind, mu, lam, a;
        i32 sand;
    } material{};
    struct {
        u32 fields, step, gravity, spacing, origin, margin;
    } settings{};
    struct {
        u32 fields, gravity, plane_normal, plane_offset, contact, ground_friction, lightest, walls, wall_axis,
            wall_center, wall_half;
    } world{};
    struct {
        u32 fields, blocks, lost, iterations, contacts;
    } stats{};

    /// `m`'s granular row (continuum_cook.py `Sand.row`): its Lame parameters and the sine of its friction angle.
    Result<std::vector<f64>, std::string> materialRow(const PhysicsMaterialAsset &m) const {
        if (!m.density || !m.elastic || !m.granular) {
            return Err(std::string("a continuum's material has a density and elastic and granular sections"));
        }
        const f64 young = m.elastic->young;
        const f64 poisson = m.elastic->poisson;
        std::vector<f64> row(material.fields, 0.0);
        row[material.kind] = static_cast<f64>(material.sand);
        row[material.mu] = young / (2.0 * (1.0 + poisson));
        row[material.lam] = young * poisson / ((1.0 + poisson) * (1.0 - (2.0 * poisson)));
        row[material.a] = std::sin(m.granular->friction_angle * pi / 180.0);
        return Ok(std::move(row));
    }

    static Result<Layout, std::string> read(const nlohmann::json &layout) {
        LayoutFields f(layout);
        Layout l;
        l.lightest = f.real("/lightest");
        l.chunks = f("/options/chunks");
        l.stops = f.real("/options/tolerance") > 0.0;
        l.coupling = {f("/coupling/fields"), f("/coupling/interval"), f("/coupling/elapsed")};
        l.kinds = {f.integer("/regions/box"), f.integer("/regions/sphere"), f.integer("/regions/capsule")};
        l.stage = {f("/stage/fields"),    f("/stage/first"),       f("/stage/count"),    f("/stage/cells"),
                   f("/stage/kind"),      f("/stage/axial"),       f("/stage/material"), f("/stage/reals"),
                   f("/stage/rotation"),  f("/stage/translation"), f("/stage/velocity"), f("/stage/pitch"),
                   f("/stage/threshold"), f("/stage/mass"),        f("/stage/volume"),   f("/stage/row")};
        l.clear = {f("/clear/fields"), f("/clear/first"), f("/clear/count")};
        l.bed = {f("/bed/ints"),   f("/bed/first"), f("/bed/count"), f("/bed/material"), f("/bed/cells"),
                 f("/bed/offset"), f("/bed/shift"), f("/bed/short"), f("/bed/reals"),    f("/bed/axis"),
                 f("/bed/center"), f("/bed/pitch"), f("/bed/mass"),  f("/bed/volume")};
        l.material = {f("/material/fields"), f("/material/kind"), f("/material/mu"),
                      f("/material/lam"),    f("/material/a"),    f.integer("/material/sand")};
        l.settings = {f("/settings/fields"),  f("/settings/step"),   f("/settings/gravity"),
                      f("/settings/spacing"), f("/settings/origin"), f("/settings/margin")};
        l.world = {f("/world/fields"),       f("/world/gravity"),  f("/world/plane_normal"),
                   f("/world/plane_offset"), f("/world/contact"),  f("/world/ground_friction"),
                   f("/world/lightest"),     f("/world/walls"),    f("/world/wall_axis"),
                   f("/world/wall_center"),  f("/world/wall_half")};
        l.stats = {f("/stats/fields"), f("/stats/blocks"), f("/stats/lost"), f("/stats/iterations"),
                   f("/stats/contacts")};
        const u32 triangle_fields = f("/triangle/fields");
        const u32 corners = f("/triangle/corners");
        const u32 edge_owned = f("/triangle/edge_owned");
        const u32 vertex_owned = f("/triangle/vertex_owned");
        if (!f.missing().empty()) {
            return Err("its layout has no " + f.missing());
        }
        if (triangle_fields != ColliderTables::triangle_fields || corners != 0 || edge_owned != 3 ||
            vertex_owned != 6) {
            return Err(std::string("its collider triangle rows are not the collider tables'"));
        }
        if (l.coupling.fields <= std::max(l.coupling.interval, l.coupling.elapsed) ||
            l.stage.fields < l.stage.cells + 3 ||
            l.stage.fields <= std::max({l.stage.first, l.stage.count, l.stage.kind, l.stage.axial, l.stage.material}) ||
            l.stage.reals < l.stage.row + l.material.fields || l.stage.row < l.stage.volume + 1 ||
            l.clear.fields <= std::max(l.clear.first, l.clear.count) ||
            l.bed.ints < std::max({l.bed.cells + 3, l.bed.offset + 2, l.bed.shift + 2}) ||
            l.bed.ints <= std::max({l.bed.first, l.bed.count, l.bed.material, l.bed.short_cells}) ||
            l.bed.reals < std::max({l.bed.axis + 2, l.bed.center + 3, l.bed.pitch + 3}) ||
            l.bed.reals <= std::max(l.bed.mass, l.bed.volume) ||
            l.material.fields <= std::max({l.material.kind, l.material.mu, l.material.lam, l.material.a}) ||
            l.settings.fields < std::max({l.settings.gravity, l.settings.origin}) + 3 ||
            l.settings.fields <= std::max({l.settings.step, l.settings.spacing, l.settings.margin}) ||
            l.world.fields < std::max(l.world.gravity, l.world.plane_normal) + 3 ||
            l.world.fields <= std::max({l.world.plane_offset, l.world.contact, l.world.ground_friction,
                                        l.world.lightest, l.world.walls}) ||
            l.world.fields < std::max({l.world.wall_axis, l.world.wall_center, l.world.wall_half}) + 2 ||
            l.stats.fields <= std::max({l.stats.blocks, l.stats.lost, l.stats.iterations, l.stats.contacts})) {
            return Err(std::string("its layout's fields do not hold their rows"));
        }
        if (!(l.lightest > 0.0)) {
            return Err(std::string("its lightest node's share is not positive"));
        }
        if (l.chunks == 0) {
            return Err(std::string("its step runs no chunk of sweeps"));
        }
        return Ok(std::move(l));
    }
};

/// A spawned region: its world, its material slot among the world's, its rows `[first, first + count)` (global), its
/// points' mass and volume, its lattice and what it was spawned from, which a rebind spawns again.
struct ContinuumPools::Region {
    Id id{};
    u32 world{};
    u32 slot{};
    u32 first{};
    u32 count{};
    f64 mass{};
    f64 volume{};
    u32 cells{};
    RegionLattice lattice;
    ContinuumSpawn spawn;
};

/// A world's free point rows, per material slot the region holding it, its bed, the body row the bed follows and its
/// window as the host shifted it: its offset in cells from where it spawned and its last shift.
struct ContinuumPools::World {
    RowRanges rows{0};
    std::vector<Option<Id>> slots;
    Option<Id> bed;
    i32 follow{-1};
    std::array<i32, 2> offset{};
    std::array<i32, 2> shift{};
};

ContinuumPools::~ContinuumPools() = default;

Result<std::vector<ContinuumTier>, std::string> ContinuumPools::tiers(const std::filesystem::path &directory,
                                                                      program::DeviceRole role) {
    const std::string suffix = role == program::DeviceRole::Host ? "_f64.world.json" : "_f32.world.json";
    std::vector<ContinuumTier> tiers;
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
        return Err("no continuum tier is cooked under " + directory.string());
    }
    return Ok(std::move(tiers));
}

Result<std::unique_ptr<ContinuumPools>, std::string> ContinuumPools::create(std::vector<ContinuumTier> tiers,
                                                                            u32 worlds, program::DeviceRole role) {
    const auto fitting =
        std::find_if(tiers.begin(), tiers.end(), [&](const ContinuumTier &tier) { return tier.worlds >= worlds; });
    if (fitting == tiers.end()) {
        return Err("no continuum tier holds " + std::to_string(worlds) + " worlds");
    }
    std::unique_ptr<ContinuumPools> pools(new ContinuumPools());
    pools->tiers_ = std::move(tiers);
    pools->role_ = role;
    if (auto loaded = pools->load(static_cast<usize>(fitting - pools->tiers_.begin())); !loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    return Ok(std::move(pools));
}

Result<Unit, std::string> ContinuumPools::load(usize tier) {
    const ContinuumTier &t = tiers_[tier];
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
    auto batch = BatchPhysics::load(t.world_file, role_);
    if (!batch) {
        return Err(std::move(batch).unwrap_err());
    }
    auto settings = batch.unwrap()->readReals("settings");
    if (!settings || settings.unwrap().size() != layout.unwrap().settings.fields) {
        return failed("its settings are not a row of its settings fields");
    }
    const Layout &l = layout.unwrap();
    if (spacing_ == 0.0) {
        spacing_ = settings.unwrap()[l.settings.spacing];
    }
    if (!(settings.unwrap()[l.settings.spacing] > 0.0)) {
        return failed("its cooked spacing is not positive");
    }
    layout_ = std::make_unique<Layout>(std::move(layout).unwrap());
    batch_ = std::move(batch).unwrap();
    // The cooked row's margin is a share of its spacing, which every spacing keeps.
    std::vector<f64> cooked = std::move(settings).unwrap();
    margin_share_ = cooked[layout_->settings.margin] / cooked[layout_->settings.spacing];
    settings_ = std::move(cooked);
    step_ = 0.0;
    tier_ = tier;
    std::vector<World> worlds(t.worlds);
    for (World &world : worlds) {
        world.rows = RowRanges(t.points);
        world.slots.assign(t.regions, none);
    }
    worlds_ = std::move(worlds);
    gravity_.resize(t.worlds, Eigen::Vector3d(0.0, 0.0, -9.81));
    return Ok(unit);
}

i32 ContinuumPools::kind() const { return layout_->material.sand; }

Result<Unit, std::string> ContinuumPools::reserve(u32 worlds) {
    if (worlds <= tier().worlds) {
        return Ok(unit);
    }
    return rebind(worlds, none);
}

Result<Unit, std::string> ContinuumPools::setGrid(f64 spacing, u32 per_axis) {
    if (!(spacing > 0.0) || !std::isfinite(spacing) || per_axis == 0) {
        return Err(std::string("a continuum grid is of a positive spacing and a point per spacing"));
    }
    spacing_ = spacing;
    per_axis_ = per_axis;
    step_ = 0.0;
    return Ok(unit);
}

Result<Unit, std::string> ContinuumPools::setWorld(u32 world, const Eigen::Vector3d &gravity) {
    if (world >= worlds_.size()) {
        return Err("world " + std::to_string(world) + " is beyond the tier's " + std::to_string(worlds_.size()));
    }
    gravity_[world] = gravity;
    return Ok(unit);
}

Result<Unit, std::string> ContinuumPools::setLibrary(ColliderLibrary library) {
    library_ = std::move(library);
    return writeLibraryTables(*batch_, library_, tier().worlds, tier().library, true);
}

Result<Unit, std::string> ContinuumPools::setRigid(CoupledRigidRows rows) {
    if (auto valid = rows.validate(); !valid) {
        return valid;
    }
    rigid_ = std::move(rows);
    return writeRigidRows(*batch_, rigid_);
}

Result<Unit, std::string> ContinuumPools::setTrees(std::vector<CoupledTree> trees, u32 links) {
    if (auto written = writeTreeTables(*batch_, trees, links, tier().width); !written) {
        return written;
    }
    trees_ = std::move(trees);
    tree_links_ = std::max<u32>(links, 1);
    return Ok(unit);
}

Result<Unit, std::string> ContinuumPools::open(f64 interval) {
    if (!(interval > 0.0)) {
        return Err(std::string("a coupling interval is of a positive time"));
    }
    const Layout &l = *layout_;
    interval_ = interval;
    if (step_ == 0.0) {
        if (auto written = writeSettings(interval); !written) {
            return written;
        }
    }
    // A world's ground is its library's plane, which the opening sets; without one it has none.
    std::vector<f64> rows(static_cast<usize>(tier().worlds) * l.world.fields, 0.0);
    for (usize w = 0; w < worlds_.size(); ++w) {
        putVector(rows, (w * l.world.fields) + l.world.gravity, gravity_[w]);
    }
    for (const Region &region : regions_) {
        f64 &lightest = rows[(static_cast<usize>(region.world) * l.world.fields) + l.world.lightest];
        lightest = std::max(lightest, l.lightest * region.mass);
    }
    bool shifted = false;
    for (u32 w = 0; w < worlds_.size(); ++w) {
        World &state = worlds_[w];
        if (!state.bed) {
            continue;
        }
        state.shift = {0, 0};
        const Id id = *state.bed;
        const Region &region =
            *std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
        const auto body = static_cast<usize>(state.follow);
        if (state.follow >= 0 && (body + 1) * 7 <= rigid_.q.size()) {
            // A link's row holds where it was a substep ago; its pose as the step sensed it is its tree's.
            Eigen::Vector2d origin(rigid_.q[(body * 7) + 4], rigid_.q[(body * 7) + 5]);
            const i32 tree = rigid_.link[2 * body];
            if (tree >= 0) {
                const usize at = ((static_cast<usize>(tree) * rigid_.link_columns) +
                                  static_cast<usize>(rigid_.link[(2 * body) + 1])) *
                                 7;
                origin = Eigen::Vector2d(rigid_.link_poses[at], rigid_.link_poses[at + 1]);
            }
            const std::array<f64, 6> frame = bedFrame(w);
            const Eigen::Vector2d d = origin - Eigen::Vector2d(frame[2], frame[3]);
            const std::array<f64, 2> local = {((frame[0] * d.x()) + (frame[1] * d.y())) / region.lattice.pitch[0],
                                              ((frame[0] * d.y()) - (frame[1] * d.x())) / region.lattice.pitch[1]};
            for (usize k = 0; k < 2; ++k) {
                state.shift[k] = local[k] > 1.0 ? 1 : local[k] < -1.0 ? -1 : 0;
                state.offset[k] += state.shift[k];
                shifted = shifted || state.shift[k] != 0;
            }
        }
        const std::array<f64, 6> frame = bedFrame(w);
        const usize row = static_cast<usize>(w) * l.world.fields;
        rows[row + l.world.walls] = 1.0;
        rows[row + l.world.wall_axis] = frame[0];
        rows[row + l.world.wall_axis + 1] = frame[1];
        rows[row + l.world.wall_center] = frame[2];
        rows[row + l.world.wall_center + 1] = frame[3];
        rows[row + l.world.wall_half] = frame[4] - (0.5 * region.lattice.pitch[0]);
        rows[row + l.world.wall_half + 1] = frame[5] - (0.5 * region.lattice.pitch[1]);
    }
    if (auto written = batch_->writeReals("worlds", rows); !written) {
        return written;
    }
    if (auto written = batch_->writeRealRange("coupling.settings", l.coupling.interval, {interval}); !written) {
        return written;
    }
    if (shifted) {
        for (u32 w = 0; w < worlds_.size(); ++w) {
            if (!worlds_[w].bed) {
                continue;
            }
            const Id id = *worlds_[w].bed;
            const Region &region =
                *std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
            if (auto written = writeBed(w, &region); !written) {
                return written;
            }
        }
        if (auto ran = batch_->run("follow"); !ran) {
            return ran;
        }
    }
    return batch_->run("open");
}

std::array<f64, 6> ContinuumPools::bedFrame(u32 world) const {
    const World &state = worlds_[world];
    const Id id = *state.bed;
    const Region &region =
        *std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
    const std::array<f64, 9> rotation = poseRotation(region.spawn.orientation);
    const f64 c = rotation[0];
    const f64 s = rotation[3];
    const f64 along = state.offset[0] * region.lattice.pitch[0];
    const f64 across = state.offset[1] * region.lattice.pitch[1];
    return {c,
            s,
            region.spawn.position.x() + (c * along) - (s * across),
            region.spawn.position.y() + (s * along) + (c * across),
            0.5 * region.lattice.cells[0] * region.lattice.pitch[0],
            0.5 * region.lattice.cells[1] * region.lattice.pitch[1]};
}

Result<Unit, std::string> ContinuumPools::writeSettings(f64 step) {
    const Layout &l = *layout_;
    settings_[l.settings.step] = step;
    settings_[l.settings.spacing] = spacing_;
    for (u32 k = 0; k < 3; ++k) {
        settings_[l.settings.origin + k] = 0.0;
    }
    settings_[l.settings.margin] = margin_share_ * spacing_;
    if (auto written = batch_->writeReals("settings", settings_); !written) {
        return written;
    }
    step_ = step;
    return Ok(unit);
}

Result<ContinuumPools::Id, std::string> ContinuumPools::spawn(u32 world, ContinuumSpawn spawn) {
    if (auto row = layout_->materialRow(spawn.material); !row) {
        return Err(std::move(row).unwrap_err());
    }
    const Id id = next_++;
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
        auto lattice = regionLattice(spawn.region, spacing_ / per_axis_, batch_->real());
        if (!lattice) {
            return Err(std::move(lattice).unwrap_err());
        }
        const std::array<u32, 3> &cells = lattice.unwrap().cells;
        const u32 rows = lattice.unwrap().inside + (spawn.follows ? bedSlack(cells) : 0);
        const std::array<u32, 3> extra = {world, rows, cells[0] * cells[1] * cells[2]};
        if (auto moved = rebind(static_cast<u32>(worlds_.size()), extra); !moved) {
            return Err(std::move(moved).unwrap_err());
        }
        auto again = place(id, world, spawn);
        if (!again) {
            return Err(std::move(again).unwrap_err());
        }
        if (!again.unwrap()) {
            return Err(std::string("the continuum does not fit the tier it moved to"));
        }
    }
    return Ok(id);
}

Result<Option<Unit>, std::string> ContinuumPools::place(Id id, u32 world, const ContinuumSpawn &spawn) {
    const ContinuumTier &t = tier();
    const Layout &l = *layout_;
    auto lattice = regionLattice(spawn.region, spacing_ / per_axis_, batch_->real());
    if (!lattice) {
        return Err(std::move(lattice).unwrap_err());
    }
    const RegionLattice &cells = lattice.unwrap();
    const u32 count = cells.cells[0] * cells.cells[1] * cells.cells[2];
    if (cells.inside == 0) {
        return Err(std::string("the region holds no lattice cell"));
    }
    World &state = worlds_[world];
    const std::array<f64, 9> rotation = poseRotation(spawn.orientation);
    u32 rows = cells.inside;
    if (spawn.follows) {
        if (!std::holds_alternative<geometry::Box3f>(spawn.region)) {
            return Err(std::string("a robot-local bed is a box"));
        }
        if (std::abs(rotation[2]) > 1e-9 || std::abs(rotation[5]) > 1e-9) {
            return Err(std::string("a robot-local bed stands upright on its z"));
        }
        if (state.bed) {
            return Err("world " + std::to_string(world) + " holds a robot-local bed");
        }
        rows += bedSlack(cells.cells);
    }
    const auto free_slot =
        std::find_if(state.slots.begin(), state.slots.end(), [](const Option<Id> &held) { return !held; });
    if (count > t.lattice || free_slot == state.slots.end()) {
        return Ok(Option<Unit>());
    }
    const Option<u32> start = state.rows.take(rows);
    if (!start) {
        return Ok(Option<Unit>());
    }
    auto row = l.materialRow(spawn.material);
    if (!row) {
        state.rows.give(*start, rows);
        return Err(std::move(row).unwrap_err());
    }
    Region region;
    region.id = id;
    region.world = world;
    region.slot = static_cast<u32>(free_slot - state.slots.begin());
    region.first = (world * t.points) + *start;
    region.count = rows;
    region.cells = count;
    region.lattice = cells;
    region.spawn = spawn;
    region.volume = cells.pitch[0] * cells.pitch[1] * cells.pitch[2];
    region.mass = *spawn.material.density * region.volume;

    std::vector<i32> counts(l.stage.fields, 0);
    counts[l.stage.first] = static_cast<i32>(region.first);
    counts[l.stage.count] = static_cast<i32>(cells.inside);
    for (u32 k = 0; k < 3; ++k) {
        counts[l.stage.cells + k] = static_cast<i32>(cells.cells[k]);
    }
    const ContinuumRegion &shape = spawn.region;
    counts[l.stage.kind] = std::holds_alternative<geometry::Box3f>(shape)      ? l.kinds.box
                           : std::holds_alternative<geometry::Sphere3f>(shape) ? l.kinds.sphere
                                                                               : l.kinds.capsule;
    counts[l.stage.axial] = cells.axial;
    counts[l.stage.material] = static_cast<i32>((world * t.regions) + region.slot);
    std::vector<f64> reals(l.stage.reals, 0.0);
    std::copy(rotation.begin(), rotation.end(), reals.begin() + l.stage.rotation);
    putVector(reals, l.stage.translation, spawn.position);
    putVector(reals, l.stage.velocity, spawn.velocity);
    putVector(reals, l.stage.pitch, Eigen::Vector3d(cells.pitch[0], cells.pitch[1], cells.pitch[2]));
    reals[l.stage.threshold] = cells.threshold;
    reals[l.stage.mass] = region.mass;
    reals[l.stage.volume] = region.volume;
    std::copy(row.unwrap().begin(), row.unwrap().end(), reals.begin() + l.stage.row);
    const auto failed = [&](std::string error) -> Result<Option<Unit>, std::string> {
        state.rows.give(*start, rows);
        return Err(std::move(error));
    };
    if (auto written = batch_->write("staging.counts", counts.data(), counts.size() * sizeof(i32)); !written) {
        return failed(std::move(written).unwrap_err());
    }
    if (auto written = batch_->writeReals("staging.reals", reals); !written) {
        return failed(std::move(written).unwrap_err());
    }
    if (auto ran = batch_->run("spawn"); !ran) {
        return failed(std::move(ran).unwrap_err());
    }
    if (spawn.follows) {
        state.offset = {0, 0};
        state.shift = {0, 0};
        state.follow = -1;
        if (auto written = writeBed(world, &region); !written) {
            return failed(std::move(written).unwrap_err());
        }
        state.bed = Option<Id>(id);
    }
    *free_slot = Option<Id>(id);
    const auto after = std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id > id; });
    regions_.insert(after, std::move(region));
    step_ = 0.0;
    return Ok(Option<Unit>(unit));
}

Option<u32> ContinuumPools::worldOf(Id id) const {
    const auto found =
        std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
    if (found == regions_.end()) {
        return none;
    }
    return Option<u32>(found->world);
}

Result<Unit, std::string> ContinuumPools::despawn(Id id) {
    const auto found =
        std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
    if (found == regions_.end()) {
        return Err("continuum " + std::to_string(id) + " is not spawned");
    }
    const Layout &l = *layout_;
    std::vector<i32> clear(l.clear.fields, 0);
    clear[l.clear.first] = static_cast<i32>(found->first);
    clear[l.clear.count] = static_cast<i32>(found->count);
    if (auto written = batch_->write("clear", clear.data(), clear.size() * sizeof(i32)); !written) {
        return written;
    }
    if (auto ran = batch_->run("clear"); !ran) {
        return ran;
    }
    World &state = worlds_[found->world];
    if (state.bed && *state.bed == id) {
        if (auto written = writeBed(found->world, nullptr); !written) {
            return written;
        }
        state.bed = none;
        state.follow = -1;
        state.offset = {0, 0};
        state.shift = {0, 0};
    }
    state.rows.give(found->first - (found->world * tier().points), found->count);
    state.slots[found->slot] = none;
    regions_.erase(found);
    step_ = 0.0;
    return Ok(unit);
}

Result<Unit, std::string> ContinuumPools::writeBed(u32 world, const Region *region) {
    const Layout &l = *layout_;
    std::vector<i32> ints(l.bed.ints, 0);
    std::vector<f64> reals(l.bed.reals, 0.0);
    if (region != nullptr) {
        const World &state = worlds_[world];
        ints[l.bed.first] = static_cast<i32>(region->first);
        ints[l.bed.count] = static_cast<i32>(region->count);
        ints[l.bed.material] = static_cast<i32>((world * tier().regions) + region->slot);
        for (u32 k = 0; k < 3; ++k) {
            ints[l.bed.cells + k] = static_cast<i32>(region->lattice.cells[k]);
            reals[l.bed.pitch + k] = region->lattice.pitch[k];
        }
        for (u32 k = 0; k < 2; ++k) {
            ints[l.bed.offset + k] = state.offset[k];
            ints[l.bed.shift + k] = state.shift[k];
        }
        const std::array<f64, 9> rotation = poseRotation(region->spawn.orientation);
        reals[l.bed.axis] = rotation[0];
        reals[l.bed.axis + 1] = rotation[3];
        putVector(reals, l.bed.center, region->spawn.position);
        reals[l.bed.mass] = region->mass;
        reals[l.bed.volume] = region->volume;
    }
    if (auto written = batch_->writeRange("beds.ints", ints.data(), ints.size() * sizeof(i32),
                                          static_cast<usize>(world) * l.bed.ints * sizeof(i32));
        !written) {
        return written;
    }
    return batch_->writeRealRange("beds.reals", static_cast<usize>(world) * l.bed.reals, reals);
}

Result<Unit, std::string> ContinuumPools::follow(u32 world, i32 body) {
    if (world >= worlds_.size() || !worlds_[world].bed) {
        return Err("world " + std::to_string(world) + " holds no robot-local bed");
    }
    if (body < -1) {
        return Err("a bed follows a body row or none, not " + std::to_string(body));
    }
    worlds_[world].follow = body;
    return Ok(unit);
}

Result<BedWindow, std::string> ContinuumPools::bedWindow(u32 world) const {
    if (world >= worlds_.size() || !worlds_[world].bed) {
        return Err("world " + std::to_string(world) + " holds no robot-local bed");
    }
    const Layout &l = *layout_;
    i32 short_cells = 0;
    if (auto read = batch_->readRange("beds.ints", &short_cells, sizeof(i32),
                                      ((static_cast<usize>(world) * l.bed.ints) + l.bed.short_cells) * sizeof(i32));
        !read) {
        return Err(std::move(read).unwrap_err());
    }
    const World &state = worlds_[world];
    BedWindow window;
    window.offset = state.offset;
    window.shift = state.shift;
    window.short_cells = static_cast<u32>(short_cells);
    const Id id = *state.bed;
    const Region &region =
        *std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
    const std::array<f64, 6> frame = bedFrame(world);
    window.displacement = {frame[2] - region.spawn.position.x(), frame[3] - region.spawn.position.y(), 0.0};
    return Ok(window);
}

Result<Unit, std::string> ContinuumPools::step(f64 time_step) {
    if (!(time_step > 0.0)) {
        return Err(std::string("a continuum step is of a positive time"));
    }
    if (time_step != step_) {
        if (auto written = writeSettings(time_step); !written) {
            return written;
        }
    }
    if (auto written = batch_->writeRealRange("coupling.settings", layout_->coupling.elapsed, {time_step}); !written) {
        return written;
    }
    for (const char *program : {"close", "step"}) {
        if (auto ran = batch_->run(program); !ran) {
            return ran;
        }
    }
    for (u32 chunk = 0; chunk < layout_->chunks; ++chunk) {
        if (auto ran = batch_->run("sweeps"); !ran) {
            return ran;
        }
        if (!layout_->stops || chunk + 1 == layout_->chunks) {
            continue;
        }
        // A chunk after every world stopped still pays its launches; one count read back, which waits for the
        // queued work, costs less once worlds stop on their residuals.
        u32 sweeping = 0;
        if (auto read = batch_->readRange("grids.worlds", &sweeping, sizeof(sweeping), 0); !read) {
            return read;
        }
        if (sweeping == 0) {
            break;
        }
    }
    for (const char *program : {"results", "respond"}) {
        if (auto ran = batch_->run(program); !ran) {
            return ran;
        }
    }
    return Ok(unit);
}

Result<std::vector<Eigen::Vector3d>, std::string> ContinuumPools::points(const std::string &storage, Id id) const {
    const auto found =
        std::find_if(regions_.begin(), regions_.end(), [&](const Region &held) { return held.id == id; });
    if (found == regions_.end()) {
        return Err("continuum " + std::to_string(id) + " is not spawned");
    }
    auto values =
        batch_->readRealRange(storage, 3 * static_cast<usize>(found->first), 3 * static_cast<usize>(found->count));
    if (!values) {
        return Err(std::move(values).unwrap_err());
    }
    std::vector<i32> material(found->count, 0);
    if (auto read = batch_->readRange("model.material", material.data(), material.size() * sizeof(i32),
                                      static_cast<usize>(found->first) * sizeof(i32));
        !read) {
        return Err(std::move(read).unwrap_err());
    }
    std::vector<Eigen::Vector3d> points;
    points.reserve(found->count);
    for (u32 p = 0; p < found->count; ++p) {
        if (material[p] >= 0) {
            points.push_back(vectorAt(values.unwrap(), 3 * static_cast<usize>(p)));
        }
    }
    return Ok(std::move(points));
}

Result<std::vector<Eigen::Vector3d>, std::string> ContinuumPools::positions(Id id) const {
    return points("state.x", id);
}

Result<std::vector<Eigen::Vector3d>, std::string> ContinuumPools::velocities(Id id) const {
    return points("state.v", id);
}

Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> ContinuumPools::reactions(u32 world) const {
    return readReactions(*batch_, world, tier().colliders.colliders);
}

Result<std::vector<i32>, std::string> ContinuumPools::slotShapes(u32 world) const {
    return worldRows(*batch_, "coupling.slot_shapes", world, tier().colliders.colliders);
}

Result<std::vector<i32>, std::string> ContinuumPools::bodyRows(u32 world) const {
    return worldRows(*batch_, "coupling.body_rows", world, tier().colliders.bodies);
}

Result<Unit, std::string> ContinuumPools::setSlotRows(u32 world, const std::vector<i32> &shapes,
                                                      const std::vector<i32> &bodies) {
    if (world >= worlds_.size()) {
        return Err("world " + std::to_string(world) + " is beyond the tier's " + std::to_string(worlds_.size()));
    }
    return writeSlotRows(*batch_, world, tier().colliders, shapes, bodies);
}

Result<std::vector<BodyResponse>, std::string> ContinuumPools::responses() const {
    return readResponses(*batch_, rigid_, tier().colliders.bodies);
}

Result<std::vector<CoupledTaken>, std::string> ContinuumPools::taken() const {
    if (tier().colliders.bodies == 0) {
        return Ok(std::vector<CoupledTaken>());
    }
    return readTaken(*batch_, trees_, tier().width, "pool_systems.tree");
}

Result<ContinuumStats, std::string> ContinuumPools::stats() const {
    auto values = batch_->read<u32>("stats");
    if (!values || values.unwrap().size() < layout_->stats.fields) {
        return Err(std::string("cannot read the continuum's statistics back"));
    }
    const std::vector<u32> &s = values.unwrap();
    const Layout &l = *layout_;
    return Ok(ContinuumStats{s[l.stats.blocks], s[l.stats.lost], s[l.stats.iterations], s[l.stats.contacts]});
}

Result<Unit, std::string> ContinuumPools::rebind(u32 worlds, const Option<std::array<u32, 3>> &extra) {
    const u32 needed = std::max(worlds, extra ? (*extra)[0] + 1 : 0U);
    std::vector<u32> points(needed, 0);
    std::vector<u32> regions(needed, 0);
    u32 lattice = 0;
    for (const Region &region : regions_) {
        points[region.world] += region.count;
        ++regions[region.world];
        lattice = std::max(lattice, region.cells);
    }
    if (extra) {
        points[(*extra)[0]] += (*extra)[1];
        ++regions[(*extra)[0]];
        lattice = std::max(lattice, (*extra)[2]);
    }
    Option<usize> chosen;
    for (usize k = 0; k < tiers_.size() && !chosen; ++k) {
        const ContinuumTier &t = tiers_[k];
        bool fits = t.worlds >= needed && lattice <= t.lattice && library_.shared.size() <= t.library;
        for (u32 w = 0; w < needed && fits; ++w) {
            fits = points[w] <= t.points && regions[w] <= t.regions &&
                   (w >= library_.worlds.size() || library_.worlds[w].size() <= t.library);
        }
        if (fits) {
            chosen = Option<usize>(k);
        }
    }
    if (!chosen) {
        return Err(utils::format("the continua of {} worlds fit no cooked tier: at most {} points and {} regions per "
                                 "world and {} lattice cells a region",
                                 needed, tiers_.back().points, tiers_.back().regions, tiers_.back().lattice));
    }
    struct Held {
        Region region;
        std::vector<std::vector<f64>> state;
        std::vector<i32> material;
        Option<BedWindow> bed;
        i32 follow{-1};
    };
    std::vector<Held> held;
    for (const Region &region : regions_) {
        Held &h = held.emplace_back();
        h.region = region;
        for (const auto &[name, width] : carried) {
            auto values = batch_->readRealRange(name, region.first * width, static_cast<usize>(region.count) * width);
            if (!values) {
                return Err(std::string("cannot read the continua back to move them"));
            }
            h.state.push_back(std::move(values).unwrap());
        }
        h.material.resize(region.count);
        if (auto read = batch_->readRange("model.material", h.material.data(), h.material.size() * sizeof(i32),
                                          static_cast<usize>(region.first) * sizeof(i32));
            !read) {
            return Err(std::string("cannot read the continua back to move them"));
        }
        const World &state = worlds_[region.world];
        if (state.bed && *state.bed == region.id) {
            auto window = bedWindow(region.world);
            if (!window) {
                return Err(std::move(window).unwrap_err());
            }
            h.bed = Option<BedWindow>(window.unwrap());
            h.follow = state.follow;
        }
    }
    regions_.clear();
    if (auto loaded = load(*chosen); !loaded) {
        return loaded;
    }
    if (auto written = writeLibraryTables(*batch_, library_, tier().worlds, tier().library, true); !written) {
        return written;
    }
    if (auto written = writeRigidRows(*batch_, rigid_); !written) {
        return written;
    }
    if (auto written = setTrees(trees_, tree_links_); !written) {
        return written;
    }
    for (Held &h : held) {
        auto placed = place(h.region.id, h.region.world, h.region.spawn);
        if (!placed || !placed.unwrap()) {
            return Err(std::string("a continuum does not fit the tier it moves to"));
        }
        const Region &moved = *std::find_if(regions_.begin(), regions_.end(),
                                            [&](const Region &region) { return region.id == h.region.id; });
        for (usize k = 0; k < carried.size(); ++k) {
            if (auto written = batch_->writeRealRange(carried[k].first, moved.first * carried[k].second, h.state[k]);
                !written) {
                return written;
            }
        }
        // The material row is the region's slot in the new tier; a bed's empty rows stay empty.
        const i32 row = static_cast<i32>((moved.world * tier().regions) + moved.slot);
        for (i32 &material : h.material) {
            material = material >= 0 ? row : -1;
        }
        if (auto written = batch_->writeRange("model.material", h.material.data(), h.material.size() * sizeof(i32),
                                              static_cast<usize>(moved.first) * sizeof(i32));
            !written) {
            return written;
        }
        if (h.bed) {
            World &state = worlds_[moved.world];
            state.offset = h.bed->offset;
            state.shift = h.bed->shift;
            state.follow = h.follow;
            if (auto written = writeBed(moved.world, &moved); !written) {
                return written;
            }
        }
    }
    if (interval_ > 0.0) {
        return open(interval_);
    }
    return Ok(unit);
}

Result<Unit, std::string> ContinuumPools::validate() const {
    const ContinuumTier &t = tier();
    auto material = batch_->read<i32>("model.material");
    if (!material) {
        return Err(std::string("cannot read the point rows back"));
    }
    std::vector<i32> expected(static_cast<usize>(t.worlds) * t.points, -1);
    std::vector<i32> held = std::move(material).unwrap();
    const Layout &l = *layout_;
    auto beds = batch_->read<i32>("beds.ints");
    if (!beds || beds.unwrap().size() != static_cast<usize>(t.worlds) * l.bed.ints) {
        return Err(std::string("cannot read the bed rows back"));
    }
    for (u32 w = 0; w < worlds_.size(); ++w) {
        const World &state = worlds_[w];
        const i32 *bed = beds.unwrap().data() + (static_cast<usize>(w) * l.bed.ints);
        const auto region = state.bed ? std::find_if(regions_.begin(), regions_.end(),
                                                     [&](const Region &found) { return found.id == *state.bed; })
                                      : regions_.end();
        if (state.bed && region == regions_.end()) {
            return Err(utils::format("world {}'s bed is not one of its regions", w));
        }
        const bool matches = region == regions_.end()
                                 ? bed[l.bed.count] == 0
                                 : bed[l.bed.first] == static_cast<i32>(region->first) &&
                                       bed[l.bed.count] == static_cast<i32>(region->count) &&
                                       bed[l.bed.material] == static_cast<i32>((w * t.regions) + region->slot) &&
                                       bed[l.bed.offset] == state.offset[0] && bed[l.bed.offset + 1] == state.offset[1];
        if (!matches) {
            return Err(utils::format("world {}'s bed row is not its bed's", w));
        }
        if (region != regions_.end()) {
            const auto first = held.begin() + region->first;
            std::replace(first, first + region->count, -1, bed[l.bed.material]);
        }
        std::vector<std::pair<u32, u32>> spans = state.rows.free();
        for (u32 slot = 0; slot < state.slots.size(); ++slot) {
            if (!state.slots[slot]) {
                continue;
            }
            const auto found = std::find_if(regions_.begin(), regions_.end(),
                                            [&](const Region &region) { return region.id == *state.slots[slot]; });
            if (found == regions_.end() || found->world != w || found->slot != slot) {
                return Err(utils::format("world {}'s region {} names a region that is not there", w, slot));
            }
            spans.emplace_back(found->first - (w * t.points), found->count);
            std::fill_n(expected.begin() + found->first, found->count, static_cast<i32>((w * t.regions) + slot));
        }
        std::sort(spans.begin(), spans.end());
        u32 next = 0;
        for (const auto &[first, count] : spans) {
            if (first != next) {
                return Err(utils::format("world {}'s point rows overlap or leave a gap at {}", w, next));
            }
            next = first + count;
        }
        if (next != t.points) {
            return Err(utils::format("world {}'s point rows cover {} of its {}", w, next, t.points));
        }
    }
    if (held != expected) {
        return Err(std::string("a point row's material is not its region's"));
    }
    return Ok(unit);
}

} // namespace vernon::physics
