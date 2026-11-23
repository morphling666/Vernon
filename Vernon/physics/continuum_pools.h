#ifndef VERNON_PHYSICS_CONTINUUM_POOLS_H
#define VERNON_PHYSICS_CONTINUUM_POOLS_H

#include "physics/batch_physics.h"
#include "physics/physics_assets.h"
#include "physics/physics_components.h"
#include "physics/pool_tables.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>
#include <nlohmann/json.hpp>

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace vernon::physics {

/// A cooked capacity tier of the pooled continua (frontend/python/engine/physics/continuum_tiers.py): its world file
/// and per world its material points, grid blocks, regions and a spawn's lattice cells, and its collider capacity: the
/// slots, the responding bodies, an articulation's dofs and the library's entries, vertices and triangles per world.
struct ContinuumTier {
    std::filesystem::path world_file;
    u32 worlds{};
    u32 points{};
    u32 blocks{};
    u32 regions{};
    u32 lattice{};
    /// A system's dofs, its articulations' most and at least a free body's.
    u32 width{};
    ColliderCapacity colliders;
    u32 dofs{};
    u32 library{};
};

/// A region to fill with material points (continuum_pool.py `ContinuumRegion`): `region` posed by the (w, x, y, z)
/// `orientation` and `position`, of `material`'s density, elastic and granular sections, its points moving at
/// `velocity`. One that `follows` is its world's robot-local bed (continuum_pool.py `FollowBeds`): an upright box,
/// at most one per world, whose window follows a body (`ContinuumPools::follow`) between walls through its outer
/// points.
struct ContinuumSpawn {
    ContinuumRegion region{geometry::Box3f(Eigen::Vector3f::Ones())};
    PhysicsMaterialAsset material;
    std::array<f64, 4> orientation{1.0, 0.0, 0.0, 0.0};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    Eigen::Vector3d velocity{Eigen::Vector3d::Zero()};
    bool follows{false};
};

/// A robot-local bed's window: its offset from where it spawned and its last shift, in lattice cells along its axes,
/// and the cells its last shift found no free row for; `displacement` is its offset in the world.
struct BedWindow {
    std::array<i32, 2> offset{};
    std::array<i32, 2> shift{};
    u32 short_cells{};
    Eigen::Vector3d displacement{Eigen::Vector3d::Zero()};
};

/// A region's lattice (continuum_pool.py `region_lattice`): its cells along each axis and their pitch, a capsule's
/// half-length in half-pitches, a round region's squared radius in half-pitches in the device's precision, and the
/// cells inside, which its points fill.
struct RegionLattice {
    std::array<u32, 3> cells{};
    std::array<f64, 3> pitch{};
    i32 axial{};
    f64 threshold{};
    u32 inside{};
};

/// The lattice of pitch `step` filling `region` as the spawn kernels sample it, its threshold rounded to `real`.
Result<RegionLattice, std::string> regionLattice(const ContinuumRegion &region, f64 step, VernonDataType real);

/// The step's statistics after the last step (continuum.py `STAT_*`): the grid blocks it activated, the points out of
/// the grid's key range, its most Newton iterations and its contact points.
struct ContinuumStats {
    u32 blocks{};
    u32 lost{};
    u32 iterations{};
    u32 contacts{};
};

/// The pooled granular continua of every world (world.md 6) on one cooked tier, as continuum_pool.py `ContinuumPool`
/// holds them on its host: the tier's Programs over one set of storages (`BatchPhysics`), a world's points taken first
/// fit from its slab and its regions from its material rows. A spawn stages the region and its material row, which
/// the spawn Program samples into points on the device. A spawn that no longer fits moves every region to the smallest
/// tier that holds them all, with their points' state; it keeps their ids.
///
/// The coupling with the rigid world runs on the device: the host gives the collider library (`setLibrary`), the
/// rigid rows (`setRigid`) laid out by trees (a link's `link` its tree row and its link there, `link_poses` per tree
/// row per link) and the trees' tables (`setTrees`). `open` selects each world's colliders, responding bodies and
/// ground; `step` closes the interval, builds each world's systems (per tree its links' frames, per free body with
/// mass its own, and one holding the rest), steps and responds: a free body takes its pose and velocity
/// (`responses`), an articulation what its system took (`taken`).
class ContinuumPools {
public:
    using Id = u64;

    ContinuumPools(const ContinuumPools &) = delete;
    ContinuumPools &operator=(const ContinuumPools &) = delete;
    ~ContinuumPools();

    /// The tiers cooked under `directory`, smallest first: `tier<k>_f64.world.json` for the host, `_f32` for a GPU.
    static Result<std::vector<ContinuumTier>, std::string> tiers(const std::filesystem::path &directory,
                                                                 program::DeviceRole role);
    /// Empty pools of `worlds` worlds on the smallest of `tiers` that holds them, on `role`'s device.
    static Result<std::unique_ptr<ContinuumPools>, std::string> create(std::vector<ContinuumTier> tiers, u32 worlds,
                                                                       program::DeviceRole role);
    /// Moves to the smallest tier holding `worlds` worlds and the regions, when this one holds fewer worlds.
    Result<Unit, std::string> reserve(u32 worlds);
    u32 worlds() const { return tier().worlds; }
    const ContinuumTier &tier() const { return tiers_[tier_]; }
    usize tierIndex() const { return tier_; }
    /// The grid's spacing, at which a point meets a collider within its contact margin, and its points per spacing.
    f64 spacing() const { return spacing_; }
    u32 perAxis() const { return per_axis_; }
    /// A point's material kind (continuum.py `SAND`), every point's.
    i32 kind() const;

    /// The grid's spacing and its points per spacing along each axis, which every spawn after takes.
    Result<Unit, std::string> setGrid(f64 spacing, u32 per_axis);
    /// World `world`'s gravity. An `open` whose library holds a plane sets its ground and the ground's friction.
    Result<Unit, std::string> setWorld(u32 world, const Eigen::Vector3d &gravity);
    /// Replaces the collider library, within the tier's library and collider capacity.
    Result<Unit, std::string> setLibrary(ColliderLibrary library);
    /// Replaces the rigid rows the coupling reads; a library entry's shape row is a row of them.
    Result<Unit, std::string> setRigid(CoupledRigidRows rows);
    /// Replaces the trees' tables, each at its tree row, with `links` links each at most.
    Result<Unit, std::string> setTrees(std::vector<CoupledTree> trees, u32 links);
    /// Opens a coupling interval of `interval`.
    Result<Unit, std::string> open(f64 interval);

    /// Fills `spawn`'s region of world `world` with points at rest relative to its velocity.
    Result<Id, std::string> spawn(u32 world, ContinuumSpawn spawn);
    /// Empties region `id`; its rows and its material row go back to its world.
    Result<Unit, std::string> despawn(Id id);
    /// Region `id`'s world, none for one that is not spawned.
    Option<u32> worldOf(Id id) const;
    /// World `world`'s bed follows body row `body` of the rigid rows, -1 for none: each `open` shifts its window a
    /// lattice cell along each of its axes where the body's origin (a link's as `link_poses` holds it) lies more
    /// than a cell from its center, decided on the host from the rows `setRigid` took; only an `open` in which some
    /// window shifts runs the `follow` Program.
    Result<Unit, std::string> follow(u32 world, i32 body);
    /// World `world`'s bed's window; its shortfall is read back from the device.
    Result<BedWindow, std::string> bedWindow(u32 world) const;

    /// Closes the open coupling interval after `time_step` and steps every world over it.
    Result<Unit, std::string> step(f64 time_step);

    /// Region `id`'s points' positions and velocities; a bed's empty rows hold none.
    Result<std::vector<Eigen::Vector3d>, std::string> positions(Id id) const;
    Result<std::vector<Eigen::Vector3d>, std::string> velocities(Id id) const;
    /// Per slot of world `world` its impulse from the points over the last step: the torque about its origin where the
    /// step ended, then the force.
    Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> reactions(u32 world) const;
    /// Per slot of world `world` the shape row the last `open` gave it, -1 for none.
    Result<std::vector<i32>, std::string> slotShapes(u32 world) const;
    /// Per responding body of world `world` the body row the last `open` gave it, -1 for none.
    Result<std::vector<i32>, std::string> bodyRows(u32 world) const;
    /// Renames world `world`'s slots' shape rows and its responding bodies' body rows after the rigid rows were packed
    /// anew within the interval; a slot whose shape went holds nothing.
    Result<Unit, std::string> setSlotRows(u32 world, const std::vector<i32> &shapes, const std::vector<i32> &bodies);
    /// Every free body's response to the last step.
    Result<std::vector<BodyResponse>, std::string> responses() const;
    /// What each articulation's system took over the last step.
    Result<std::vector<CoupledTaken>, std::string> taken() const;
    Result<ContinuumStats, std::string> stats() const;

    /// Each world's regions hold disjoint rows of its slab that, with its free rows, cover it; each region's rows name
    /// its material row, a bed's its material row or none, and every other row none; each world's bed row is its
    /// bed's at the host's window.
    Result<Unit, std::string> validate() const;

private:
    struct Layout;
    struct Region;
    struct World;

    ContinuumPools() = default;

    Result<Unit, std::string> load(usize tier);
    Result<Unit, std::string> writeSettings(f64 step);
    /// Spawns `spawn` as `id` in `world`, or none when it does not fit the tier; an error for a malformed spawn.
    Result<Option<Unit>, std::string> place(Id id, u32 world, const ContinuumSpawn &spawn);
    /// Moves every region to the smallest tier holding `worlds` worlds and them all, with `extra` taking a spawn's
    /// points and lattice cells in its world.
    Result<Unit, std::string> rebind(u32 worlds, const Option<std::array<u32, 3>> &extra);
    Result<std::vector<Eigen::Vector3d>, std::string> points(const std::string &storage, Id id) const;
    /// World `world`'s bed row: `region`'s rows, lattice and material and the world's window; an empty row for none.
    Result<Unit, std::string> writeBed(u32 world, const Region *region);
    /// World `world`'s bed's axis (cos, sin), its window's center in the plane and its box's half extents along its
    /// axes, as continuum_pool.py `bed_window` computes them on the device.
    std::array<f64, 6> bedFrame(u32 world) const;

    std::vector<ContinuumTier> tiers_;
    usize tier_{};
    program::DeviceRole role_{program::DeviceRole::Host};
    std::unique_ptr<Layout> layout_;
    std::unique_ptr<BatchPhysics> batch_;
    std::vector<World> worlds_;
    std::vector<Region> regions_;
    Id next_{};
    f64 spacing_{};
    u32 per_axis_{2};
    /// What the coupling last took, which a rebind writes again: per world its gravity, the library, the rigid rows,
    /// the trees and the open interval (0 before the first `open`).
    std::vector<Eigen::Vector3d> gravity_;
    ColliderLibrary library_;
    CoupledRigidRows rigid_;
    std::vector<CoupledTree> trees_;
    u32 tree_links_{1};
    f64 interval_{};
    /// The settings row as the storage holds it, and the step it was written for, 0 for none since a spawn; the
    /// contact margin as a share of the spacing.
    std::vector<f64> settings_;
    f64 step_{};
    f64 margin_share_{};
};

} // namespace vernon::physics

#endif
