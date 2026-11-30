#ifndef VERNON_PHYSICS_DEFORMABLE_POOLS_H
#define VERNON_PHYSICS_DEFORMABLE_POOLS_H

#include "asset/asset_handle.h"
#include "physics/batch_physics.h"
#include "physics/deformable_colliders.h"
#include "physics/deformable_derivation.h"
#include "physics/physics_assets.h"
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

/// The deformables' ground, the points x with `normal . x <= offset` solid; `normal` is unit.
struct DeformableGround {
    Eigen::Vector3d normal{Eigen::Vector3d::UnitZ()};
    f64 offset{};

    bool operator==(const DeformableGround &other) const { return normal == other.normal && offset == other.offset; }
};

/// Vertices of a deformable held by springs of `stiffness` (N/m), 0 for hard (deformable_pool.py `Hold`): to collider
/// slot `slot` of their world, which carries them when hard, or to the world for none, which pins them. A soft hold
/// is to a slot.
struct DeformableHold {
    std::vector<u32> vertices;
    Option<u32> slot;
    f64 stiffness{};
};

/// A deformable to spawn (deformable_pool.py `DeformableSpawn`): the derived deformable's rest points placed by the
/// (w, x, y, z) `orientation`, turned as deformable_contact.py `pose_row` turns it, and `position`; of `material`'s
/// density and elastic, shell and rod sections, a missing one zero; with its holds and its particles' `drag` (1/s). A
/// `mass` (kg) replaces the density's total. With `self_contact` its surface collides with itself and with its world's
/// other self-colliding deformables when the derivation has self-contact tables.
struct DeformableSpawn {
    asset::AssetHandle<DerivedDeformableAsset> derived;
    PhysicsMaterialAsset material;
    std::array<f64, 4> orientation{1.0, 0.0, 0.0, 0.0};
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    f64 drag{};
    Option<f64> mass;
    std::vector<DeformableHold> holds;
    bool self_contact{false};
};

/// A cooked capacity tier of the pooled deformables (frontend/python/engine/physics/deformable_tiers.py): its world
/// file and per world the rows of each pool, the deformables, the colors and the surface trees' height it holds, and
/// its collider capacity, with the most dofs a responding system takes (`width`).
struct DeformableTier {
    std::filesystem::path world_file;
    u32 worlds{};
    u32 particles{};
    u32 rows{};
    u32 faces{};
    u32 edges{};
    u32 entries{};
    u32 neighbors{};
    u32 nodes{};
    u32 attachments{};
    u32 blocks{};
    u32 colors{};
    u32 heights{};
    ColliderCapacity colliders;
    /// The collider library's entries per world, and as many shared by every world.
    u32 library{};
    u32 width{};

    bool selfContact() const { return neighbors > 0; }
};

/// What a deformable takes of each pool (deformable_pool.py `derivation_counts`), with its self-contact.
struct DeformableCounts {
    u32 particles{};
    u32 rows{};
    u32 faces{};
    u32 edges{};
    u32 entries{};
    u32 neighbors{};
    u32 nodes{};
    u32 attachments{};
    u32 colors{};
    u32 heights{};
    bool self_contact{false};
};

/// The pooled deformables of every world (world.md 5) on one cooked tier, as deformable_pool.py `DeformablePool` holds
/// them on its host: the tier's Programs over one set of storages (`BatchPhysics`), a world's rows taken first fit from
/// its slab of each pool, and its gravity. A spawn stages the deformable's derived arrays and its material's sections,
/// which the spawn Program turns into pool rows. A spawn that no longer fits moves every deformable to the smallest
/// tier that holds them all, with their positions and velocities; it keeps their ids but may change their blocks.
///
/// The coupling with the rigid world runs on the device (deformable_coupling.py) over the rigid step's own storages
/// (`bindRigid`): the host gives the collider library (`setLibrary`), the dofs each body's response moves
/// (`setResponseDofs`), each world's pinned shapes (`setPins`) and the bodies each deformable is held to
/// (`setHolders`). `open` selects each world's colliders, responding bodies and ground and poses them where their
/// bodies are; `step` moves them to where their bodies are then, builds each world's systems (per tree its links'
/// frames, per free body with mass its own, and one holding the rest), steps the deformables with the systems as
/// unknowns of the sweeps and responds in the rigid step's state: a free body takes its pose and velocity, an
/// articulation what its system took.
///
/// A step runs the fewest substeps none of which is longer than the tier's longest substep, which its cooked stiffness
/// and iterations hold stable. While a system with dofs responds within the step, none is longer than
/// `longest_coupled_substep` either: its response lags a substep (vbd.py `respond_colliders`), which gains energy from
/// a stiff deformable at longer substeps.
class DeformablePools {
public:
    using Id = u64;

    /// The longest substep at which the hammock's and the jelly cube's responding bodies stay stable; at 1 ms they
    /// gain energy until the step diverges.
    static constexpr f64 longest_coupled_substep = 5e-4;

    DeformablePools(const DeformablePools &) = delete;
    DeformablePools &operator=(const DeformablePools &) = delete;
    ~DeformablePools();

    /// The tiers cooked under `directory`, smallest first: `tier<k>_f64.world.json` for the host, `_f32` for a GPU.
    static Result<std::vector<DeformableTier>, std::string> tiers(const std::filesystem::path &directory,
                                                                  backend::DeviceRole role);
    /// Empty pools of `worlds` worlds on the smallest of `tiers` that holds them, on `role`'s device. With `recording`
    /// they record every input they take (`recording`).
    static Result<std::unique_ptr<DeformablePools>, std::string> create(std::vector<DeformableTier> tiers, u32 worlds,
                                                                        backend::DeviceRole role, bool recording);
    /// Moves to the smallest tier holding `worlds` worlds and the deformables, when this one holds fewer worlds.
    Result<Unit, std::string> reserve(u32 worlds);
    /// The worlds the tier holds.
    u32 worlds() const { return tier().worlds; }

    const DeformableTier &tier() const { return tiers_[tier_]; }
    usize tierIndex() const { return tier_; }
    /// How far from a collider a particle meets it at the start of a substep.
    f64 query() const;
    /// Whether the colliders' bodies take the particles' reactions.
    bool reacting() const;
    /// What `derived` takes of each pool: its surface tree when it has the tables, and their neighbor lists too when
    /// `self_contact` asks for self-contact.
    static DeformableCounts counts(const DeformableDerivation &derived, bool self_contact);

    /// World `world`'s gravity and its ground, none for none. An `open` whose library holds a plane sets the ground.
    Result<Unit, std::string> setWorld(u32 world, const Eigen::Vector3d &gravity,
                                       const Option<DeformableGround> &ground);
    /// Replaces the collider library, within the tier's library and collider capacity.
    Result<Unit, std::string> setLibrary(ColliderLibrary library);
    /// Binds the rigid step the coupling reads and writes, whose Programs run on `role`'s device, none for none; a
    /// library entry's shape row and a holder's body row are rows of its storages.
    void bindRigid(BatchPhysics *rigid, backend::DeviceRole role) { rigid_.bind(rigid, role == role_); }
    /// Per body row the dofs of the system its response moves: 6 for a free body with mass, its articulation's for a
    /// link, 0 for a body that does not respond.
    void setResponseDofs(std::vector<u32> dofs) { response_dofs_ = std::move(dofs); }
    /// Per collider slot of world `world` from the first, the shape row of the library entry it holds wherever it is,
    /// -1 for none. A hold names a pinned slot.
    Result<Unit, std::string> setPins(u32 world, const std::vector<i32> &shapes);
    /// The body rows deformable `id` is held to, whose colliders it does not meet.
    Result<Unit, std::string> setHolders(Id id, const std::vector<i32> &bodies);
    /// Opens a coupling interval of `interval` (deformable_coupling.py `OpenColliders`).
    Result<Unit, std::string> open(f64 interval);

    /// Spawns `spawn` in world `world`, at rest. Its holds' slots are pinned and posed by an `open` before, so their
    /// carried vertices and soft attachments keep their places in them.
    Result<Id, std::string> spawn(u32 world, DeformableSpawn spawn);
    /// Takes deformable `id` out; its rows go back to its world's free lists.
    Result<Unit, std::string> despawn(Id id);
    /// Deformable `id`'s world and its block among the world's, its bit in a slot's ignores.
    Option<std::pair<u32, u32>> block(Id id) const;

    /// Records where the surfaces stand and where gravity carries them over the step of `time_step` that closes the
    /// open interval, for continua that meet them over it before the step (deformable_coupling.py `OpenSurfaces`),
    /// and clears the particles' pushes, which their response writes.
    Result<Unit, std::string> openSurfaces(f64 time_step);
    /// Closes the open coupling interval after `time_step` and steps every world over it.
    Result<Unit, std::string> step(f64 time_step);
    /// The pools' storages, through which continua meet their surfaces (`ContinuumPools::bindDeformables`); a rebind
    /// replaces them.
    BatchPhysics &storages() { return *batch_; }

    Result<std::vector<Eigen::Vector3d>, std::string> positions(Id id) const;
    Result<std::vector<Eigen::Vector3d>, std::string> velocities(Id id) const;
    /// Per slot of world `world` its impulse from the particles over the last step: the torque about its origin where
    /// each substep ended, then the force.
    Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> reactions(u32 world) const;
    /// Per slot of world `world` the shape row the last `open` gave it, -1 for none.
    Result<std::vector<i32>, std::string> slotShapes(u32 world) const;
    /// Per responding body of world `world` the body row the last `open` gave it, -1 for none.
    Result<std::vector<i32>, std::string> bodyRows(u32 world) const;
    /// Renames world `world`'s slots' shape rows and its responding bodies' body rows after the rigid rows were packed
    /// anew within the interval; a slot whose shape went holds nothing.
    Result<Unit, std::string> setSlotRows(u32 world, const std::vector<i32> &shapes, const std::vector<i32> &bodies);
    /// Per world its deformables' extent where the last `open` or `step` left them, none for a world without them.
    Result<std::vector<Option<CoupledExtent>>, std::string> extents() const;

    /// Every world's blocks hold disjoint rows within their slabs that, with the free lists, cover each slab; each
    /// world's block indices name its blocks; each block's particles are held and every other particle empty; and the
    /// color lists list exactly the held particles, each color's ascending.
    Result<Unit, std::string> validate() const;

    /// With `recording`, every input the pools took since they were created, in order.
    const nlohmann::json &recording() const { return recording_; }

private:
    struct Layout;
    struct Block;
    struct World;

    DeformablePools() = default;

    Result<Unit, std::string> load(usize tier);
    Result<Unit, std::string> writeWorldRow(u32 world);
    Result<Unit, std::string> writeLibrary();
    Result<Unit, std::string> writePins(u32 world);
    Result<Unit, std::string> writeHolders();
    Result<Unit, std::string> runOpen();
    /// Whether a responding body's response moves a system of the tier's width at most, so that it responds within
    /// the next step.
    Result<bool, std::string> respondsWithin() const;
    /// The substeps a step of `time_step` takes, with their length written into the settings row.
    Result<u32, std::string> chooseSubsteps(f64 time_step);
    /// Spawns `spawn` as `id` in `world`, or none when it does not fit the tier; an error for a malformed spawn.
    Result<Option<Unit>, std::string> place(Id id, u32 world, const DeformableSpawn &spawn);
    /// Moves every deformable to the smallest tier holding `worlds` worlds and them all, with `extra` taking a spawn's
    /// counts in its world.
    Result<Unit, std::string> rebind(u32 worlds, const Option<std::pair<u32, DeformableCounts>> &extra);
    Result<std::vector<Eigen::Vector3d>, std::string> points(const std::string &storage, Id id) const;
    Result<Unit, std::string> writePoints(const std::string &storage, Id id,
                                          const std::vector<Eigen::Vector3d> &points);
    void record(nlohmann::json event);

    std::vector<DeformableTier> tiers_;
    usize tier_{};
    backend::DeviceRole role_{backend::DeviceRole::Host};
    std::unique_ptr<Layout> layout_;
    std::unique_ptr<BatchPhysics> batch_;
    std::vector<World> worlds_;
    std::vector<Block> blocks_;
    Id next_{};
    /// What the coupling last took, which a rebind writes again: the library and the open interval (0 before the
    /// first `open`).
    ColliderLibrary library_;
    f64 interval_{};
    StorageSource rigid_{rigid_views};
    std::vector<u32> response_dofs_;
    /// The settings row as the storage holds it, and the substep it was written for.
    std::vector<f64> settings_;
    f64 substep_{};
    /// Whether the surfaces opened over the coming step, and whether the particles may hold pushes a continuum wrote.
    bool surfaces_open_{false};
    bool pushes_{false};
    bool recording_on_{false};
    nlohmann::json recording_ = nlohmann::json::array();
};

} // namespace vernon::physics

#endif
