#ifndef VERNON_PHYSICS_PHYSICS_SYSTEM_H
#define VERNON_PHYSICS_PHYSICS_SYSTEM_H

#include "physics/articulation.h"
#include "physics/batch_physics.h"
#include "physics/continuum_pools.h"
#include "physics/deformable_pools.h"
#include "physics/physics_components.h"
#include "physics/tree_rows.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <array>
#include <filesystem>
#include <map>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::physics {

/// Where each part of the world steps, which depends on the machine rather than the scene (`PhysicsSettings`): on a
/// device role (program::DeviceRole), the host in f64 or the graphics or compute device in f32, with the step Programs
/// cooked for that device, which the asset service holds.
struct PhysicsOptions {
    program::DeviceRole device{program::DeviceRole::Host};
    /// The step tiers (assets/builtin/physics/world_tiers.json); empty for the engine's cooked copy. A tier's Program
    /// is `physics/world/tier<bodies>` unless its `program` names another, then `_f64` or `_f32` by the device.
    std::filesystem::path tier_file;
    /// The directory of the cooked deformable tiers (`DeformablePools::tiers`), whose Programs the asset service
    /// holds; empty for the engine's cooked ones.
    std::filesystem::path deformable_tiers;
    /// Where the deformables step, apart from the rigid world: a GPU step costs a few milliseconds per call whatever
    /// its size, which a millisecond rigid step on the CPU does not.
    program::DeviceRole deformable_device{program::DeviceRole::Host};
    /// Whether the deformable pools record every input they take (`DeformablePools::recording`).
    bool record_deformables{false};
    /// The directory of the cooked continuum tiers (`ContinuumPools::tiers`), empty for the engine's cooked ones, and
    /// where the continua step.
    std::filesystem::path continuum_tiers;
    program::DeviceRole continuum_device{program::DeviceRole::Host};
};

/// The SAP solves' Newton iterations and tolerances and their line searches' (bodies.py `SolverOptions`), per real
/// type in the tier file.
struct SolverSettings {
    f64 newton_iterations{};
    f64 relative_tolerance{};
    f64 absolute_tolerance{};
    f64 search_iterations{};
    f64 search_tolerance{};
};

/// A cooked step tier's capacities and articulation rows (world_step.py `Tier`).
struct WorldTier {
    std::string program_id;
    u32 bodies{};
    u32 shapes{};
    u32 pairs{};
    /// the pairs with an SDF shape its contact buffer holds
    u32 sdf_pairs{};
    u32 worlds{};
    TreeLayout articulations;
};

/// The step tiers of a tier file, smallest first, with what every tier shares.
struct WorldTiers {
    std::vector<WorldTier> tiers;
    u32 substeps{};
    /// The rows of the contact cones the tiers step (kernels.py `CONE_SIZE`).
    u32 cone{};
    SolverSettings solver;

    /// Reads `path` for the device role `device`: f64 tiers and solver settings for the host, else f32.
    static Result<WorldTiers, std::string> load(const std::filesystem::path &path, program::DeviceRole device);
};

/// The storages `tier`'s step `executable` reads, in reals `real`, each at the extents the tier's capacities give them
/// and holding what the step takes for no rows. The step's kernels index up to the capacities it was cooked with, so a
/// storage of any other extent is out of their bounds.
Result<std::vector<BatchStorageSpec>, std::string> tierStorages(const program::ProgramExecutable &executable,
                                                                const WorldTier &tier, VernonDataType real);

/// The rows the physics System gives the worlds' bodies and shapes and the tables its step reads, kept on the host as
/// the step lays them out (frontend/python/engine/physics/islands.py `ContactStep`). A body row is the body's pose,
/// velocity, inertia and wrench as a free joint's (bodies.py); a shape row is static or names its body's row. Static
/// shapes come first in a fixed order, so the static trees' leaves, which name their rows, stay valid until a static
/// shape changes.
class WorldRows {
public:
    static constexpr usize q_width = 7;
    static constexpr usize v_width = 6;
    static constexpr usize inertia_width = 10;
    static constexpr usize geometry_width = 10;
    /// A static shape row's world when it belongs to every world.
    static constexpr i32 every_world = -1;

    /// Per body row, its entity.
    std::vector<world::Entity> bodies;
    std::unordered_map<world::Entity, u32> body_rows;
    std::vector<f64> q;
    std::vector<f64> v;
    std::vector<f64> inertia;
    std::vector<f64> wrench;
    std::vector<f64> rest;
    std::vector<i32> asleep;
    std::vector<i32> link;
    std::vector<i32> world;

    /// Per shape row, its collider; the first `static_shapes` rows are static.
    std::vector<world::Entity> shapes;
    u32 static_shapes{};
    /// Per shape row its world: its body's, or for a static row its own or `every_world`.
    std::vector<i32> shape_world;
    std::vector<i32> shape_body;
    std::vector<i32> kind;
    std::vector<i32> material;
    std::vector<f64> geometry;
    std::vector<i32> hull;
    std::vector<i32> sdf;

    /// Per material row its fields, and per hull its points, facets, facet corner counts and facet normals.
    std::vector<f64> materials;
    std::vector<i32> hull_ranges;
    std::vector<f64> hull_points;
    std::vector<i32> hull_facets;
    std::vector<i32> hull_counts;
    std::vector<f64> hull_normals;
    /// The fields of the SDF shapes as sdf.py `pack_sdfs` lays them out: per field its frame (low, cell, band) and
    /// ranges (bricks, then where its coarse grid starts in the samples, its brick index, its points, their count and
    /// its chunks), and the tables those ranges index; a brick index entry is its brick's first sample or -1.
    std::vector<f64> sdf_frames;
    std::vector<i32> sdf_ranges;
    std::vector<f64> sdf_samples;
    std::vector<i32> sdf_index;
    std::vector<f64> sdf_points;
    std::vector<f64> sdf_chunks;

    /// The static trees (broadphase.py `StaticTree`) over the static shapes and the surface triangles, which are
    /// shape rows of kind triangle with their active edge bits and their mesh's shape row. The trees lie one after
    /// another in the node table: one over the statics of every world, and one per world with statics of its own over
    /// those and its own. `tree_roots` holds per world its tree's nodes [start, end), the shared tree's for a world
    /// beyond `worlds` or without statics of its own. A table without nodes keeps one unused node, since a storage has
    /// at least one row.
    std::vector<f64> tree_bounds = std::vector<f64>(6, 0.0);
    std::vector<i32> tree_links = std::vector<i32>(2, 0);
    std::vector<i32> tree_roots = std::vector<i32>(2, 0);
    std::array<i32, 2> shared_root{};
    std::vector<f64> triangles;
    std::vector<i32> triangle_edges;
    std::vector<i32> triangle_owners;

    u32 bodyCount() const { return static_cast<u32>(bodies.size()); }
    u32 shapeCount() const { return static_cast<u32>(shapes.size()); }
    u32 triangleCount() const { return static_cast<u32>(triangle_owners.size()); }
    /// One more than the highest world a body or a static shape row names, at least 1.
    u32 worldCount() const;
    /// Whether shape row `row` is in world `w`.
    bool inWorld(u32 row, i32 w) const {
        return shape_world[row] == w || (row < static_shapes && shape_world[row] == every_world);
    }

    /// Appends a body row for `entity`, its columns at their defaults.
    u32 addBody(world::Entity entity);
    /// Removes body row `row`, moving the last row into it.
    void removeBody(u32 row);

    /// Every column spans its rows, the row maps agree, every shape row names a body row or is static and a dynamic
    /// one is in its body's world, the static shapes come first, and each world's static tree holds each of the world's
    /// static leaves once with boxes holding their children.
    Result<Unit, std::string> validate() const;
};

/// Appends the static tree over `boxes` (low, high) of the leaves `leaves` to `bounds` and `links`, as broadphase.py
/// `build_static_tree` builds one world's: a depth-first SAH tree, node i's first child i + 1 and `links[2 i]` the node
/// after its subtree, `links[2 i + 1]` its leaf or -1. Returns its nodes [start, end).
std::array<i32, 2> buildStaticTree(const std::vector<f64> &boxes, const std::vector<i32> &leaves,
                                   std::vector<f64> &bounds, std::vector<i32> &links);

/// The physics System: steps the worlds' rigid bodies, particles and articulations with their colliders through the
/// cooked world step at the smallest tier that holds them and their worlds (`PhysicsWorld`), as `PhysicsSettings`
/// says. It allocates the tier's storages itself, by the Program's parameter names, and fills them from the
/// components. The entities and their components are the facts; each step
/// it packs what changed into the step's storages, steps, and writes each body's pose, velocity and `Rest` back,
/// clearing its forces, and each articulation's `q` and `v`, its links' poses and its actuators' forces, clearing its
/// `tau`. An articulation takes a row of the tier's articulation rows, and each of its links a body row as its proxy,
/// which carries the colliders below the link; colliders on the root are static. A body whose pose, velocity or force
/// was set since the last step, or whose `Rest` was removed, wakes, as does every body when a body, an articulation or
/// a collider comes or goes. The `Deformable`s step in one set of pools (`DeformablePools`) after the rigid step that
/// closes each coupling interval (`PhysicsSettings::deformable_step`). The System gives the pools each world's
/// collider library, its shapes near its deformables within the tier's library capacity, and the rigid rows; the
/// pools select on the device (frontend/python/engine/physics/deformable_coupling.py) each world's collider slots:
/// first the colliders their attachments hold to, each its body's collider of the lowest shape row when the
/// deformable came, then the colliders nearest their box within the tier's capacity, and the plane nearest it as
/// their ground. The colliders move from where their bodies were when the interval opened to where they are, and the
/// sweeps take each free body's and each articulation's change of velocity as unknowns (deformable_coupling.py
/// `world_systems`): an articulation's inertia and motion columns come from the rigid step that closes the interval,
/// and it takes the change of velocity and the displacement the sweeps gave it at once. A deformable does not meet the
/// colliders of the bodies it is attached to. A deformable that comes waits for the next interval and spawns at rest,
/// placed by its entity's world pose; one whose component or attachments change spawns again. The `Continuum`s step
/// likewise in their own pools (`ContinuumPools`) over their own interval (`PhysicsSettings::continuum_step`), each
/// region sampled into points on the device on the grid the settings give, their contact solve taking the same
/// systems as unknowns.
class PhysicsSystem
    : public world::System<
          PhysicsSystem,
          world::Reads<const BodyInertia, const Collider, const WorldFromLocal, const Joint, const Deformable,
                       const DeformableAttachments, const Continuum, const PhysicsWorld, const PhysicsSettings>,
          world::Writes<RigidMotion, PointMotion, ParentFromLocal, Rest, Articulation, Actuator, DeformableState,
                        ContinuumState>> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;

    PhysicsSystem(world::World &world, PhysicsOptions options = {}, Option<Duration> fixed_step = none);
    ~PhysicsSystem() override;

    Result<Unit, std::string> run(Context &world, const world::Clock &clock);

    /// The tiers the System may step at, smallest first, and the one it last stepped at.
    const std::vector<WorldTier> &tiers() const { return tiers_.tiers; }
    Option<WorldTier> tier() const;
    const WorldRows &rows() const { return rows_; }
    /// Per tier which articulation holds each of its articulation rows.
    const std::vector<TreeRows> &treeRows() const { return tree_rows_; }
    /// The step's statistics (islands.py `STATS`) from the last step.
    const std::vector<i32> &stats() const { return stats_; }
    /// The deformables' pools, none before a deformable came.
    const DeformablePools *deformablePools() const { return pools_.get(); }
    /// The continua's pools, none before a continuum came.
    const ContinuumPools *continuumPools() const { return continuum_pools_.get(); }

    /// What the worlds' rows hold, for a tier cooked to fit them (specs/physics/world.md 8): the body and shape rows,
    /// how many shape rows are static and how many have an SDF, the most dynamic shapes one world holds, the worlds,
    /// and per articulation, ordered by root, its root and the lanes its row needs.
    struct Measure {
        u32 bodies{};
        u32 shapes{};
        u32 static_shapes{};
        u32 sdf_shapes{};
        u32 world_shapes{};
        u32 worlds{};
        /// The rows of the largest contact cone the materials make: three, one more for torsional friction and two
        /// more for rolling friction (bodies.py `Scene.cone_size`).
        u32 cone{};
        std::vector<std::pair<world::Entity, u32>> articulations;
    };
    /// Packs the worlds' entities as a step would and measures their rows.
    Result<Measure, std::string> measure(Context &world);
    /// Steps at the tiers of `tier_file` from now on; not while held.
    Result<Unit, std::string> useTiers(const std::filesystem::path &tier_file);

    /// Holds the worlds on the device, as training steps them: packs every entity into the smallest tier that holds
    /// them and uploads it, after which the tier's storages are the worlds' state. While held, `advance` steps them
    /// without packing components or storing into them, callers read and write the storages by name (`heldBatch`),
    /// and `run` refuses. A held batch steps bodies and articulations; deformables and continua are not held yet.
    Result<Unit, std::string> hold(Context &world, f64 time_step);
    /// Queues one step of the held worlds at the step `hold` was given, without waiting for it; one step stays in
    /// flight
    /// (`BatchPhysics::submit`). Finding more candidate pairs than the tier holds is an error, reported by the step
    /// that reads the counts, every `held_check_steps` steps, or by `release`: reading them waits for the device.
    Result<Unit, std::string> advance();
    static constexpr u32 held_check_steps = 64;
    /// Reads the held state back, stores it into the components and ends holding. What a caller wrote into a storage
    /// that the components also give (gains, masses) lasts until the next step packs them anew.
    Result<Unit, std::string> release(Context &world);
    bool held() const { return held_.has_value(); }
    /// The held tier's storages, none when not held.
    BatchPhysics *heldBatch();
    /// The articulation row of the articulation rooted at `root` in the held tier.
    Option<u32> heldRow(world::Entity root) const;
    /// The body row of `entity`, a body or a link, in the held tier (`state.*` and `model.*`).
    Option<u32> heldBody(world::Entity entity) const;
    /// How the articulation rooted at `root` lays out its row, as last packed; none for another entity.
    const TreeRow *treeRow(world::Entity root) const {
        const auto found = trees_.find(root);
        return found == trees_.end() ? nullptr : &found->second.row;
    }

private:
    struct Written;
    struct StaticKey;
    struct Loaded;
    struct Cursors;
    struct Spawned;
    struct Filled;

    /// An articulation's row, and its state as the row lays it out: the device's after the last step, or packed from
    /// the component when it was set since.
    struct Tree {
        TreeRow row;
        std::vector<f64> q;
        std::vector<f64> v;
        std::vector<f64> force;
        /// Per dof the joint force its actuator applied over the last step.
        std::vector<f64> applied;
        /// What the System last wrote to the component, and the root's pose then.
        bool known{false};
        Eigen::VectorXd written_q;
        Eigen::VectorXd written_v;
        kinematics::JointPose base;
        u32 world{};
    };

    /// A body row's pose where the rigid step starts or ends: rotation (w, x, y, z), then origin.
    using BodyPose = std::array<f64, 7>;
    struct CoupledWorld;
    struct Library;

    /// Packs every body when `full`, else the articulations and the free bodies `changed`, whose components changed.
    Result<Unit, std::string> packBodies(Context &world, bool full, const std::vector<world::Entity> &changed,
                                         bool &structural);
    Result<Unit, std::string> packBody(Context &world, world::Entity entity, std::vector<u8> &seen);
    Result<Unit, std::string> packTree(Context &world, world::Entity root, std::vector<u8> &seen, bool &structural);
    Result<Unit, std::string> packShapes(Context &world, bool &structural);
    /// Per articulation its root and the class width it needs, ordered by root.
    std::vector<std::pair<world::Entity, u32>> treeWidths() const;
    /// The row of `material` for shapes of world `world` (`WorldRows::every_world` for a shared static shape). Shapes
    /// of different worlds never share a row, so a held batch randomizes a world's materials by writing its rows.
    i32 materialRow(const ContactMaterial &material, i32 world);
    i32 hullNumber(const geometry::ConvexHullf &hull);
    i32 sdfNumber(const geometry::SdfShape &shape);
    void buildStatics();
    /// Reads the tier file, at the first run.
    Result<Unit, std::string> findTiers();
    /// Reads the one `PhysicsSettings`, or the defaults without one.
    Result<Unit, std::string> readSettings(Context &world);
    /// Loads tier `tier`'s step and allocates its storages.
    Result<std::unique_ptr<Loaded>, std::string> loadTier(usize tier) const;
    Result<Unit, std::string> stepAt(usize tier, f64 time_step);
    /// Reads the bodies' and articulations' state back from tier `tier` after a step.
    Result<Unit, std::string> readBack(Loaded &step, usize tier);
    /// Packs every body and shape from the components, as a step without a known change does.
    Result<Unit, std::string> packAll(Context &world);
    /// The smallest tier that holds the rows and the articulations of `widths`, none when none does.
    Option<usize> fittingTier(const std::vector<std::pair<world::Entity, u32>> &widths) const;
    Result<Unit, std::string> upload(Loaded &step, usize tier, f64 time_step);
    /// Uploads the articulation rows that changed, an empty row for each free one.
    Result<Unit, std::string> uploadTrees(Loaded &step, usize tier);
    Result<Unit, std::string> store(Context &world);
    Result<Unit, std::string> storeTrees(Context &world);
    /// Opens a coupling interval of `interval`: takes out the deformables that went or changed, gives the pools the
    /// collider library, the rigid rows and the pinned colliders and opens it on the device, then spawns those that
    /// came; `repacked` when the shape rows were packed anew since the last interval opened.
    Result<Unit, std::string> openDeformables(Context &world, f64 interval, bool repacked);
    /// Where a world's deformables or continua lie, `low` to `high`, and how far beyond it a particle meets a collider
    /// over an interval.
    struct Region {
        Eigen::Vector3d low{Eigen::Vector3d::Zero()};
        Eigen::Vector3d high{Eigen::Vector3d::Zero()};
        f64 reach{};
    };
    /// A collider library for the worlds in `regions` within `capacity` entries per world, none for a world without
    /// any, each world keeping the colliders `coupled` pins; none when `library` was built for them already: the shape
    /// rows were not `repacked`, no region left the one its library was built for and every pinned collider is in it.
    Result<Option<ColliderLibrary>, std::string> buildLibrary(Context &world, Library &library,
                                                              const std::vector<Option<Region>> &regions,
                                                              const std::vector<std::unique_ptr<CoupledWorld>> &coupled,
                                                              u32 capacity, bool repacked);
    /// The rigid rows as the deformables' coupling reads them: a link proxy's pose its link's from its articulation's
    /// state.
    CoupledRigidRows coupledRigid(Context &world) const;
    /// The rigid rows as a pool's coupling reads them, by articulation: a link proxy's `link` its articulation's row
    /// among `order` and its link there, `link_poses` per articulation per link; it orders the articulations with a
    /// link proxy by root into `order`.
    CoupledRigidRows treeRigid(Context &world, std::vector<world::Entity> &order) const;
    /// Per articulation of `order` its tables as the rigid step that closed the interval left them, and the most
    /// links one has.
    Result<std::pair<std::vector<CoupledTree>, u32>, std::string>
    treeTables(const std::vector<world::Entity> &order) const;
    /// Adds what each articulation's system took, its tree row one of `order`, to its velocities and configuration.
    void takeArticulations(const std::vector<CoupledTaken> &taken, const std::vector<world::Entity> &order);
    /// Per slot and per responding body of `coupled` its row again, after the rows were packed anew; -1 for one that
    /// went.
    std::pair<std::vector<i32>, std::vector<i32>> slotRows(const CoupledWorld &coupled) const;
    /// Body row `body`'s pose as the rows hold it: a free body's row, a link's from its articulation's state; the
    /// identity for a static shape's -1.
    BodyPose bodyPose(Context &world, i32 body) const;
    /// Steps each deformable over the `elapsed` interval to where the rigid steps took its colliders, their frames'
    /// systems solved with them, and hands each free body and articulation what it took.
    Result<Unit, std::string> stepDeformables(Context &world, f64 elapsed);
    /// Opens a continuum coupling interval: takes out the continua that went or changed, and all of them when the grid
    /// changed, gives the pools the collider library and the rigid rows, spawns those that came and opens it on the
    /// device; `repacked` when the shape rows were packed anew since the last interval opened.
    Result<Unit, std::string> openContinua(Context &world, f64 interval, bool repacked);
    /// Steps the continua over the `elapsed` interval to where the rigid steps took their colliders, their frames'
    /// systems solved with them, and hands each free body and articulation what it took.
    Result<Unit, std::string> stepContinua(Context &world, f64 elapsed);

    PhysicsOptions options_;
    PhysicsSettings settings_;
    WorldTiers tiers_;
    std::vector<std::unique_ptr<Loaded>> loaded_;
    Option<usize> tier_;
    /// The pairs and the pairs with an SDF shape the last step found, which the next one's tier holds.
    u32 pairs_found_{};
    u32 sdf_pairs_found_{};
    WorldRows rows_;
    /// Per body row what the System last wrote to its components, packed as its row.
    std::vector<Written> written_;
    /// Per body row whether this step packed it from its components; a row it did not holds what the device left.
    std::vector<u8> repacked_;
    /// What changed in the components the System packs since it last stored, its own writes read off after storing.
    std::unique_ptr<Cursors> cursors_;
    /// Whether the last step stored, so that the cursors hold every change since the rows were last packed.
    bool synced_{false};
    /// Per articulation root its row and state, and per tier which articulation holds each of its rows.
    std::unordered_map<world::Entity, Tree> trees_;
    std::vector<TreeRows> tree_rows_;
    /// Per static shape row what made it, to find a changed static collider; it holds the shape, so a mesh's data
    /// outlives the surface table cooked from it.
    std::vector<StaticKey> statics_;
    /// The hulls of the hull table; held so that no other hull reuses one's address.
    std::vector<geometry::ConvexHullf> hulls_;
    /// The SDF shapes of the field tables, held likewise.
    std::vector<geometry::SdfShape> sdfs_;
    /// Counts changes of the materials, hulls, fields and static tree, which a tier uploads when its count differs.
    u64 tables_{1};
    /// Per world and material fields, its row of `rows_.materials`.
    std::map<std::pair<i32, std::vector<f64>>, i32> material_rows_;
    std::vector<i32> stats_;
    /// The deformables' pools, per spawned `Deformable` what it spawned from, ordered by entity, per world its pinned
    /// colliders and what the device selected when the coupling interval opened, and the collider library.
    std::unique_ptr<DeformablePools> pools_;
    std::vector<Spawned> spawned_;
    std::vector<std::unique_ptr<CoupledWorld>> deformable_worlds_;
    std::unique_ptr<Library> library_;
    /// The physics time the open coupling interval has run, 0 when none is open, and whether the shape rows were
    /// packed anew since the last one opened.
    f64 deformable_elapsed_{};
    bool deformables_repacked_{false};
    /// Per articulation row of the deformables' rigid rows its root, as the last `treeRigid` ordered them.
    std::vector<world::Entity> deformable_trees_;
    /// The continua likewise: their pools, per filled `Continuum` what it filled, ordered by entity, per world what
    /// the device selected, their library and their interval's; and per articulation row of their rigid rows its
    /// root, as the last `treeRigid` ordered them.
    std::unique_ptr<ContinuumPools> continuum_pools_;
    std::vector<Filled> filled_;
    std::vector<std::unique_ptr<CoupledWorld>> continuum_worlds_;
    std::unique_ptr<Library> continuum_library_;
    std::vector<world::Entity> continuum_trees_;
    f64 continuum_elapsed_{};
    bool continua_repacked_{false};
    /// The held tier, the step it advances by and the steps since the pair counts were read.
    struct Held {
        usize tier{};
        f64 time_step{};
        u32 unchecked{};
    };
    Option<Held> held_;
    Result<Unit, std::string> checkHeldPairs();
};

} // namespace vernon::physics

#endif
