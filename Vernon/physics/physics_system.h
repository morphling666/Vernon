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

/// A cooked step tier's capacities and articulation rows (world_step.py `Tier`), its step's Program and its scene
/// queries' (world_step.py `queries_name`).
struct WorldTier {
    std::string program_id;
    std::string queries_id;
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

/// The storages `tier`'s Programs `executables` read, each once, in reals `real`, each at the extents the tier's
/// capacities give them and holding what the step takes for no rows. The kernels index up to the capacities they were
/// cooked with, so a storage of any other extent is out of their bounds.
Result<std::vector<BatchStorageSpec>, std::string>
tierStorages(const std::vector<const program::ProgramExecutable *> &executables, const WorldTier &tier,
             VernonDataType real);

/// A scene query (frontend/python/engine/physics/queries.py): a ray, or a sphere, capsule or box, moved from its pose
/// along `direction` by up to `distance`; a zero distance tests overlap at the pose. It sees the shapes of physics
/// world `world` whose collision group shares a bit with `mask`, except those of `ignore_body` and of the
/// articulation rooted at `ignore_articulation`. One that starts touching or inside a shape meets it at distance 0
/// with normal `-direction`.
struct SceneQuery {
    /// A ray, or the shape kind a query moves, numbered as the step's shape kinds.
    enum class Kind : i32 { Ray = -1, Sphere = 0, Capsule = 1, Box = 2 };

    u32 world{};
    Kind kind{Kind::Ray};
    /// A sphere's radius, a capsule's radius and half length along its z, a box's half extents.
    Eigen::Vector3d size{Eigen::Vector3d::Zero()};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond rotation{Eigen::Quaterniond::Identity()};
    Eigen::Vector3d direction{0.0, 0.0, -1.0};
    f64 distance{};
    i32 mask{-1};
    Option<world::Entity> ignore_body;
    Option<world::Entity> ignore_articulation;
};

/// What a scene query met first: its collider, none past every shape, and for a mesh or heightmap collider the
/// triangle, numbered as the collider's surface lists them; the distance moved to it, the query's distance for none;
/// and the point and the normal of the surface met there.
struct SceneHit {
    Option<world::Entity> collider;
    Option<u32> triangle;
    f64 distance{};
    Eigen::Vector3d point{Eigen::Vector3d::Zero()};
    Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
};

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
    /// A material row's fields, as template.py's `MAT_FIELDS`.
    static constexpr usize material_width = 11;
    /// A static shape row's world when it belongs to every world.
    static constexpr i32 every_world = -1;
    static constexpr usize filter_width = 3;
    /// A link shape's filter parent when its articulation's links never meet (broadphase.py `APART`).
    static constexpr i32 apart = -2;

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
    /// Per shape row its filter (broadphase.py `ShapeRows.filter`): its collider's groups and mask, then on a link its
    /// parent link, -1 under the root, or `apart` when its articulation's links never meet.
    std::vector<i32> filter;
    /// Per shape row 1 when its collider has a `ContactReport`, else 0.
    std::vector<i32> report;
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
    /// Per surface triangle its number among its collider's surface triangles, which drops degenerate ones.
    std::vector<u32> triangle_numbers;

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
/// systems as unknowns. While both are spawned the deformables step over the continua's interval, and a world's
/// points meet its deformables' surfaces (architecture.md 7.4): the deformables open their surfaces over the step
/// before the continua step, which push the vertices they touch, and step after them.
class PhysicsSystem
    : public world::System<PhysicsSystem,
                           world::Reads<const BodyInertia, const Collider, const WorldFromLocal, const Joint,
                                        const Deformable, const DeformableAttachments, const Continuum,
                                        const PhysicsWorld, const PhysicsSettings, const SelfCollision>,
                           world::Writes<RigidMotion, PointMotion, ParentFromLocal, Rest, Articulation, Actuator,
                                         HeightScan, ContactReport, DeformableState, ContinuumState>> {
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
    /// and `run` refuses. The components' forces act for the first held step, as for a step `run` takes; after it
    /// the force storages (`model.wrench`, `control.force`) hold what callers write, which acts every step. The
    /// deformables and continua held are those the open coupling intervals hold and those the intervals `hold` opens
    /// take from the components; their pools' storages stay their state. The tier also holds at least `pairs` candidate
    /// pairs: a held batch cannot redo a step that dropped pairs, since callers' writes between steps are not replayed,
    /// nor move to a larger tier under the views callers hold of its storages, so a caller expecting more contact than
    /// the worlds have now (a fallen robot on a heightmap) budgets for it.
    Result<Unit, std::string> hold(Context &world, f64 time_step, u32 pairs = 0);
    /// Queues one step of the held worlds at the step `hold` was given, without waiting for it; one step stays in
    /// flight (`BatchPhysics::submit`). A step that closes a coupling interval waits for itself and steps the pools
    /// over the interval; one that opens an interval selects its colliders on the device, reading back only each
    /// world's extent, and the poses when a world left the region its collider library holds. `world` gives the
    /// colliders' shapes a library takes. Finding more candidate pairs than the tier holds is an error, reported by
    /// the step that reads the counts, every `held_check_steps` steps, or by `release`: reading them waits for the
    /// device.
    Result<Unit, std::string> advance(Context &world);
    static constexpr u32 held_check_steps = 64;
    /// Reads the held state back, stores it into the components, the deformables' and continua's as their last
    /// interval left them, and ends holding. What a caller wrote into a storage that the components also give (gains,
    /// masses) lasts until the next step packs them anew.
    Result<Unit, std::string> release(Context &world);
    bool held() const { return held_.has_value(); }
    /// The held tier's storages, none when not held.
    BatchPhysics *heldBatch();
    /// The articulation row of the articulation rooted at `root` in the held tier.
    Option<u32> heldRow(world::Entity root) const;
    /// The body row of `entity`, a body or a link, in the held tier (`state.*` and `model.*`).
    Option<u32> heldBody(world::Entity entity) const;
    /// Answers `queries` against the worlds as the last step left them, or as they are held, by the tier's queries
    /// Program on the step's device. Its storages grow to the largest batch asked.
    Result<std::vector<SceneHit>, std::string> query(const std::vector<SceneQuery> &queries);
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
        /// The tier and row whose `sensors.link_poses` hold this state's links, none since the components gave the
        /// state or the tiers were loaded.
        Option<std::pair<usize, usize>> sensed;
        /// Its `HeightScan`'s link and rays, none without one, and the heights the last step read back.
        struct Scan {
            u32 link{};
            std::vector<Eigen::Vector3d> rays;
            std::vector<f64> heights;
        };
        Option<Scan> scan;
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
    /// Reads the step's contact report into `touches_`, when a collider reports.
    Result<Unit, std::string> readReport(Loaded &step);
    /// Packs every body and shape from the components, as a step without a known change does.
    Result<Unit, std::string> packAll(Context &world);
    /// The smallest tier that holds the rows and the articulations of `widths`, none when none does.
    Option<usize> fittingTier(const std::vector<std::pair<world::Entity, u32>> &widths) const;
    Result<Unit, std::string> upload(Loaded &step, usize tier, f64 time_step);
    /// Uploads the articulation rows that changed, an empty row for each free one.
    Result<Unit, std::string> uploadTrees(Loaded &step, usize tier);
    Result<Unit, std::string> store(Context &world);
    Result<Unit, std::string> storeTrees(Context &world);
    /// Writes each reporting collider's `ContactReport` from `touches_`.
    Result<Unit, std::string> storeReports(Context &world);
    /// Opens a coupling interval of `interval`: takes out the deformables that went or changed, gives the pools the
    /// collider library and the pinned colliders and opens it on the device, then spawns those that came; `repacked`
    /// when the shape rows were packed anew since the last interval opened.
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
    /// The region of points at `extent` over an interval of `interval`: their box, grown along x and y by `shift`
    /// where a bed's window may shift to, reaching `near` and their fastest travel beyond it; none without points.
    static Option<Region> extentRegion(const Option<CoupledExtent> &extent, f64 near, f64 interval, f64 shift);
    /// Per world below `worlds` that holds continua the region of their points at `extents`.
    std::vector<Option<Region>> continuumRegions(const std::vector<Option<CoupledExtent>> &extents, u32 worlds,
                                                 f64 interval) const;
    /// Whether deformables and continua are both spawned, so that the continua meet the deformables' surfaces.
    bool poolsMeet() const;
    /// The deformables' interval: the continua's while they meet them, their own otherwise.
    f64 deformableStep() const;
    /// Opens the coupling intervals that are not open: with the components (`openDeformables`, `openContinua`), or
    /// while held over the deformables and continua they hold (`reopenDeformables`, `reopenContinua`).
    Result<Unit, std::string> openIntervals(Context &world, f64 time_step);
    /// Adds `time_step` to the open intervals and closes those it ends: their pools step over them after the rigid
    /// step, and with `store` write their components.
    Result<Unit, std::string> closeIntervals(Context &world, f64 time_step, bool store);
    /// Opens an interval while held, of the deformables spawned already: their library from their extents where the
    /// last interval left them, then the selection on the device.
    Result<Unit, std::string> reopenDeformables(Context &world, f64 interval, bool repacked);
    Result<Unit, std::string> reopenContinua(Context &world, f64 interval, bool repacked);
    /// Per slot and per responding body of each world of `pools` the collider and the body the last opening gave it.
    template <typename Pools>
    Result<Unit, std::string> readSelection(const Pools &pools, std::vector<std::unique_ptr<CoupledWorld>> &worlds,
                                            const char *family) const;
    Result<Unit, std::string> readSelections();
    /// Uploads the rows to the smallest tier that holds them and the articulations of `widths`, loaded when it is
    /// not, which the pools then read; with `sensed` it writes each link's pose as its articulation's state holds it
    /// in place of the one the step last sensed.
    Result<Unit, std::string> stage(Context &world, const std::vector<std::pair<world::Entity, u32>> &widths,
                                    f64 time_step, bool sensed);
    /// Binds the pools to tier `tier_`'s step, whose storages their coupling reads and writes.
    void bindPools();
    /// That the rows, the pairs found and the articulations of `widths` exceed every tier.
    std::string exceedsTiers(const std::vector<std::pair<world::Entity, u32>> &widths) const;
    /// Per body row the dofs of the system a pool's response moves (`DeformablePools::setResponseDofs`).
    std::vector<u32> responseDofs() const;
    /// Per slot and per responding body of `coupled` its row again, after the rows were packed anew; -1 for one that
    /// went.
    std::pair<std::vector<i32>, std::vector<i32>> slotRows(const CoupledWorld &coupled) const;
    /// Per body row its pose as the rows hold it: a free body's row, a link's from its articulation's state.
    std::vector<BodyPose> hostPoses(Context &world) const;
    /// Poses `tree`'s link rows in `poses` from its articulation's state.
    void linkPoses(Context &world, world::Entity root, const Tree &tree, std::vector<BodyPose> &poses) const;
    /// Per body row its pose as the held step left it: its row, a link's as the step sensed it.
    Result<std::vector<BodyPose>, std::string> heldPoses() const;
    /// Steps each deformable over the `elapsed` interval to where the rigid steps took its colliders, their frames'
    /// systems solved with them; each free body and articulation takes its response in the rigid step's state.
    Result<Unit, std::string> stepDeformables(f64 elapsed);
    /// Writes each deformable's particles and its colliders' impulses over the last interval to its components.
    Result<Unit, std::string> storeDeformables(Context &world);
    /// Opens a continuum coupling interval: takes out the continua that went or changed, and all of them when the grid
    /// changed, gives the pools the collider library, spawns those that came and opens it on the device; `repacked`
    /// when the shape rows were packed anew since the last interval opened.
    Result<Unit, std::string> openContinua(Context &world, f64 interval, bool repacked);
    /// Steps the continua over the `elapsed` interval to where the rigid steps took their colliders, their frames'
    /// systems solved with them; each free body and articulation takes its response in the rigid step's state.
    Result<Unit, std::string> stepContinua(f64 elapsed);
    Result<Unit, std::string> storeContinua(Context &world);

    PhysicsOptions options_;
    PhysicsSettings settings_;
    WorldTiers tiers_;
    std::vector<std::unique_ptr<Loaded>> loaded_;
    Option<usize> tier_;
    /// The pairs and the pairs with an SDF shape the last step found, which the next one's tier holds.
    u32 pairs_found_{};
    u32 sdf_pairs_found_{};
    /// The candidate pairs the held tier must hold besides those found (`hold`); 0 when not held.
    u32 pair_budget_{};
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
    /// Per reporting collider the touches the last step read back, ordered by the other collider; `began` is unset.
    std::unordered_map<world::Entity, std::vector<ContactTouch>> touches_;
    /// The deformables' pools, per spawned `Deformable` what it spawned from, ordered by entity, per world its pinned
    /// colliders and what the device selected when the coupling interval opened, and the collider library.
    std::unique_ptr<DeformablePools> pools_;
    std::vector<Spawned> spawned_;
    std::vector<std::unique_ptr<CoupledWorld>> deformable_worlds_;
    std::unique_ptr<Library> library_;
    /// A family's coupling interval: whether one is open, the physics time it has run, and whether the shape rows
    /// were packed anew since the last one opened.
    struct Interval {
        bool open{false};
        f64 elapsed{};
        bool repacked{false};
    };
    Interval deformable_interval_;
    /// The continua likewise: their pools, per filled `Continuum` what it filled, ordered by entity, per world what
    /// the device selected, their library and their interval.
    std::unique_ptr<ContinuumPools> continuum_pools_;
    std::vector<Filled> filled_;
    std::vector<std::unique_ptr<CoupledWorld>> continuum_worlds_;
    std::unique_ptr<Library> continuum_library_;
    Interval continuum_interval_;
    /// The held tier, the step it advances by and the steps since the pair counts were read.
    struct Held {
        usize tier{};
        f64 time_step{};
        u32 unchecked{};
        /// Whether the components gave forces, which act for the first held step alone.
        bool forced{};
    };
    Option<Held> held_;
    Result<Unit, std::string> checkHeldPairs();
};

} // namespace vernon::physics

#endif
