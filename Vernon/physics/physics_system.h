#ifndef VERNON_PHYSICS_PHYSICS_SYSTEM_H
#define VERNON_PHYSICS_PHYSICS_SYSTEM_H

#include "physics/articulation.h"
#include "physics/batch_physics.h"
#include "physics/deformable_step.h"
#include "physics/physics_components.h"
#include "physics/tree_rows.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::physics {

/// Where the physics System steps its world: the CPU in f64, or the graphics runtime's GPU in f32. Either loads the
/// world step Programs cooked for it (world_step.py) through the asset service.
enum class PhysicsDevice { Cpu, Gpu };

/// Box2D's sleep thresholds: a body is still while its speed stays under `still_speed` and its spin under
/// `still_spin`, and a group of touching bodies, each still for `rest_time`, sleeps. An articulation never sleeps.
inline constexpr f64 still_speed = 0.01;
inline constexpr f64 still_spin = 0.035;
inline constexpr f64 rest_time = 0.5;

struct PhysicsOptions {
    PhysicsDevice device{PhysicsDevice::Cpu};
    /// The world files of the step tiers; empty for the engine's cooked ones.
    std::filesystem::path world_files;
    /// The world files of the cooked deformables, `<asset>_f64.world.json` for the CPU and `<asset>_f32.world.json`
    /// for the GPU, whose Programs the asset service holds.
    std::filesystem::path deformable_files;
    /// A group of touching bodies sleeps once each has moved slower than `still_speed` and turned slower than
    /// `still_spin` for `rest_time`; a `rest_time` of 0 never sleeps.
    f64 still_speed{physics::still_speed};
    f64 still_spin{physics::still_spin};
    f64 rest_time{physics::rest_time};
};

/// A cooked step tier's capacities and articulation rows, from its world file.
struct WorldTier {
    std::string program_id;
    std::filesystem::path world_file;
    u32 bodies{};
    u32 shapes{};
    u32 pairs{};
    /// the pairs with an SDF shape its contact buffer holds
    u32 sdf_pairs{};
    TreeLayout articulations;
};

/// The rows the physics System gives a world's bodies and shapes and the tables its step reads, kept on the host as
/// the step lays them out (frontend/python/engine/physics/world_step.py). A body row is the body's pose, velocity,
/// inertia and wrench as a free joint's (bodies.py); a shape row is static or names its body's row. Static shapes come
/// first in a fixed order, so the static tree's leaves, which name their rows, stay valid until a static shape
/// changes.
class WorldRows {
public:
    static constexpr usize q_width = 7;
    static constexpr usize v_width = 6;
    static constexpr usize inertia_width = 10;
    static constexpr usize geometry_width = 10;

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

    /// Per shape row, its collider; the first `static_shapes` rows are static.
    std::vector<world::Entity> shapes;
    u32 static_shapes{};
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

    /// The static tree (broadphase.py `StaticTree`) over the static shapes and the surface triangles, which are
    /// shape rows of kind triangle with their active edge bits and their mesh's shape row. A tree without leaves keeps
    /// one unused node, since a storage has at least one row.
    std::vector<f64> tree_bounds = std::vector<f64>(6, 0.0);
    std::vector<i32> tree_links = std::vector<i32>(2, 0);
    std::array<i32, 2> tree_root{};
    std::vector<f64> triangles;
    std::vector<i32> triangle_edges;
    std::vector<i32> triangle_owners;

    u32 bodyCount() const { return static_cast<u32>(bodies.size()); }
    u32 shapeCount() const { return static_cast<u32>(shapes.size()); }
    u32 triangleCount() const { return static_cast<u32>(triangle_owners.size()); }

    /// Appends a body row for `entity`, its columns at their defaults.
    u32 addBody(world::Entity entity);
    /// Removes body row `row`, moving the last row into it.
    void removeBody(u32 row);

    /// Every column spans its rows, the row maps agree, every shape row names a body row or is static, the static
    /// shapes come first, and the static tree holds each static leaf once with boxes holding their children.
    Result<Unit, std::string> validate() const;
};

/// Builds the static tree over `boxes` (low, high) of the leaves `leaves`, as broadphase.py `build_static_tree` does
/// for one world: a depth-first SAH tree, node i's first child i + 1 and `links[2 i]` the node after its subtree,
/// `links[2 i + 1]` its leaf or -1.
void buildStaticTree(const std::vector<f64> &boxes, const std::vector<i32> &leaves, std::vector<f64> &bounds,
                     std::vector<i32> &links);

/// The physics System: steps a world's rigid bodies, particles and articulations with their colliders through the
/// cooked world step at the smallest tier that holds them. The entities and their components are the facts; each step
/// it packs what changed into the step's storages, steps, and writes each body's pose, velocity and `Rest` back,
/// clearing its forces, and each articulation's `q` and `v`, its links' poses and its actuators' forces, clearing its
/// `tau`. An articulation takes a row of the tier's articulation rows, and each of its links a body row as its proxy,
/// which carries the colliders below the link; colliders on the root are static. A body whose pose, velocity or force
/// was set since the last step, or whose `Rest` was removed, wakes, as does every body when a body, an articulation or
/// a collider comes or goes. Each `Deformable` steps after the rigid step, its colliders moving from where their
/// bodies started it to where it took them (frontend/python/engine/physics/coupling.py): a free body takes the
/// particles' reactions within the step, a link as its wrench over the next step.
class PhysicsSystem
    : public world::System<
          PhysicsSystem,
          world::Reads<const BodyInertia, const Collider, const WorldFromLocal, const Joint, const Deformable>,
          world::Writes<RigidMotion, PointMotion, ParentFromLocal, Rest, Articulation, Actuator, DeformableState>> {
public:
    static constexpr world::Phase phase = world::Phase::Fixed;

    PhysicsSystem(world::World &world, PhysicsOptions options = {}, Option<Duration> fixed_step = none);
    ~PhysicsSystem() override;

    Result<Unit, std::string> run(Context &world, const world::Clock &clock);

    /// The tiers the System may step at, smallest first, and the one it last stepped at.
    const std::vector<WorldTier> &tiers() const { return tiers_; }
    Option<WorldTier> tier() const;
    const WorldRows &rows() const { return rows_; }
    /// Per tier which articulation holds each of its articulation rows.
    const std::vector<TreeRows> &treeRows() const { return tree_rows_; }
    /// The step's statistics (islands.py `STATS`) from the last step.
    const std::vector<i32> &stats() const { return stats_; }

private:
    struct Written;
    struct StaticKey;
    struct Loaded;
    struct Cursors;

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
        /// Per link the deformables' push on it over the last step, which it takes over the next: the torque about
        /// its center of mass, then the force, in the world; empty for none.
        std::vector<f64> wrench;
    };

    /// A body row's pose where the rigid step starts or ends: rotation (w, x, y, z), then origin.
    using BodyPose = std::array<f64, 7>;
    struct Coupled;

    /// Packs every body when `full`, else the articulations and the free bodies `changed`, whose components changed.
    Result<Unit, std::string> packBodies(Context &world, bool full, const std::vector<world::Entity> &changed,
                                         bool &structural);
    Result<Unit, std::string> packBody(Context &world, world::Entity entity, std::vector<u8> &seen);
    Result<Unit, std::string> packTree(Context &world, world::Entity root, std::vector<u8> &seen, bool &structural);
    Result<Unit, std::string> packShapes(Context &world, bool &structural);
    /// Per articulation its root and the class width it needs, ordered by root.
    std::vector<std::pair<world::Entity, u32>> treeWidths() const;
    i32 materialRow(const ContactMaterial &material);
    i32 hullNumber(const geometry::ConvexHullf &hull);
    i32 sdfNumber(const geometry::SdfShape &shape);
    void buildStatics();
    /// Finds the tiers' world files, at the first run.
    Result<Unit, std::string> findTiers();
    Result<Unit, std::string> stepAt(usize tier, f64 time_step);
    Result<Unit, std::string> upload(Loaded &step, usize tier, f64 time_step);
    /// Uploads the articulation rows that changed, an empty row for each free one.
    Result<Unit, std::string> uploadTrees(Loaded &step, usize tier);
    Result<Unit, std::string> store(Context &world);
    Result<Unit, std::string> storeTrees(Context &world);
    /// Loads the deformables that came and drops those that went, placing a new one by its entity's pose, and selects
    /// each one's colliders for a step of `time_step`; `repacked` when the shape rows were packed anew.
    Result<Unit, std::string> findDeformables(Context &world, f64 time_step, bool repacked);
    /// Picks the shapes `coupled`'s particles may meet over the step, nearest first within its capacity, and its
    /// ground, the nearest plane; rebuilds its collider tables when the picked shapes or their meshes changed.
    Result<Unit, std::string> selectColliders(Context &world, Coupled &coupled, f64 time_step, bool repacked);
    /// Body row `body`'s pose as the rows hold it: a free body's row, a link's from its articulation's state; the
    /// identity for a static shape's -1.
    BodyPose bodyPose(Context &world, i32 body) const;
    /// Per deformable, per collider its body's pose where the rigid step starts.
    std::vector<std::vector<BodyPose>> deformableStarts(Context &world) const;
    /// Steps each deformable from `starts` to where the rigid step took its colliders and hands the reactions back.
    Result<Unit, std::string> stepDeformables(Context &world, f64 time_step,
                                              const std::vector<std::vector<BodyPose>> &starts);

    PhysicsOptions options_;
    std::vector<WorldTier> tiers_;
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
    std::vector<i32> stats_;
    /// Per `Deformable` entity its step and the collider shape rows it selected this step, ordered by entity.
    std::vector<std::unique_ptr<Coupled>> deformables_;
};

} // namespace vernon::physics

#endif
