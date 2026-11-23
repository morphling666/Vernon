#ifndef VERNON_PHYSICS_POOL_TABLES_H
#define VERNON_PHYSICS_POOL_TABLES_H

#include "physics/batch_physics.h"
#include "physics/deformable_colliders.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>
#include <nlohmann/json.hpp>

#include <array>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

namespace vernon::physics {

/// The free rows of one world's slab of a pool, first fit (deformable_pool.py `Ranges`), sorted and merged.
class RowRanges {
public:
    explicit RowRanges(u32 capacity);

    u32 capacity() const { return capacity_; }
    const std::vector<std::pair<u32, u32>> &free() const { return free_; }
    /// The first of `count` free rows, taken; none when no run of them is free.
    Option<u32> take(u32 count);
    void give(u32 start, u32 count);

private:
    u32 capacity_{};
    std::vector<std::pair<u32, u32>> free_;
};

/// Reads the fields of a tier world file's layout by JSON pointer, naming the first that is missing.
class LayoutFields {
public:
    explicit LayoutFields(const nlohmann::json &document) : document_(document) {}

    u32 operator()(const std::string &pointer);
    i32 integer(const std::string &pointer);
    f64 real(const std::string &pointer);
    const std::string &missing() const { return missing_; }

private:
    bool has(const std::string &pointer, bool found);

    const nlohmann::json &document_;
    std::string missing_;
};

/// A tier's world file, which has a layout object.
Result<nlohmann::json, std::string> readTierDocument(const std::filesystem::path &file);

/// The rotation of the (w, x, y, z) `orientation`, row-major, with deformable_contact.py `pose_row`'s scalar operations
/// in its order, so both write the same bits.
std::array<f64, 9> poseRotation(const std::array<f64, 4> &orientation);

Eigen::Vector3d vectorAt(const std::vector<f64> &values, usize at);
void putVector(std::vector<f64> &values, usize at, const Eigen::Vector3d &value);

/// Writes `values` to storage `name` at `shape`, reallocated when its shape differs.
Result<Unit, std::string> putRows(BatchPhysics &batch, const std::string &name, const std::vector<f64> &values,
                                  std::vector<u64> shape);
Result<Unit, std::string> putRows(BatchPhysics &batch, const std::string &name, const std::vector<i32> &values,
                                  std::vector<u64> shape);

/// A shape of the collider library (deformable_coupling.py `LibraryRows`): its shape row among the rigid rows and its
/// mesh in its own frame, empty for a plane, which a world's deformables or continua may take as their ground.
struct LibraryEntry {
    i32 shape{-1};
    ColliderMesh mesh;
};

/// The collider library the device selects each world's colliders from: the entries every world shares, then per
/// world its own.
struct ColliderLibrary {
    std::vector<LibraryEntry> shared;
    std::vector<std::vector<LibraryEntry>> worlds;
};

/// Writes `library` into a pool's library rows and collider tables (deformable_coupling.py `LibraryRows`), sized as
/// the pool's storages are, for `worlds` worlds of at most `per_world` entries each and as many shared. With `normals`
/// the tables' pseudonormals too (`pseudoNormals`).
Result<Unit, std::string> writeLibraryTables(BatchPhysics &batch, const ColliderLibrary &library, u32 worlds,
                                             u32 per_world, bool normals);

/// The rigid rows the coupling reads and writes (deformable_coupling.py `RigidRows`), laid out as the rigid step's:
/// per body its pose (w, x, y, z, origin), velocity (spin, then the origin's), rest time, sleep flag, inertia row and
/// link (a row of `link_poses` and its column, -1 for a free body, `particle_link` for a particle); per row
/// `link_columns` sensed link poses (origin, w, x, y, z); per shape its body (-1 static), kind, geometry and its
/// material's friction.
struct CoupledRigidRows {
    /// template.py `PARTICLE`.
    static constexpr i32 particle_link = -2;

    std::vector<f64> q;
    std::vector<f64> v;
    std::vector<f64> rest;
    std::vector<i32> asleep;
    std::vector<f64> inertia;
    std::vector<i32> link;
    std::vector<f64> link_poses;
    u32 link_columns{1};
    std::vector<i32> shape_body;
    std::vector<i32> shape_kind;
    std::vector<f64> geometry;
    std::vector<f64> shape_friction;

    /// Every table holds a row per body or per shape, and the link poses whole rows of `link_columns`.
    Result<Unit, std::string> validate() const;
};

/// Writes `rows` into a pool's rigid rows; a table without rows keeps one that no row names.
Result<Unit, std::string> writeRigidRows(BatchPhysics &batch, const CoupledRigidRows &rows);

/// An articulation's tables as the rigid step's last substep left them (deformable_coupling.py `TreeRows`): its dofs,
/// its inertia `A` and `L^-1` for `A = L L^T` (packed lower triangles of its dofs), per dof its motion column (spin,
/// then the push of its tree root's origin) and the links it moves `[first, end)`, and per link its tree root's origin.
struct CoupledTree {
    u32 dofs{};
    std::vector<f64> mass;
    std::vector<f64> inverse;
    std::vector<f64> columns;
    std::vector<i32> dof_links;
    std::vector<Eigen::Vector3d> roots;
};

/// What an articulation's system took over the last step: its tree row, and per dof its change of velocity and the
/// displacement that moved its links' colliders.
struct CoupledTaken {
    u32 tree{};
    std::vector<f64> taken;
    std::vector<f64> moved;
};

/// Writes `trees` into a pool's tree rows (`trees.*`), each at its tree row, for systems of `width` dofs and `links`
/// links a tree at most. A tree of more dofs than `width` keeps no tables, so its system holds its frames.
Result<Unit, std::string> writeTreeTables(BatchPhysics &batch, const std::vector<CoupledTree> &trees, u32 links,
                                          u32 width);

/// What each articulation's system took over the last step, its systems of `width` dofs naming the tree row they
/// move in i32 storage `owners` (-1 for none).
Result<std::vector<CoupledTaken>, std::string>
readTaken(const BatchPhysics &batch, const std::vector<CoupledTree> &trees, u32 width, const std::string &owners);

/// A free responding body after the last step: its world and body row, and its pose, velocity, rest time and sleep
/// flag after its response.
struct BodyResponse {
    u32 world{};
    i32 body{-1};
    std::array<f64, 7> q{};
    std::array<f64, 6> v{};
    f64 rest{};
    i32 asleep{};
};

/// Every free responding body's response to the last step, `per_world` responding bodies per world, read off the
/// pool's rigid rows (`rigid` holding as many bodies). A link responds through its articulation's system
/// (`readTaken`).
Result<std::vector<BodyResponse>, std::string> readResponses(const BatchPhysics &batch, const CoupledRigidRows &rigid,
                                                             u32 per_world);

/// World `world`'s `count` rows of i32 storage `name`, -1 each where the storage has none.
Result<std::vector<i32>, std::string> worldRows(const BatchPhysics &batch, const std::string &name, u32 world,
                                                u32 count);

/// Renames world `world`'s slots' shape rows and its responding bodies' body rows (`coupling.slot_shapes`,
/// `coupling.body_rows`) after the rigid rows were packed anew within the interval; a slot whose shape went holds
/// nothing.
Result<Unit, std::string> writeSlotRows(BatchPhysics &batch, u32 world, const ColliderCapacity &capacity,
                                        const std::vector<i32> &shapes, const std::vector<i32> &bodies);

/// Per slot of world `world` its impulse from the pool over the last step (`reactions`): the torque about its origin
/// where the step ended, then the force.
Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> readReactions(const BatchPhysics &batch, u32 world,
                                                                         u32 slots);

} // namespace vernon::physics

#endif
