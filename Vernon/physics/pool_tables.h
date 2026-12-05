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

/// A pool storage that is a storage of another batch: its name in each, and whether the pool's Programs write it.
struct StorageView {
    const char *pool;
    const char *source;
    bool written;
};

/// Every rigid step storage a pool reads (deformable_coupling.py `RigidRows`, `TreeRows`). The pool's own copy of each
/// holds a row that no row names.
extern const std::array<StorageView, 23> rigid_views;
/// Every deformable pool storage a continuum meets their surfaces by (mixed_step.py `DeformableSurfaces`). The
/// continuum's own copy of each holds one row and a layout of no worlds, so that its points meet no surface.
extern const std::array<StorageView, 12> surface_views;

/// Another batch a pool's Programs read and write through `views`: its storages, which the pool binds as they are
/// when both run on one device, or else mirrors, copying them into its own before its Programs read them and those
/// they wrote back after. The batch outlives each call that reads it; its owner binds it again before each.
class StorageSource {
public:
    template <usize N>
    explicit StorageSource(const std::array<StorageView, N> &views) : views_(views.begin(), views.end()) {}

    /// Binds `source`, none for none, which runs on the pool's device when `shared`.
    void bind(BatchPhysics *source, bool shared) {
        source_ = source;
        shared_ = shared;
    }
    BatchPhysics *source() const { return source_; }
    /// Before the pool's Programs read the source's storages.
    Result<Unit, std::string> pull(BatchPhysics &pool) const;
    /// After the pool's Programs wrote them.
    Result<Unit, std::string> push(const BatchPhysics &pool) const;

private:
    std::vector<StorageView> views_;
    BatchPhysics *source_{};
    bool shared_{};
};

/// World `world`'s `count` rows of i32 storage `name`, -1 each where the storage has none.
Result<std::vector<i32>, std::string> worldRows(const BatchPhysics &batch, const std::string &name, u32 world,
                                                u32 count);

/// Renames world `world`'s slots' shape rows and its responding bodies' body rows (`coupling.slot_shapes`,
/// `coupling.body_rows`) after the rigid rows were packed anew within the interval; a slot whose shape went holds
/// nothing.
Result<Unit, std::string> writeSlotRows(BatchPhysics &batch, u32 world, const ColliderCapacity &capacity,
                                        const std::vector<i32> &shapes, const std::vector<i32> &bodies);

/// A world's points' box and their fastest speed (deformable_coupling.py `EXTENT_*`), where the pool's last opening or
/// response left them.
struct CoupledExtent {
    Eigen::Vector3d low{Eigen::Vector3d::Zero()};
    Eigen::Vector3d high{Eigen::Vector3d::Zero()};
    f64 speed{};
};

/// Where a row of `coupling.extents` holds its box's corners and its speed.
struct ExtentFields {
    u32 fields, low, high, speed;
};

/// Per world of the `worlds` its extent (`coupling.extents`), none for a world without points.
Result<std::vector<Option<CoupledExtent>>, std::string> readExtents(const BatchPhysics &batch,
                                                                    const ExtentFields &fields, usize worlds);

/// Per slot of world `world` its impulse from the pool over the last step (`reactions`): the torque about its origin
/// where the step ended, then the force.
Result<std::vector<Eigen::Matrix<f64, 6, 1>>, std::string> readReactions(const BatchPhysics &batch, u32 world,
                                                                         u32 slots);

} // namespace vernon::physics

#endif
