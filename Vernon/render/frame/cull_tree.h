#ifndef VERNON_RENDER_FRAME_CULL_TREE_H
#define VERNON_RENDER_FRAME_CULL_TREE_H

#include "render/scene/render_scene.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Core>

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace vernon::render {

constexpr usize max_cull_volumes = 8;

/// A convex volume: the points p with `normals[i] . (p - origin) + offsets[i] >= 0` for every plane. Normals need not
/// be unit length. A volume tests the entries whose classes share a bit with `classes`.
struct CullVolume {
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    std::array<Eigen::Vector3f, 6> normals{};
    std::array<f64, 6> offsets{};
    u8 classes{};
};

/// The volume of a clip-space frustum (OpenGL depth range) whose view-projection maps positions relative to `origin`.
CullVolume frustumVolume(const Eigen::Matrix4f &view_projection, const Eigen::Vector3d &origin, u8 classes);

/// Per volume, the ids of the entries whose bounds may intersect it; a call appends to them.
using CullLists = std::array<std::vector<u32>, max_cull_volumes>;

struct CullStats {
    u64 branch_lanes_tested{};
    u64 leaf_lanes_tested{};
    /// Entries reported because a node holding them lies fully inside a volume.
    u64 entries_accepted{};
};

/// The SIMD R-tree of specs/render/design.md, "Chunked culling". Entries are caller ids below the capacity the caller
/// manages, each with f64 bounds and classes. Leaves hold up to `leaf_capacity` entries and branches up to
/// `branch_capacity` children, both as f32 min and max columns relative to an f64 origin, rounded outward, so a cull
/// may report an entry within rounding of a volume but never misses one that intersects it.
class CullTree {
public:
    static constexpr u32 leaf_capacity = 64;
    static constexpr u32 branch_capacity = 8;
    /// Non-root leaves hold at least this many entries; a removal leaving fewer reinserts the rest.
    static constexpr u32 min_leaf_entries = 16;
    static constexpr u32 min_branch_split = 3;

    struct Entry {
        u32 id{};
        ProxyBounds bounds;
        u8 classes{};
    };

    /// Replaces the contents with `entries`, packed into evenly filled leaves.
    void build(const std::vector<Entry> &entries);
    void insert(const Entry &entry);
    /// Moves a present entry; one that would grow its leaf's area by more than a quarter is reinserted.
    void move(u32 id, const ProxyBounds &bounds);
    void setClasses(u32 id, u8 classes);
    void remove(u32 id);
    void clear();

    bool contains(u32 id) const { return id < entries_.size() && entries_[id].leaf != npos; }
    u32 size() const { return size_; }
    /// One past the largest id the tree has held.
    u32 capacity() const { return static_cast<u32>(entries_.size()); }
    /// The bounds and classes of a present entry.
    const ProxyBounds &bounds(u32 id) const { return entries_[id].bounds; }
    u8 classes(u32 id) const { return entries_[id].classes; }

    /// Appends to `visible[v]` the entries that may intersect `volumes[v]`, in tree order.
    Result<CullStats, std::string> cull(const std::vector<CullVolume> &volumes, CullLists &visible) const;
    /// The same lists from testing every leaf without the hierarchy: the baseline `cull` is measured against.
    Result<CullStats, std::string> cullFlat(const std::vector<CullVolume> &volumes, CullLists &visible) const;

    Result<Unit, std::string> validate() const;

private:
    static constexpr u32 npos = std::numeric_limits<u32>::max();
    static constexpr u32 leaf_bit = 1U << 31U;

    /// Bounds columns of `Lanes` lanes, relative to the node's origin. Unused lanes have classes 0.
    template <u32 Lanes> struct Columns {
        std::array<f32, Lanes> min_x{};
        std::array<f32, Lanes> min_y{};
        std::array<f32, Lanes> min_z{};
        std::array<f32, Lanes> max_x{};
        std::array<f32, Lanes> max_y{};
        std::array<f32, Lanes> max_z{};
        std::array<u8, Lanes> classes{};
    };

    struct Leaf {
        Columns<leaf_capacity> lanes;
        std::array<u32, leaf_capacity> ids{};
        Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
        /// The largest magnitude of any lane coordinate, which bounds the rounding of the plane tests.
        f32 reach{};
        u32 count{};
        /// The branch holding it and its lane there; npos for the root.
        u32 parent{npos};
        u32 slot{};
        bool live{};
    };

    struct Branch {
        Columns<branch_capacity> lanes;
        /// A child is a leaf index with `leaf_bit` set, or a branch index.
        std::array<u32, branch_capacity> children{};
        Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
        f32 reach{};
        u32 count{};
        u32 parent{npos};
        u32 slot{};
        bool live{};
    };

    struct Location {
        u32 leaf{npos};
        u32 lane{};
        ProxyBounds bounds;
        u8 classes{};
    };

    /// World bounds in f64, as min and max corners.
    struct Box {
        Eigen::Vector3d min{Eigen::Vector3d::Constant(std::numeric_limits<f64>::infinity())};
        Eigen::Vector3d max{Eigen::Vector3d::Constant(-std::numeric_limits<f64>::infinity())};

        void extend(const Box &other) {
            min = min.cwiseMin(other.min);
            max = max.cwiseMax(other.max);
        }
        f64 area() const;
        Eigen::Vector3d center() const { return (min + max) / 2.0; }
    };

    struct Walk;

    static Box entryBox(const ProxyBounds &bounds);
    template <u32 Lanes> static Box laneBox(const Columns<Lanes> &lanes, u32 lane, const Eigen::Vector3d &origin);
    template <u32 Lanes>
    static void writeLane(Columns<Lanes> &lanes, u32 lane, const Box &box, const Eigen::Vector3d &origin, u8 classes);
    template <u32 Lanes> static f32 laneReach(const Columns<Lanes> &lanes, u32 count);

    u32 allocateLeaf();
    u32 allocateBranch();
    void freeLeaf(u32 leaf);
    void freeBranch(u32 branch);

    Box nodeBox(u32 child) const;
    u8 nodeClasses(u32 child) const;
    u32 &parentOf(u32 child);
    u32 &slotOf(u32 child);
    /// Rewrites the lane a node has in its parent, and its ancestors' lanes, after its contents changed.
    void refitUp(u32 child);
    void rewriteReach(u32 child);

    u32 buildNode(std::vector<Entry> &entries, usize first_leaf, u32 leaf_count, u32 total_leaves);
    void placeInLeaf(u32 leaf, const Entry &entry);
    u32 chooseLeaf(const Box &box) const;
    void splitLeaf(u32 leaf, const Entry &extra);
    void insertChild(u32 branch, u32 child);
    void splitBranch(u32 branch, u32 extra);
    /// Hangs `sibling` beside `node`, growing a new root when `node` is the root.
    void attachSibling(u32 node, u32 sibling);
    void removeChild(u32 branch, u32 slot);
    void removeLane(u32 leaf, u32 lane);

    void walk(u32 node, Walk &state, const std::vector<CullVolume> &volumes, CullLists &visible,
              CullStats &stats) const;
    void accept(u32 node, u8 volumes_mask, const std::vector<CullVolume> &volumes, CullLists &visible,
                CullStats &stats) const;
    void testLeaf(const Leaf &leaf, const Walk &state, const std::vector<CullVolume> &volumes, CullLists &visible,
                  CullStats &stats) const;

    /// Checks the subtree at `node`, counting its entries and nodes.
    Result<Unit, std::string> validateNode(u32 node, u32 parent, u32 slot, u32 &entries, u32 &nodes) const;

    std::vector<Leaf> leaves_;
    std::vector<Branch> branches_;
    std::vector<u32> free_leaves_;
    std::vector<u32> free_branches_;
    std::vector<Location> entries_;
    u32 root_{npos};
    u32 size_{};
};

} // namespace vernon::render

#endif
