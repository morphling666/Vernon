#ifndef VERNON_RENDER_FRAME_CULL_TREE_H
#define VERNON_RENDER_FRAME_CULL_TREE_H

#include "geometry/common/frustum.hpp"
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

/// A world-space frustum that tests the entries whose classes share a bit with `classes`.
struct CullVolume {
    geometry::Frustum3d frustum;
    u8 classes{};
};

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
        geometry::AxisAlignedBound3d bounds;
        u8 classes{};
    };

    /// Replaces the contents with `entries`, packed into evenly filled leaves.
    void build(const std::vector<Entry> &entries);
    void insert(const Entry &entry);
    /// Moves a present entry; one that would grow its leaf's area by more than a quarter is reinserted.
    void move(u32 id, const geometry::AxisAlignedBound3d &bounds);
    void setClasses(u32 id, u8 classes);
    void remove(u32 id);
    void clear();

    bool contains(u32 id) const { return id < entries_.size() && entries_[id].leaf != npos; }
    u32 size() const { return size_; }
    /// One past the largest id the tree has held.
    u32 capacity() const { return static_cast<u32>(entries_.size()); }
    /// The bounds and classes of a present entry.
    const geometry::AxisAlignedBound3d &bounds(u32 id) const { return entries_[id].bounds; }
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
        geometry::AxisAlignedBound3d bounds;
        u8 classes{};
    };

    struct Walk;

    template <u32 Lanes>
    static geometry::AxisAlignedBound3d laneBox(const Columns<Lanes> &lanes, u32 lane, const Eigen::Vector3d &origin);
    template <u32 Lanes>
    static void writeLane(Columns<Lanes> &lanes, u32 lane, const geometry::AxisAlignedBound3d &box,
                          const Eigen::Vector3d &origin, u8 classes);
    template <u32 Lanes> static f32 laneReach(const Columns<Lanes> &lanes, u32 count);

    u32 allocateLeaf();
    u32 allocateBranch();
    void freeLeaf(u32 leaf);
    void freeBranch(u32 branch);

    geometry::AxisAlignedBound3d nodeBox(u32 child) const;
    u8 nodeClasses(u32 child) const;
    u32 &parentOf(u32 child);
    u32 &slotOf(u32 child);
    /// Rewrites the lane a node has in its parent, and its ancestors' lanes, after its contents changed.
    void refitUp(u32 child);
    void rewriteReach(u32 child);

    u32 buildNode(std::vector<Entry> &entries, usize first_leaf, u32 leaf_count, u32 total_leaves);
    void placeInLeaf(u32 leaf, const Entry &entry);
    u32 chooseLeaf(const geometry::AxisAlignedBound3d &box) const;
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
