#include "render/frame/cull_tree.h"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace vernon::render {
namespace {

constexpr f64 infinity = std::numeric_limits<f64>::infinity();

f32 roundDown(f64 value) {
    f32 rounded = static_cast<f32>(value);
    if (static_cast<f64>(rounded) > value) {
        rounded = std::nextafter(rounded, -std::numeric_limits<f32>::infinity());
    }
    return rounded;
}

f32 roundUp(f64 value) {
    f32 rounded = static_cast<f32>(value);
    if (static_cast<f64>(rounded) < value) {
        rounded = std::nextafter(rounded, std::numeric_limits<f32>::infinity());
    }
    return rounded;
}

/// A plane moved into a node's space as an f32 offset, with the margin that covers the rounding of that offset and of
/// the f32 dot products over coordinates of magnitude at most `reach`.
struct NodePlane {
    Eigen::Vector3f normal;
    f32 offset{};
    f32 margin{};
};

/// The frustum's planes face outward; a node plane faces inward, so a point p of the node is inside where
/// `normal . p + offset >= 0`.
NodePlane nodePlane(const CullVolume &volume, usize plane, const Eigen::Vector3d &origin, f32 reach) {
    const geometry::PlaneSurface3d &outward = volume.frustum.planes[plane];
    const Eigen::Vector3f normal = (-outward.normal).cast<f32>();
    const f64 offset = outward.distance - outward.normal.dot(origin);
    // the f32 normal's rounding moves the plane by at most its error times the reach
    const f64 rounding = (normal.cast<f64>() + outward.normal).cwiseAbs().sum() * reach;
    const f64 bound = std::abs(offset) + (static_cast<f64>(normal.cwiseAbs().sum()) * reach);
    return {normal, static_cast<f32>(offset),
            static_cast<f32>((8.0 * std::numeric_limits<f32>::epsilon() * bound) + rounding)};
}

u8 volumesOf(u8 classes, const std::vector<CullVolume> &volumes) {
    u8 mask = 0;
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if ((volumes[volume].classes & classes) != 0) {
            mask |= static_cast<u8>(1U << volume);
        }
    }
    return mask;
}

/// The signed distances of the lanes' corners that are furthest along `plane.normal` (`far`) and against it (`near`):
/// a lane is outside when its far corner is, and fully inside when its near corner is inside.
template <usize Lanes>
void cornerDistances(const NodePlane &plane, const std::array<f32, Lanes> &min_x, const std::array<f32, Lanes> &min_y,
                     const std::array<f32, Lanes> &min_z, const std::array<f32, Lanes> &max_x,
                     const std::array<f32, Lanes> &max_y, const std::array<f32, Lanes> &max_z,
                     std::array<f32, Lanes> &far, std::array<f32, Lanes> &near) {
    const f32 nx = plane.normal.x();
    const f32 ny = plane.normal.y();
    const f32 nz = plane.normal.z();
    const f32 *far_x = nx >= 0.0F ? max_x.data() : min_x.data();
    const f32 *far_y = ny >= 0.0F ? max_y.data() : min_y.data();
    const f32 *far_z = nz >= 0.0F ? max_z.data() : min_z.data();
    const f32 *near_x = nx >= 0.0F ? min_x.data() : max_x.data();
    const f32 *near_y = ny >= 0.0F ? min_y.data() : max_y.data();
    const f32 *near_z = nz >= 0.0F ? min_z.data() : max_z.data();
    for (usize lane = 0; lane < Lanes; ++lane) {
        far[lane] = plane.offset + (nx * far_x[lane]) + (ny * far_y[lane]) + (nz * far_z[lane]);
        near[lane] = plane.offset + (nx * near_x[lane]) + (ny * near_y[lane]) + (nz * near_z[lane]);
    }
}

/// Splits boxes into two groups of at least `min_fill` by the R* split: the axis of least summed margin, then the
/// distribution of least overlap, then of least area. Returns whether each box goes to the second group.
std::vector<bool> rstarSplit(const std::vector<geometry::AxisAlignedBound3d> &boxes, u32 min_fill) {
    const usize count = boxes.size();
    const auto margin = [](const geometry::AxisAlignedBound3d &box) {
        return (box.maxVertex() - box.minVertex()).sum();
    };
    const auto overlap = [](const geometry::AxisAlignedBound3d &left, const geometry::AxisAlignedBound3d &right) {
        const Eigen::Vector3d extent =
            left.maxVertex().cwiseMin(right.maxVertex()) - left.minVertex().cwiseMax(right.minVertex());
        return extent.minCoeff() <= 0.0 ? 0.0 : extent.prod();
    };
    std::vector<u32> order(count);
    std::vector<geometry::AxisAlignedBound3d> prefix(count);
    std::vector<geometry::AxisAlignedBound3d> suffix(count);
    const auto sweep = [&](u32 axis, bool by_max) {
        std::iota(order.begin(), order.end(), 0U);
        std::sort(order.begin(), order.end(), [&](u32 left, u32 right) {
            const f64 a = by_max ? boxes[left].maxVertex()[axis] : boxes[left].minVertex()[axis];
            const f64 b = by_max ? boxes[right].maxVertex()[axis] : boxes[right].minVertex()[axis];
            return a != b ? a < b : left < right;
        });
        geometry::AxisAlignedBound3d running;
        for (usize index = 0; index < count; ++index) {
            running.Union(boxes[order[index]]);
            prefix[index] = running;
        }
        running = geometry::AxisAlignedBound3d{};
        for (usize index = count; index-- > 0;) {
            running.Union(boxes[order[index]]);
            suffix[index] = running;
        }
    };
    u32 best_axis = 0;
    f64 best_margin = infinity;
    for (u32 axis = 0; axis < 3; ++axis) {
        f64 total = 0.0;
        for (const bool by_max : {false, true}) {
            sweep(axis, by_max);
            for (usize split = min_fill; split + min_fill <= count; ++split) {
                total += margin(prefix[split - 1]) + margin(suffix[split]);
            }
        }
        if (total < best_margin) {
            best_margin = total;
            best_axis = axis;
        }
    }
    std::vector<bool> second(count, false);
    f64 best_overlap = infinity;
    f64 best_area = infinity;
    for (const bool by_max : {false, true}) {
        sweep(best_axis, by_max);
        for (usize split = min_fill; split + min_fill <= count; ++split) {
            const f64 shared = overlap(prefix[split - 1], suffix[split]);
            const f64 area = prefix[split - 1].surfaceArea() + suffix[split].surfaceArea();
            if (shared < best_overlap || (shared == best_overlap && area < best_area)) {
                best_overlap = shared;
                best_area = area;
                for (usize index = 0; index < count; ++index) {
                    second[order[index]] = index >= split;
                }
            }
        }
    }
    return second;
}

} // namespace

struct CullTree::Walk {
    /// The volumes the node may intersect.
    u8 active{};
    /// Per volume, the planes the node is not yet known to lie fully inside.
    std::array<u8, max_cull_volumes> planes{};
};

template <u32 Lanes>
geometry::AxisAlignedBound3d CullTree::laneBox(const Columns<Lanes> &lanes, u32 lane, const Eigen::Vector3d &origin) {
    return {origin + Eigen::Vector3d(lanes.min_x[lane], lanes.min_y[lane], lanes.min_z[lane]),
            origin + Eigen::Vector3d(lanes.max_x[lane], lanes.max_y[lane], lanes.max_z[lane])};
}

template <u32 Lanes>
void CullTree::writeLane(Columns<Lanes> &lanes, u32 lane, const geometry::AxisAlignedBound3d &box,
                         const Eigen::Vector3d &origin, u8 classes) {
    lanes.min_x[lane] = roundDown(box.minVertex().x() - origin.x());
    lanes.min_y[lane] = roundDown(box.minVertex().y() - origin.y());
    lanes.min_z[lane] = roundDown(box.minVertex().z() - origin.z());
    lanes.max_x[lane] = roundUp(box.maxVertex().x() - origin.x());
    lanes.max_y[lane] = roundUp(box.maxVertex().y() - origin.y());
    lanes.max_z[lane] = roundUp(box.maxVertex().z() - origin.z());
    lanes.classes[lane] = classes;
}

template <u32 Lanes> f32 CullTree::laneReach(const Columns<Lanes> &lanes, u32 count) {
    f32 reach = 0.0F;
    for (u32 lane = 0; lane < count; ++lane) {
        for (const auto *column :
             {&lanes.min_x, &lanes.min_y, &lanes.min_z, &lanes.max_x, &lanes.max_y, &lanes.max_z}) {
            reach = std::max(reach, std::abs((*column)[lane]));
        }
    }
    return reach;
}

u32 CullTree::allocateLeaf() {
    u32 index = 0;
    if (!free_leaves_.empty()) {
        index = free_leaves_.back();
        free_leaves_.pop_back();
        leaves_[index] = Leaf{};
    } else {
        index = static_cast<u32>(leaves_.size());
        leaves_.emplace_back();
    }
    leaves_[index].live = true;
    return index;
}

u32 CullTree::allocateBranch() {
    u32 index = 0;
    if (!free_branches_.empty()) {
        index = free_branches_.back();
        free_branches_.pop_back();
        branches_[index] = Branch{};
    } else {
        index = static_cast<u32>(branches_.size());
        branches_.emplace_back();
    }
    branches_[index].live = true;
    return index;
}

void CullTree::freeLeaf(u32 leaf) {
    leaves_[leaf].live = false;
    free_leaves_.push_back(leaf);
}

void CullTree::freeBranch(u32 branch) {
    branches_[branch].live = false;
    free_branches_.push_back(branch);
}

geometry::AxisAlignedBound3d CullTree::nodeBox(u32 child) const {
    geometry::AxisAlignedBound3d box;
    if ((child & leaf_bit) != 0) {
        const Leaf &leaf = leaves_[child & ~leaf_bit];
        for (u32 lane = 0; lane < leaf.count; ++lane) {
            box.Union(laneBox(leaf.lanes, lane, leaf.origin));
        }
    } else {
        const Branch &branch = branches_[child];
        for (u32 lane = 0; lane < branch.count; ++lane) {
            box.Union(laneBox(branch.lanes, lane, branch.origin));
        }
    }
    return box;
}

u8 CullTree::nodeClasses(u32 child) const {
    u8 classes = 0;
    if ((child & leaf_bit) != 0) {
        const Leaf &leaf = leaves_[child & ~leaf_bit];
        for (u32 lane = 0; lane < leaf.count; ++lane) {
            classes |= leaf.lanes.classes[lane];
        }
    } else {
        const Branch &branch = branches_[child];
        for (u32 lane = 0; lane < branch.count; ++lane) {
            classes |= branch.lanes.classes[lane];
        }
    }
    return classes;
}

u32 &CullTree::parentOf(u32 child) {
    return (child & leaf_bit) != 0 ? leaves_[child & ~leaf_bit].parent : branches_[child].parent;
}

u32 &CullTree::slotOf(u32 child) {
    return (child & leaf_bit) != 0 ? leaves_[child & ~leaf_bit].slot : branches_[child].slot;
}

void CullTree::rewriteReach(u32 child) {
    if ((child & leaf_bit) != 0) {
        Leaf &leaf = leaves_[child & ~leaf_bit];
        leaf.reach = laneReach(leaf.lanes, leaf.count);
    } else {
        Branch &branch = branches_[child];
        branch.reach = laneReach(branch.lanes, branch.count);
    }
}

void CullTree::refitUp(u32 child) {
    rewriteReach(child);
    for (u32 parent = parentOf(child); parent != npos; child = parent, parent = parentOf(child)) {
        Branch &branch = branches_[parent];
        const u32 slot = slotOf(child);
        const Columns<branch_capacity> before = branch.lanes;
        writeLane(branch.lanes, slot, nodeBox(child), branch.origin, nodeClasses(child));
        const auto same = [&](const auto member) { return (before.*member)[slot] == (branch.lanes.*member)[slot]; };
        if (same(&Columns<branch_capacity>::min_x) && same(&Columns<branch_capacity>::min_y) &&
            same(&Columns<branch_capacity>::min_z) && same(&Columns<branch_capacity>::max_x) &&
            same(&Columns<branch_capacity>::max_y) && same(&Columns<branch_capacity>::max_z) &&
            same(&Columns<branch_capacity>::classes)) {
            return;
        }
        rewriteReach(parent);
    }
}

void CullTree::clear() {
    leaves_.clear();
    branches_.clear();
    free_leaves_.clear();
    free_branches_.clear();
    entries_.clear();
    root_ = npos;
    size_ = 0;
}

void CullTree::build(const std::vector<Entry> &entries) {
    clear();
    if (entries.empty()) {
        return;
    }
    std::vector<Entry> ordered = entries;
    u32 largest = 0;
    for (const Entry &entry : ordered) {
        largest = std::max(largest, entry.id);
    }
    entries_.resize(static_cast<usize>(largest) + 1);
    const auto leaves = static_cast<u32>((ordered.size() + leaf_capacity - 1) / leaf_capacity);
    root_ = buildNode(ordered, 0, leaves, leaves);
    size_ = static_cast<u32>(ordered.size());
}

/// Builds the subtree of leaves [first_leaf, first_leaf + leaf_count) of `total_leaves`, where leaf j holds the
/// entries from j * n / total_leaves, so every leaf holds n / total_leaves entries, rounded either way.
u32 CullTree::buildNode(std::vector<Entry> &entries, usize first_leaf, u32 leaf_count, u32 total_leaves) {
    const usize total = entries.size();
    const auto bound = [&](usize leaf) { return leaf * total / total_leaves; };
    const usize first = bound(first_leaf);
    const usize end = bound(first_leaf + leaf_count);
    geometry::AxisAlignedBound3d box;
    for (usize index = first; index < end; ++index) {
        box.Union(entries[index].bounds);
    }
    if (leaf_count == 1) {
        const u32 leaf = allocateLeaf();
        leaves_[leaf].origin = box.center();
        for (usize index = first; index < end; ++index) {
            placeInLeaf(leaf, entries[index]);
        }
        rewriteReach(leaf | leaf_bit);
        return leaf | leaf_bit;
    }
    // Bisects the leaves into up to `branch_capacity` groups, each time along the longest axis of the group's centers.
    std::vector<std::pair<usize, u32>> groups;
    const auto partition = [&](const auto &self, usize group_first, u32 group_count, u32 parts) -> void {
        if (parts == 1) {
            groups.emplace_back(group_first, group_count);
            return;
        }
        const u32 left_parts = parts / 2;
        const u32 left_count = group_count * left_parts / parts;
        const usize begin = bound(group_first);
        const usize middle = bound(group_first + left_count);
        const usize stop = bound(group_first + group_count);
        geometry::AxisAlignedBound3d centers;
        for (usize index = begin; index < stop; ++index) {
            centers.Union(entries[index].bounds.center());
        }
        Eigen::Index axis = 0;
        (centers.maxVertex() - centers.minVertex()).maxCoeff(&axis);
        std::nth_element(
            entries.begin() + static_cast<std::ptrdiff_t>(begin), entries.begin() + static_cast<std::ptrdiff_t>(middle),
            entries.begin() + static_cast<std::ptrdiff_t>(stop), [&](const Entry &left, const Entry &right) {
                return left.bounds.center()[axis] != right.bounds.center()[axis]
                           ? left.bounds.center()[axis] < right.bounds.center()[axis]
                           : left.id < right.id;
            });
        self(self, group_first, left_count, left_parts);
        self(self, group_first + left_count, group_count - left_count, parts - left_parts);
    };
    partition(partition, first_leaf, leaf_count, std::min(branch_capacity, leaf_count));
    std::vector<u32> children;
    children.reserve(groups.size());
    for (const auto &[group_first, group_count] : groups) {
        children.push_back(buildNode(entries, group_first, group_count, total_leaves));
    }
    const u32 branch = allocateBranch();
    branches_[branch].origin = box.center();
    for (const u32 child : children) {
        insertChild(branch, child);
    }
    return branch;
}

void CullTree::placeInLeaf(u32 leaf, const Entry &entry) {
    Leaf &target = leaves_[leaf];
    const u32 lane = target.count++;
    writeLane(target.lanes, lane, entry.bounds, target.origin, entry.classes);
    target.ids[lane] = entry.id;
    entries_[entry.id] = {leaf, lane, entry.bounds, entry.classes};
}

void CullTree::insert(const Entry &entry) {
    if (contains(entry.id)) {
        utils::raw_panic("a cull tree inserts an entry it holds");
    }
    if (entry.id >= entries_.size()) {
        entries_.resize(static_cast<usize>(entry.id) + 1);
    }
    ++size_;
    if (root_ == npos) {
        const u32 leaf = allocateLeaf();
        leaves_[leaf].origin = entry.bounds.center();
        placeInLeaf(leaf, entry);
        rewriteReach(leaf | leaf_bit);
        root_ = leaf | leaf_bit;
        return;
    }
    const u32 leaf = chooseLeaf(entry.bounds);
    if (leaves_[leaf].count < leaf_capacity) {
        placeInLeaf(leaf, entry);
        refitUp(leaf | leaf_bit);
    } else {
        splitLeaf(leaf, entry);
    }
}

u32 CullTree::chooseLeaf(const geometry::AxisAlignedBound3d &box) const {
    u32 node = root_;
    while ((node & leaf_bit) == 0) {
        const Branch &branch = branches_[node];
        u32 best = 0;
        f64 best_growth = infinity;
        f64 best_area = infinity;
        for (u32 lane = 0; lane < branch.count; ++lane) {
            geometry::AxisAlignedBound3d lane_box = laneBox(branch.lanes, lane, branch.origin);
            const f64 area = lane_box.surfaceArea();
            lane_box.Union(box);
            const f64 growth = lane_box.surfaceArea() - area;
            if (growth < best_growth || (growth == best_growth && area < best_area)) {
                best = lane;
                best_growth = growth;
                best_area = area;
            }
        }
        node = branch.children[best];
    }
    return node & ~leaf_bit;
}

void CullTree::splitLeaf(u32 leaf, const Entry &extra) {
    std::vector<Entry> members;
    members.reserve(leaf_capacity + 1);
    for (u32 lane = 0; lane < leaves_[leaf].count; ++lane) {
        const u32 id = leaves_[leaf].ids[lane];
        members.push_back({id, entries_[id].bounds, entries_[id].classes});
    }
    members.push_back(extra);
    std::vector<geometry::AxisAlignedBound3d> boxes;
    boxes.reserve(members.size());
    for (const Entry &member : members) {
        boxes.push_back(member.bounds);
    }
    const std::vector<bool> second = rstarSplit(boxes, min_leaf_entries);
    geometry::AxisAlignedBound3d first_box;
    geometry::AxisAlignedBound3d second_box;
    for (usize index = 0; index < members.size(); ++index) {
        (second[index] ? second_box : first_box).Union(boxes[index]);
    }
    const u32 sibling = allocateLeaf();
    Leaf &kept = leaves_[leaf];
    const u32 parent = kept.parent;
    const u32 slot = kept.slot;
    kept = Leaf{};
    kept.live = true;
    kept.parent = parent;
    kept.slot = slot;
    kept.origin = first_box.center();
    leaves_[sibling].origin = second_box.center();
    for (usize index = 0; index < members.size(); ++index) {
        placeInLeaf(second[index] ? sibling : leaf, members[index]);
    }
    refitUp(leaf | leaf_bit);
    rewriteReach(sibling | leaf_bit);
    attachSibling(leaf | leaf_bit, sibling | leaf_bit);
}

void CullTree::insertChild(u32 branch, u32 child) {
    Branch &target = branches_[branch];
    const u32 slot = target.count++;
    target.children[slot] = child;
    parentOf(child) = branch;
    slotOf(child) = slot;
    writeLane(branches_[branch].lanes, slot, nodeBox(child), branches_[branch].origin, nodeClasses(child));
    rewriteReach(branch);
}

void CullTree::attachSibling(u32 node, u32 sibling) {
    const u32 parent = parentOf(node);
    if (parent == npos) {
        geometry::AxisAlignedBound3d box = nodeBox(node);
        box.Union(nodeBox(sibling));
        const u32 root = allocateBranch();
        branches_[root].origin = box.center();
        insertChild(root, node);
        insertChild(root, sibling);
        root_ = root;
        return;
    }
    if (branches_[parent].count < branch_capacity) {
        insertChild(parent, sibling);
        refitUp(parent);
        return;
    }
    splitBranch(parent, sibling);
}

void CullTree::splitBranch(u32 branch, u32 extra) {
    std::vector<u32> members(branches_[branch].children.begin(),
                             branches_[branch].children.begin() + branches_[branch].count);
    members.push_back(extra);
    std::vector<geometry::AxisAlignedBound3d> boxes;
    boxes.reserve(members.size());
    for (const u32 member : members) {
        boxes.push_back(nodeBox(member));
    }
    const std::vector<bool> second = rstarSplit(boxes, min_branch_split);
    geometry::AxisAlignedBound3d first_box;
    geometry::AxisAlignedBound3d second_box;
    for (usize index = 0; index < members.size(); ++index) {
        (second[index] ? second_box : first_box).Union(boxes[index]);
    }
    const u32 sibling = allocateBranch();
    Branch &kept = branches_[branch];
    const u32 parent = kept.parent;
    const u32 slot = kept.slot;
    kept = Branch{};
    kept.live = true;
    kept.parent = parent;
    kept.slot = slot;
    kept.origin = first_box.center();
    branches_[sibling].origin = second_box.center();
    for (usize index = 0; index < members.size(); ++index) {
        insertChild(second[index] ? sibling : branch, members[index]);
    }
    refitUp(branch);
    attachSibling(branch, sibling);
}

void CullTree::removeLane(u32 leaf, u32 lane) {
    Leaf &target = leaves_[leaf];
    const u32 last = --target.count;
    if (lane != last) {
        for (auto *column : {&target.lanes.min_x, &target.lanes.min_y, &target.lanes.min_z, &target.lanes.max_x,
                             &target.lanes.max_y, &target.lanes.max_z}) {
            (*column)[lane] = (*column)[last];
        }
        target.lanes.classes[lane] = target.lanes.classes[last];
        target.ids[lane] = target.ids[last];
        entries_[target.ids[lane]].lane = lane;
    }
    target.lanes.classes[last] = 0;
}

void CullTree::removeChild(u32 branch, u32 slot) {
    Branch &target = branches_[branch];
    const u32 last = --target.count;
    if (slot != last) {
        for (auto *column : {&target.lanes.min_x, &target.lanes.min_y, &target.lanes.min_z, &target.lanes.max_x,
                             &target.lanes.max_y, &target.lanes.max_z}) {
            (*column)[slot] = (*column)[last];
        }
        target.lanes.classes[slot] = target.lanes.classes[last];
        target.children[slot] = target.children[last];
        slotOf(target.children[slot]) = slot;
    }
    target.lanes.classes[last] = 0;
    const u32 parent = target.parent;
    const u32 parent_slot = target.slot;
    if (target.count == 0) {
        freeBranch(branch);
        if (parent == npos) {
            root_ = npos;
        } else {
            removeChild(parent, parent_slot);
        }
        return;
    }
    if (target.count == 1) {
        // A branch of one child gives its place to the child, so branches keep at least two.
        const u32 child = target.children[0];
        freeBranch(branch);
        parentOf(child) = parent;
        slotOf(child) = parent_slot;
        if (parent == npos) {
            root_ = child;
            rewriteReach(child);
        } else {
            branches_[parent].children[parent_slot] = child;
            refitUp(child);
        }
        return;
    }
    refitUp(branch);
}

void CullTree::remove(u32 id) {
    if (!contains(id)) {
        utils::raw_panic("a cull tree removes an entry it does not hold");
    }
    const u32 leaf = entries_[id].leaf;
    removeLane(leaf, entries_[id].lane);
    entries_[id].leaf = npos;
    --size_;
    Leaf &target = leaves_[leaf];
    if (target.parent == npos) {
        if (target.count == 0) {
            freeLeaf(leaf);
            root_ = npos;
        } else {
            rewriteReach(leaf | leaf_bit);
        }
        return;
    }
    if (target.count >= min_leaf_entries) {
        refitUp(leaf | leaf_bit);
        return;
    }
    // The leaf dissolves, and its remaining entries go back in through the root.
    std::vector<Entry> orphans;
    orphans.reserve(target.count);
    for (u32 lane = 0; lane < target.count; ++lane) {
        const u32 orphan = target.ids[lane];
        orphans.push_back({orphan, entries_[orphan].bounds, entries_[orphan].classes});
        entries_[orphan].leaf = npos;
    }
    size_ -= static_cast<u32>(orphans.size());
    const u32 parent = target.parent;
    const u32 slot = target.slot;
    freeLeaf(leaf);
    removeChild(parent, slot);
    for (const Entry &orphan : orphans) {
        insert(orphan);
    }
}

void CullTree::move(u32 id, const geometry::AxisAlignedBound3d &bounds) {
    if (!contains(id)) {
        utils::raw_panic("a cull tree moves an entry it does not hold");
    }
    const Location location = entries_[id];
    Leaf &leaf = leaves_[location.leaf];
    writeLane(leaf.lanes, location.lane, bounds, leaf.origin, location.classes);
    entries_[id].bounds = bounds;
    for (const auto *column : {&leaf.lanes.min_x, &leaf.lanes.min_y, &leaf.lanes.min_z, &leaf.lanes.max_x,
                               &leaf.lanes.max_y, &leaf.lanes.max_z}) {
        leaf.reach = std::max(leaf.reach, std::abs((*column)[location.lane]));
    }
    if (leaf.parent == npos) {
        return;
    }
    // A move inside the parent lane leaves the ancestors bounding the leaf, if no longer tightly: lanes only stay
    // loose up to a box they once fit exactly, since a move past one refits it.
    const Branch &parent = branches_[leaf.parent];
    const geometry::AxisAlignedBound3d bound = laneBox(parent.lanes, leaf.slot, parent.origin);
    const geometry::AxisAlignedBound3d lane = laneBox(leaf.lanes, location.lane, leaf.origin);
    if ((lane.minVertex().array() >= bound.minVertex().array()).all() &&
        (lane.maxVertex().array() <= bound.maxVertex().array()).all()) {
        return;
    }
    geometry::AxisAlignedBound3d grown = bound;
    grown.Union(lane);
    if (grown.surfaceArea() > 1.25 * bound.surfaceArea()) {
        remove(id);
        insert({id, bounds, location.classes});
        return;
    }
    refitUp(location.leaf | leaf_bit);
}

void CullTree::setClasses(u32 id, u8 classes) {
    if (!contains(id)) {
        utils::raw_panic("a cull tree reclassifies an entry it does not hold");
    }
    Location &location = entries_[id];
    location.classes = classes;
    leaves_[location.leaf].lanes.classes[location.lane] = classes;
    refitUp(location.leaf | leaf_bit);
}

Result<CullStats, std::string> CullTree::cull(const std::vector<CullVolume> &volumes, CullLists &visible) const {
    if (volumes.size() > max_cull_volumes) {
        return Err("a cull tests at most " + std::to_string(max_cull_volumes) + " volumes");
    }
    CullStats stats;
    if (root_ == npos) {
        return Ok(stats);
    }
    Walk state;
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if (volumes[volume].classes != 0) {
            state.active |= static_cast<u8>(1U << volume);
            state.planes[volume] = 0x3F;
        }
    }
    walk(root_, state, volumes, visible, stats);
    return Ok(stats);
}

Result<CullStats, std::string> CullTree::cullFlat(const std::vector<CullVolume> &volumes, CullLists &visible) const {
    if (volumes.size() > max_cull_volumes) {
        return Err("a cull tests at most " + std::to_string(max_cull_volumes) + " volumes");
    }
    CullStats stats;
    Walk state;
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if (volumes[volume].classes != 0) {
            state.active |= static_cast<u8>(1U << volume);
            state.planes[volume] = 0x3F;
        }
    }
    for (const Leaf &leaf : leaves_) {
        if (leaf.live) {
            testLeaf(leaf, state, volumes, visible, stats);
        }
    }
    return Ok(stats);
}

void CullTree::walk(u32 node, Walk &state, const std::vector<CullVolume> &volumes, CullLists &visible,
                    CullStats &stats) const {
    if ((node & leaf_bit) != 0) {
        testLeaf(leaves_[node & ~leaf_bit], state, volumes, visible, stats);
        return;
    }
    u8 inside = 0;
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if ((state.active & (1U << volume)) != 0 && state.planes[volume] == 0) {
            inside |= static_cast<u8>(1U << volume);
        }
    }
    if (inside != 0) {
        accept(node, inside, volumes, visible, stats);
        state.active &= static_cast<u8>(~inside);
        if (state.active == 0) {
            return;
        }
    }
    const Branch &branch = branches_[node];
    std::array<Walk, branch_capacity> children{};
    for (u32 lane = 0; lane < branch.count; ++lane) {
        children[lane].active = state.active & volumesOf(branch.lanes.classes[lane], volumes);
        children[lane].planes = state.planes;
    }
    std::array<f32, branch_capacity> far{};
    std::array<f32, branch_capacity> near{};
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if ((state.active & (1U << volume)) == 0) {
            continue;
        }
        for (usize plane = 0; plane < 6; ++plane) {
            if ((state.planes[volume] & (1U << plane)) == 0) {
                continue;
            }
            const NodePlane moved = nodePlane(volumes[volume], plane, branch.origin, branch.reach);
            cornerDistances(moved, branch.lanes.min_x, branch.lanes.min_y, branch.lanes.min_z, branch.lanes.max_x,
                            branch.lanes.max_y, branch.lanes.max_z, far, near);
            stats.branch_lanes_tested += branch.count;
            for (u32 lane = 0; lane < branch.count; ++lane) {
                if (far[lane] < -moved.margin) {
                    children[lane].active &= static_cast<u8>(~(1U << volume));
                } else if (near[lane] >= moved.margin) {
                    children[lane].planes[volume] &= static_cast<u8>(~(1U << plane));
                }
            }
        }
    }
    for (u32 lane = 0; lane < branch.count; ++lane) {
        if (children[lane].active != 0) {
            walk(branch.children[lane], children[lane], volumes, visible, stats);
        }
    }
}

void CullTree::accept(u32 node, u8 volumes_mask, const std::vector<CullVolume> &volumes, CullLists &visible,
                      CullStats &stats) const {
    if ((node & leaf_bit) != 0) {
        const Leaf &leaf = leaves_[node & ~leaf_bit];
        for (usize volume = 0; volume < volumes.size(); ++volume) {
            if ((volumes_mask & (1U << volume)) == 0) {
                continue;
            }
            for (u32 lane = 0; lane < leaf.count; ++lane) {
                if ((leaf.lanes.classes[lane] & volumes[volume].classes) != 0) {
                    visible[volume].push_back(leaf.ids[lane]);
                    ++stats.entries_accepted;
                }
            }
        }
        return;
    }
    const Branch &branch = branches_[node];
    for (u32 lane = 0; lane < branch.count; ++lane) {
        const u8 mask = volumes_mask & volumesOf(branch.lanes.classes[lane], volumes);
        if (mask != 0) {
            accept(branch.children[lane], mask, volumes, visible, stats);
        }
    }
}

void CullTree::testLeaf(const Leaf &leaf, const Walk &state, const std::vector<CullVolume> &volumes, CullLists &visible,
                        CullStats &stats) const {
    std::array<f32, leaf_capacity> far{};
    std::array<f32, leaf_capacity> near{};
    std::array<u8, leaf_capacity> keep{};
    for (usize volume = 0; volume < volumes.size(); ++volume) {
        if ((state.active & (1U << volume)) == 0) {
            continue;
        }
        const u8 classes = volumes[volume].classes;
        for (u32 lane = 0; lane < leaf_capacity; ++lane) {
            keep[lane] = static_cast<u8>((leaf.lanes.classes[lane] & classes) != 0);
        }
        for (usize plane = 0; plane < 6; ++plane) {
            if ((state.planes[volume] & (1U << plane)) == 0) {
                continue;
            }
            const NodePlane moved = nodePlane(volumes[volume], plane, leaf.origin, leaf.reach);
            cornerDistances(moved, leaf.lanes.min_x, leaf.lanes.min_y, leaf.lanes.min_z, leaf.lanes.max_x,
                            leaf.lanes.max_y, leaf.lanes.max_z, far, near);
            stats.leaf_lanes_tested += leaf.count;
            for (u32 lane = 0; lane < leaf_capacity; ++lane) {
                keep[lane] &= static_cast<u8>(far[lane] >= -moved.margin);
            }
        }
        if (state.planes[volume] == 0) {
            stats.entries_accepted += static_cast<u64>(std::count(keep.begin(), keep.begin() + leaf.count, 1));
        }
        for (u32 lane = 0; lane < leaf.count; ++lane) {
            if (keep[lane] != 0) {
                visible[volume].push_back(leaf.ids[lane]);
            }
        }
    }
}

Result<Unit, std::string> CullTree::validateNode(u32 node, u32 parent, u32 slot, u32 &entries, u32 &nodes) const {
    ++nodes;
    const auto contains_box = [](const geometry::AxisAlignedBound3d &outer, const geometry::AxisAlignedBound3d &inner) {
        const auto tolerance = [](f64 value) { return 1.0e-9 * (1.0 + std::abs(value)); };
        for (Eigen::Index axis = 0; axis < 3; ++axis) {
            if (inner.minVertex()[axis] < outer.minVertex()[axis] - tolerance(outer.minVertex()[axis]) ||
                inner.maxVertex()[axis] > outer.maxVertex()[axis] + tolerance(outer.maxVertex()[axis])) {
                return false;
            }
        }
        return true;
    };
    if ((node & leaf_bit) != 0) {
        const u32 index = node & ~leaf_bit;
        if (index >= leaves_.size() || !leaves_[index].live) {
            return Err("cull tree references a leaf that is not live");
        }
        const Leaf &leaf = leaves_[index];
        if (leaf.parent != parent || (parent != npos && leaf.slot != slot)) {
            return Err("cull tree leaf must name the branch lane holding it");
        }
        if (leaf.count > leaf_capacity || leaf.count == 0 || (parent != npos && leaf.count < min_leaf_entries)) {
            return Err("cull tree leaves must hold between " + std::to_string(min_leaf_entries) + " and " +
                       std::to_string(leaf_capacity) + " entries, the root at least one");
        }
        for (u32 lane = 0; lane < leaf_capacity; ++lane) {
            if (lane >= leaf.count) {
                if (leaf.lanes.classes[lane] != 0) {
                    return Err("cull tree leaf lanes past its count must have no classes");
                }
                continue;
            }
            const u32 id = leaf.ids[lane];
            if (id >= entries_.size() || entries_[id].leaf != index || entries_[id].lane != lane ||
                entries_[id].classes != leaf.lanes.classes[lane]) {
                return Err("cull tree entry locations must match the leaf lanes holding them");
            }
            if (!contains_box(laneBox(leaf.lanes, lane, leaf.origin), entries_[id].bounds)) {
                return Err("cull tree leaf lane must contain its entry's bounds");
            }
        }
        if (leaf.reach < laneReach(leaf.lanes, leaf.count)) {
            return Err("cull tree leaf reach must bound its lane coordinates");
        }
        entries += leaf.count;
        return Ok(unit);
    }
    if (node >= branches_.size() || !branches_[node].live) {
        return Err("cull tree references a branch that is not live");
    }
    const Branch &branch = branches_[node];
    if (branch.parent != parent || (parent != npos && branch.slot != slot)) {
        return Err("cull tree branch must name the branch lane holding it");
    }
    if (branch.count < 2 || branch.count > branch_capacity) {
        return Err("cull tree branches must have between 2 and " + std::to_string(branch_capacity) + " children");
    }
    for (u32 lane = 0; lane < branch_capacity; ++lane) {
        if (lane >= branch.count) {
            if (branch.lanes.classes[lane] != 0) {
                return Err("cull tree branch lanes past its count must have no classes");
            }
            continue;
        }
        const u32 child = branch.children[lane];
        auto valid = validateNode(child, node, lane, entries, nodes);
        if (!valid) {
            return valid;
        }
        if (!contains_box(laneBox(branch.lanes, lane, branch.origin), nodeBox(child)) ||
            branch.lanes.classes[lane] != nodeClasses(child)) {
            return Err("cull tree branch lane must bound its child and hold the union of its classes");
        }
    }
    if (branch.reach < laneReach(branch.lanes, branch.count)) {
        return Err("cull tree branch reach must bound its lane coordinates");
    }
    return Ok(unit);
}

Result<Unit, std::string> CullTree::validate() const {
    const auto located =
        std::count_if(entries_.begin(), entries_.end(), [](const Location &entry) { return entry.leaf != npos; });
    if (static_cast<u32>(located) != size_) {
        return Err("cull tree size must count the located entries");
    }
    const auto live_leaves = std::count_if(leaves_.begin(), leaves_.end(), [](const Leaf &leaf) { return leaf.live; });
    const auto live_branches =
        std::count_if(branches_.begin(), branches_.end(), [](const Branch &branch) { return branch.live; });
    if (static_cast<usize>(live_leaves) + free_leaves_.size() != leaves_.size() ||
        static_cast<usize>(live_branches) + free_branches_.size() != branches_.size()) {
        return Err("cull tree nodes must be live or free");
    }
    u32 entries = 0;
    u32 nodes = 0;
    if (root_ != npos) {
        auto valid = validateNode(root_, npos, 0, entries, nodes);
        if (!valid) {
            return valid;
        }
    }
    if (entries != size_) {
        return Err("every cull tree entry must lie in exactly one reachable leaf");
    }
    if (static_cast<usize>(live_leaves + live_branches) != nodes) {
        return Err("every live cull tree node must be reachable from the root");
    }
    return Ok(unit);
}

} // namespace vernon::render
