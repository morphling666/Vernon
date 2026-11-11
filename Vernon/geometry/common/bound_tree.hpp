#ifndef VERNON_GEOMETRY_COMMON_BOUND_TREE_HPP
#define VERNON_GEOMETRY_COMMON_BOUND_TREE_HPP

#include "geometry/common/bound.hpp"
#include "utils/result.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief A static bounding volume hierarchy over items numbered by their index in the bounds it is built from:
/// binary, split by the surface area heuristic over binned centroids, stored depth first so a node's first child
/// follows it. See specs/geometry/design.md, "Bound tree".
template <typename T, int DIM> class BoundTree {
public:
    using Bound = AxisAlignedBound<T, DIM>;
    static constexpr u32 max_leaf_items = 4;

    BoundTree() = default;
    explicit BoundTree(const std::vector<Bound> &bounds) : bounds_(bounds) {
        items_.resize(bounds.size());
        std::iota(items_.begin(), items_.end(), 0U);
        if (!bounds.empty()) {
            nodes_.reserve(2 * bounds.size());
            build(0, static_cast<u32>(bounds.size()), 0);
        }
    }

    usize size() const { return items_.size(); }
    bool empty() const { return items_.empty(); }
    const Bound &bound(u32 item) const { return bounds_[item]; }
    /// \brief the bound of every item; empty for an empty tree
    Bound root() const { return nodes_.empty() ? Bound() : nodes_[0].bound; }

    /// \brief calls `visit(item)` for every item whose bound meets `box`, boundaries included
    template <typename Visit> void query(const Bound &box, Visit &&visit) const {
        if (nodes_.empty()) {
            return;
        }
        std::array<u32, max_depth + 1> stack{};
        usize top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node &node = nodes_[stack[--top]];
            if (!overlaps(node.bound, box)) {
                continue;
            }
            if (node.count > 0) {
                for (u32 i = node.start; i < node.start + node.count; ++i) {
                    if (overlaps(bounds_[items_[i]], box)) {
                        visit(items_[i]);
                    }
                }
                continue;
            }
            const u32 first = static_cast<u32>(&node - nodes_.data()) + 1;
            stack[top++] = node.start;
            stack[top++] = first;
        }
    }

    /// \brief The least `distance(item)` over every item, infinite for an empty tree. `distance` returns a squared
    /// distance from `point` no less than the squared distance from `point` to the item's bound, which lets a node
    /// farther than the best found be skipped.
    template <typename Distance> T nearest(const Eigen::Vector<T, DIM> &point, Distance &&distance) const {
        T best = std::numeric_limits<T>::infinity();
        if (nodes_.empty()) {
            return best;
        }
        std::array<u32, max_depth + 1> stack{};
        usize top = 0;
        stack[top++] = 0;
        while (top > 0) {
            const Node &node = nodes_[stack[--top]];
            if (squaredDistance(node.bound, point) >= best) {
                continue;
            }
            if (node.count > 0) {
                for (u32 i = node.start; i < node.start + node.count; ++i) {
                    best = std::min(best, static_cast<T>(distance(items_[i])));
                }
                continue;
            }
            const u32 first = static_cast<u32>(&node - nodes_.data()) + 1;
            const bool second_nearer =
                squaredDistance(nodes_[node.start].bound, point) < squaredDistance(nodes_[first].bound, point);
            stack[top++] = second_nearer ? first : node.start;
            stack[top++] = second_nearer ? node.start : first;
        }
        return best;
    }

    /// \brief Every item lies in exactly one leaf of at most `max_leaf_items`, each node's bound holds its children's,
    /// and a branch's second child follows its first child's subtree.
    Result<Unit, std::string> validate() const {
        if (nodes_.empty()) {
            return items_.empty() ? Result<Unit, std::string>(Ok(unit))
                                  : Result<Unit, std::string>(Err(std::string("a bound tree lost its nodes")));
        }
        std::vector<u8> seen(items_.size(), 0);
        u32 next = 0;
        if (auto valid = validateNode(0, seen, next); !valid) {
            return valid;
        }
        if (next != nodes_.size()) {
            return Err(std::string("a bound tree has unreachable nodes"));
        }
        if (std::find(seen.begin(), seen.end(), 0) != seen.end()) {
            return Err(std::string("a bound tree misses an item"));
        }
        return Ok(unit);
    }

private:
    /// A leaf has `count` items from `items_[start]`; a branch has count 0, its first child next to it and its second
    /// child at `start`.
    struct Node {
        Bound bound;
        u32 start{0};
        u32 count{0};
    };

    static constexpr int bins = 12;
    /// past this depth splits halve by index, which bounds the depth and so the query stack
    static constexpr u32 sah_depth = 64;
    static constexpr u32 max_depth = sah_depth + 33;

    static bool overlaps(const Bound &a, const Bound &b) {
        return (a.minVertex().array() <= b.maxVertex().array()).all() &&
               (b.minVertex().array() <= a.maxVertex().array()).all();
    }

    static T squaredDistance(const Bound &bound, const Eigen::Vector<T, DIM> &point) {
        const Eigen::Vector<T, DIM> clamped = point.cwiseMax(bound.minVertex()).cwiseMin(bound.maxVertex());
        return (point - clamped).squaredNorm();
    }

    /// \brief the node over items_[first, last), returning its index
    u32 build(u32 first, u32 last, u32 depth) {
        const u32 index = static_cast<u32>(nodes_.size());
        nodes_.emplace_back();
        Bound bound;
        Bound centroids;
        for (u32 i = first; i < last; ++i) {
            bound.Union(bounds_[items_[i]]);
            centroids.Union(bounds_[items_[i]].center());
        }
        nodes_[index].bound = bound;
        const u32 count = last - first;
        if (count <= max_leaf_items) {
            nodes_[index].start = first;
            nodes_[index].count = count;
            return index;
        }
        const u32 middle = depth < sah_depth ? split(first, last, centroids) : first + ((last - first) / 2);
        build(first, middle, depth + 1);
        const u32 second = build(middle, last, depth + 1);
        nodes_[index].start = second;
        return index;
    }

    /// \brief Partitions items_[first, last) at the cheapest binned surface-area split along the centroids' longest
    /// axis; halves by index when the centroids coincide or no split is cheaper than another.
    u32 split(u32 first, u32 last, const Bound &centroids) {
        const int axis = centroids.longestDim();
        const T low = centroids.minVertex()(axis);
        const T extent = centroids.length(axis);
        const u32 half = first + ((last - first) / 2);
        if (!(extent > 0)) {
            return half;
        }
        const auto binOf = [&](u32 item) {
            const T offset = (bounds_[item].center()(axis) - low) / extent;
            return std::min(bins - 1, static_cast<int>(offset * bins));
        };
        std::array<Bound, bins> bin_bounds;
        std::array<u32, bins> bin_counts{};
        for (u32 i = first; i < last; ++i) {
            const int bin = binOf(items_[i]);
            bin_bounds[bin].Union(bounds_[items_[i]]);
            ++bin_counts[bin];
        }
        std::array<T, bins - 1> left_cost{};
        Bound left;
        u32 left_count = 0;
        for (int b = 0; b < bins - 1; ++b) {
            left.Union(bin_bounds[b]);
            left_count += bin_counts[b];
            left_cost[b] = left_count > 0 ? left.surfaceArea() * static_cast<T>(left_count) : 0;
        }
        Bound right;
        u32 right_count = 0;
        int best = -1;
        T best_cost = std::numeric_limits<T>::max();
        for (int b = bins - 1; b > 0; --b) {
            right.Union(bin_bounds[b]);
            right_count += bin_counts[b];
            const T cost = left_cost[b - 1] + (right.surfaceArea() * static_cast<T>(right_count));
            if (right_count < last - first && right_count > 0 && cost < best_cost) {
                best_cost = cost;
                best = b;
            }
        }
        if (best < 0) {
            return half;
        }
        const auto middle =
            std::partition(items_.begin() + first, items_.begin() + last, [&](u32 item) { return binOf(item) < best; });
        return static_cast<u32>(middle - items_.begin());
    }

    Result<Unit, std::string> validateNode(u32 index, std::vector<u8> &seen, u32 &next) const {
        if (index != next || index >= nodes_.size()) {
            return Err(std::string("a bound tree's nodes are not depth first"));
        }
        ++next;
        const Node &node = nodes_[index];
        if (node.count > 0) {
            if (node.count > max_leaf_items || node.start + node.count > items_.size()) {
                return Err(std::string("a bound tree leaf holds too many items"));
            }
            for (u32 i = node.start; i < node.start + node.count; ++i) {
                if (seen[items_[i]]++ != 0) {
                    return Err(std::string("a bound tree holds an item twice"));
                }
                if (!node.bound.contains(bounds_[items_[i]])) {
                    return Err(std::string("a bound tree leaf does not bound its items"));
                }
            }
            return Ok(unit);
        }
        const u32 first = index + 1;
        if (auto valid = validateNode(first, seen, next); !valid) {
            return valid;
        }
        if (node.start != next) {
            return Err(std::string("a bound tree branch's second child is misplaced"));
        }
        if (auto valid = validateNode(node.start, seen, next); !valid) {
            return valid;
        }
        if (!node.bound.contains(nodes_[first].bound) || !node.bound.contains(nodes_[node.start].bound)) {
            return Err(std::string("a bound tree branch does not bound its children"));
        }
        return Ok(unit);
    }

    std::vector<Bound> bounds_;
    std::vector<u32> items_;
    std::vector<Node> nodes_;
};

template <typename T> using BoundTree3 = BoundTree<T, 3>;
using BoundTree3f = BoundTree3<float>;
using BoundTree3d = BoundTree3<double>;

} // namespace vernon::geometry

#endif
