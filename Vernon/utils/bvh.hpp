#ifndef VERNON_UTILS_BVH_HPP
#define VERNON_UTILS_BVH_HPP

#include "geometry/common/bound.hpp"
#include "geometry/common/frustum.hpp"
#include "utils/parallel.h"
#include "utils/task_graph.h"
#include "utils/utils.h"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <unordered_map>
#include <vector>

namespace vernon::utils {

using BVHPrimHandle = void *;

struct BVHPrimitive {
    BVHPrimHandle handle{nullptr};
    Eigen::Vector3f centroid;
    geometry::AxisAlignedBound3f aabb;
    geometry::RayIntersectFunction ray_intersection;
    geometry::RegionSelectFunction region_selection;
};

struct MortonCode {
    MortonCode() = default;
    MortonCode(const Eigen::Vector3f &v) { encodeMorton3(v); }
    uint32_t leftShift3(uint32_t x) {
        if (x == (1 << 10))
            --x;
        x = (x | (x << 16)) & 0b00000011000000000000000011111111;
        x = (x | (x << 8)) & 0b00000011000000001111000000001111;
        x = (x | (x << 4)) & 0b00000011000011000011000011000011;
        x = (x | (x << 2)) & 0b00001001001001001001001001001001;
        return x;
    }
    void encodeMorton3(const Eigen::Vector3f &v) {
        morton_code = (leftShift3(v.z()) << 2) | (leftShift3(v.y()) << 1) | leftShift3(v.x());
    }
    uint32_t morton_code{0};
    BVHPrimitive *prim{nullptr};
};

enum class BVHNodeType : uint8_t { LeafNode, InteriorNode };

struct BVHNode {
    BVHNode(BVHNodeType type = BVHNodeType::LeafNode) : node_type(type) {}
    BVHNode(int offset, geometry::AxisAlignedBound3f b, size_t n, BVHNodeType type = BVHNodeType::LeafNode)
        : first_primitive_offset(offset), primitive_size(n), node_type(type), box(std::move(b)) {}

    void initLeaf(int offset, size_t prims, geometry::AxisAlignedBound3f b) {
        first_primitive_offset = offset;
        primitive_size = prims;
        box = std::move(b);
        node_type = BVHNodeType::LeafNode;
    }
    void initInterior(int axis, BVHNode *l, BVHNode *r) {
        split_axis = axis;
        left = l;
        right = r;
        primitive_size = 0;
        box = geometry::AxisAlignedBound3f();
        if (l != nullptr) {
            left->parent = this;
            box.Union(l->box);
            primitive_size += l->primitive_size;
            first_primitive_offset = l->first_primitive_offset;
        }
        if (r != nullptr) {
            right->parent = this;
            box.Union(r->box);
            primitive_size += r->primitive_size;
            if (l == nullptr) {
                first_primitive_offset = r->first_primitive_offset;
            }
        }
        node_type = BVHNodeType::InteriorNode;
    }
    int first_primitive_offset{0};
    size_t primitive_size{0};
    BVHNodeType node_type{BVHNodeType::LeafNode};
    BVHNode *parent{nullptr};
    BVHNode *left{nullptr};
    BVHNode *right{nullptr};
    geometry::AxisAlignedBound3f box;
    // valid when node is INTERIOR_NODE
    int split_axis{-1};
};

struct LinearBVHNode {
    geometry::AxisAlignedBound3f bounds;
    union {
        int primitive_offset;    // leaf
        int second_child_offset; // interior
    };
    uint16_t primitive_size; // 0 -> interior node
    uint8_t axis;            // interior node: xyz
    uint8_t pad[1];          // ensure 32 byte total size
    BVHNodeType node_type;
};

struct BVHTreelet {
    int start_index;
    int primitive_size;
    BVHNode *nodes;
};

class BVHTree {
public:
    enum BVHSplitMethod : uint8_t { HLBVH, MIDDLE };
    BVHTree(int max_prim_size = 1) : max_prim_size_(max_prim_size) {}
    template <typename Iterator, typename GetBVHPrimitiveFunc>
    BVHTree(Iterator begin, Iterator end, GetBVHPrimitiveFunc &&get_bvh_primitive, BVHSplitMethod method = MIDDLE,
            int max_prim_size = 1)
        : split_method_(method), max_prim_size_(max_prim_size) {
        // "build BVHPrimtive from Iterator"
        for (auto it = begin; it != end; ++it) {
            BVHPrimitive prim = std::forward<GetBVHPrimitiveFunc>(get_bvh_primitive)(it);
            if (prim.handle != nullptr) {
                // skip invalid node
                primitives_.emplace_back(std::move(prim));
            }
        }
        buildBVHTree();
    }
    BVHTree(const BVHTree &tree) { *this = tree; }
    BVHTree(BVHTree &&tree) noexcept { *this = std::move(tree); }
    BVHTree &operator=(const BVHTree &tree) {
        // wait rebuild finish first
        waitRebuild();
        tree.waitRebuild();
        max_prim_size_ = tree.max_prim_size_;
        split_method_ = tree.split_method_;
        primitives_ = tree.primitives_;
        action_queue_ = tree.action_queue_;
        buildBVHTree();
        return *this;
    }
    BVHTree &operator=(BVHTree &&tree) noexcept {
        // wait rebuild finish first
        waitRebuild();
        tree.waitRebuild();
        deleteNode(root_);
        max_prim_size_ = tree.max_prim_size_;
        split_method_ = tree.split_method_;
        root_ = tree.root_;
        action_queue_ = std::move(tree.action_queue_);
        leaf_map_ = std::move(tree.leaf_map_);
        primitives_ = std::move(tree.primitives_);
        total_nodes_ = tree.total_nodes_;
        // make moved tree do not delete node when dtor
        tree.root_ = nullptr;
        return *this;
    }

    /// \brief get top-level boundbox
    geometry::AxisAlignedBound3f getRootBoundBox() const {
        std::lock_guard<std::mutex> lk(tree_mutex_);
        if (root_ == nullptr) {
            Eigen::Vector3f vert(0.0, 0.0, 0.0);
            return geometry::AxisAlignedBound3f(vert, vert);
        }
        return root_->box;
    }
    template <typename Iterator, typename GetBVHPrimitiveFunc>
    void buildBVHTree(Iterator begin, Iterator end, GetBVHPrimitiveFunc &&get_bvh_primitive,
                      BVHSplitMethod method = MIDDLE, int max_prim_size = 1) {
        clear();
        max_prim_size_ = max_prim_size;
        split_method_ = method;
        // "build BVHPrimtive from Iterator"
        for (auto it = begin; it != end; ++it) {
            BVHPrimitive prim = std::forward<GetBVHPrimitiveFunc>(get_bvh_primitive)(it);
            if (prim.handle != nullptr) {
                // skip invalid node
                primitives_.emplace_back(std::move(prim));
            }
        }
        buildBVHTree();
    }
    /// \brief check bvh if it is been built
    bool empty() const {
        std::lock_guard<std::mutex> lk(tree_mutex_);
        return root_ == nullptr;
    }
    /// \brief refit bvh when some node update(translate/rotate/scale or deform) O(logn)
    void refitOne(const BVHPrimitive &prim) {
        // tryRebuild([this, prim]() { refitImpl(prim); });
        // when new_bvh is sustitute origin one, wait lock
        std::lock_guard<std::mutex> lk(tree_mutex_);
        refitImpl(prim);
    }
    /// \brief insert primitve runtime, incrementally update bvh
    void insert(const BVHPrimitive &prim) {
        tryRebuild([this, prim]() { insertImpl(prim); });
        std::lock_guard<std::mutex> lk(tree_mutex_);
        insertImpl(prim);
    }
    /// \brief erase primitve runtime, incrementally update bvh
    void erase(BVHPrimHandle handle) {
        tryRebuild([this, handle]() { eraseImpl(handle); });
        std::lock_guard<std::mutex> lk(tree_mutex_);
        eraseImpl(handle);
    }
    /// \brief rayInersection to get object/face/edge/vertex level information
    template <typename IntersectionType>
    void rayIntersect(const geometry::Ray3f &ray, IntersectionType &intersection) const {
        static_assert(std::is_base_of_v<geometry::RayIntersectionf, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        std::lock_guard<std::mutex> lk(tree_mutex_);
        rayIntersection(root_, ray, intersection);
    }
    /// \brief regionSelect to get object/face/edge/vertex level information
    template <typename RelationType>
    void regionSelect(const geometry::Frustum3f &region, RelationType &relations,
                      std::function<bool(geometry::ShapeRelation)> filter) const {
        std::lock_guard<std::mutex> lk(tree_mutex_);
        regionSelection(root_, region, relations, filter);
    }
    /// \brief traverse tree node and provide customized callback
    void traverse(const std::function<void(const BVHNode &)> &callback) const {
        std::lock_guard<std::mutex> lk(tree_mutex_);
        traverse(root_, callback);
    }
    /// \brief print tree for debug info
    void printTree() const {
        traverse([](const BVHNode &node) {
            std::cout << "node type=" << static_cast<int>(node.node_type) << "node aabb=" << node.box.minVertex()
                      << ", " << node.box.maxVertex() << std::endl;
        });
    }
    /// \brief cleanup tree
    void clear() {
        waitRebuild();
        std::lock_guard<std::mutex> lk(tree_mutex_);
        dirty_count_ = 0;
        primitives_.clear();
        leaf_map_.clear();
        total_nodes_ = 0;
        deleteNode(root_);
        root_ = nullptr;
    }
    ~BVHTree() { clear(); }

private:
    void waitRebuild() const {
        if (handle_ != -1) {
            TaskGraphManager::complete(handle_);
        }
    }
    void buildBVHTree() {
        int prim_size = primitives_.size();
        std::vector<BVHPrimitive> ordered_prim(prim_size);
        if (split_method_ == MIDDLE) {
            int ordered_prim_offset = 0;
            root_ = recursiveBuildBVHTree(0, prim_size, ordered_prim, ordered_prim_offset);
        } else {
            root_ = buildHLBVHTree(ordered_prim);
        }
        primitives_ = std::move(ordered_prim);
        // std::swap(primitives_, ordered_prim);
        /*nodes.resize(total_nodes, LinearBVHNode());
        int offset = 0;
        flattenBVHTree(root, offset);*/
    }
    /// \brief rebuild bvh tree when rebuild condition match
    void tryRebuild(std::function<void()> action) {
        if (!in_rebuild_.load(std::memory_order_acquire)) {
            if (triggerRebuild()) {
                in_rebuild_.store(true, std::memory_order_release);
                action_queue_.push(std::move(action));
                std::vector<BVHPrimitive> prim_snapshot = primitives_;
                handle_ = TaskGraphManager::createTask(
                    ExecThreadKind::WorkerThread, [this, prim_snapshot = std::move(prim_snapshot)]() {
                        BVHTree new_bvh(
                            prim_snapshot.begin(), prim_snapshot.end(), [](auto iter) { return *iter; }, split_method_);
                        // prevent
                        std::lock_guard<std::mutex> lk(tree_mutex_);
                        deleteNode(root_);
                        max_prim_size_ = new_bvh.max_prim_size_;
                        split_method_ = new_bvh.split_method_;
                        root_ = new_bvh.root_;
                        leaf_map_ = std::move(new_bvh.leaf_map_);
                        total_nodes_ = new_bvh.total_nodes_;
                        primitives_ = std::move(new_bvh.primitives_);
                        // make moved tree do not delete node when dtor
                        new_bvh.root_ = nullptr;
                        // catchup actions
                        while (!action_queue_.empty()) {
                            // catchup
                            action_queue_.front()();
                            action_queue_.pop();
                        }
                        dirty_count_ = 0;
                        in_rebuild_.store(false, std::memory_order_release);
                    });
            }
        } else {
            // in rebuild push action to queue
            action_queue_.push(std::move(action));
        }
    }
    void refitImpl(const BVHPrimitive &prim) {
        if (leaf_map_.count(prim.handle)) {
            // not trigger, directly refit
            BVHNode *node = leaf_map_[prim.handle];
            size_t index = 0;
            geometry::AxisAlignedBound3f aabb;
            for (size_t i = 0; i < node->primitive_size; ++i) {
                size_t idx = i + node->first_primitive_offset;
                if (primitives_[idx].handle == prim.handle) {
                    index = idx;
                } else {
                    aabb.Union(primitives_[idx].aabb);
                }
            }
            // replace primitive
            primitives_[index] = prim;
            // bottom-up update tree
            node->box = std::move(aabb);
            while (node->parent != nullptr) {
                node = node->parent;
                node->box = geometry::AxisAlignedBound3f();
                if (node->left != nullptr) {
                    node->box.Union(node->left->box);
                }
                if (node->right != nullptr) {
                    node->box.Union(node->right->box);
                }
            }
            ++dirty_count_;
        }
    }
    void insertImpl(const BVHPrimitive &prim) {
        // avoid insert same primitive
        if (!leaf_map_.count(prim.handle)) {
            primitives_.emplace_back(prim);
            recursiveInsert(root_, prim);
            ++dirty_count_;
        }
    }
    void eraseImpl(BVHPrimHandle handle) {
        if (leaf_map_.count(handle)) {
            // find prim
            BVHNode *node = leaf_map_[handle];
            size_t prim_idx = 0;
            geometry::AxisAlignedBound3f aabb;
            Eigen::Vector3f center(0, 0, 0);
            size_t live_num = livePrimitiveNum(node);
            for (size_t i = 0; i < node->primitive_size; ++i) {
                size_t idx = i + node->first_primitive_offset;
                if (primitives_[idx].handle == handle) {
                    // do not erase element in vector
                    primitives_[idx].handle = nullptr;
                    prim_idx = idx;
                } else if (primitives_[idx].handle != nullptr) {
                    aabb.Union(primitives_[idx].aabb);
                    center += primitives_[idx].centroid;
                }
            }
            std::vector<BVHNode *> nodes_to_erase;
            if (live_num > 1) {
                // recalculate new leaf node
                node->box = std::move(aabb);
                // primitives_[prim_idx].aabb = std::move(aabb);
                // primitives_[prim_idx].centroid = center / (live_num - 1);
            } else if (live_num == 1) {
                // remove node, live primitive num reduce to 0
                nodes_to_erase.emplace_back(node);
                --total_nodes_;
                if (node->parent != nullptr) {
                    // update primitive size only on interior nodes
                    if (node->parent->left == node) {
                        // is left node
                        node->parent->left = nullptr;
                    } else {
                        // is right node
                        node->parent->right = nullptr;
                    }
                }
            }

            recursiveErase(nodes_to_erase, node->parent);
            for (auto *node : nodes_to_erase) {
                delete node;
            }
            leaf_map_.erase(handle);
            ++dirty_count_;
        }
    }
    /// \brief helper function for insert
    void recursiveInsert(BVHNode *node, const BVHPrimitive &prim) {
        geometry::AxisAlignedBound3f aabb_left;
        float left_cost = prim.aabb.surfaceArea();
        float right_cost = left_cost;
        if (node->left != nullptr) {
            geometry::AxisAlignedBound3f aabb_left = node->left->box;
            float origin_sah = aabb_left.surfaceArea();
            aabb_left.Union(prim.aabb);
            left_cost = aabb_left.surfaceArea() - origin_sah;
        } else {
            // always create new leaf node when incrmental insert, so that won't break primitives seuqnece
            BVHNode *new_leaf = new BVHNode();
            new_leaf->initLeaf(primitives_.size() - 1, 1, prim.aabb);
            // leaf node will be interior node
            if (node->node_type == BVHNodeType::LeafNode) {
                // create a new right leaf node
                BVHNode *new_right_leaf = new BVHNode();
                for (size_t i = 0; i < node->primitive_size; ++i) {
                    size_t idx = i + node->first_primitive_offset;
                    leaf_map_[primitives_[idx].handle] = new_right_leaf;
                }
                new_right_leaf->initLeaf(node->first_primitive_offset, node->primitive_size, node->box);
                node->initInterior(0, new_leaf, new_right_leaf);
            } else {
                node->initInterior(0, new_leaf, node->right);
            }
            leaf_map_[prim.handle] = new_leaf;
            ++total_nodes_;
            return;
        }
        if (node->right != nullptr) {
            geometry::AxisAlignedBound3f aabb_right = node->right->box;
            float origin_sah = aabb_right.surfaceArea();
            aabb_right.Union(prim.aabb);
            right_cost = aabb_right.surfaceArea() - origin_sah;
        } else {
            // always create new leaf node when incrmental insert, so that won't break primitives seuqnece
            BVHNode *new_leaf = new BVHNode();
            new_leaf->initLeaf(primitives_.size() - 1, 1, prim.aabb);
            // must be interior node
            node->initInterior(0, node->left, new_leaf);
            leaf_map_[prim.handle] = new_leaf;
            ++total_nodes_;
            return;
        }
        if (left_cost > right_cost) {
            recursiveInsert(node->right, prim);
        } else {
            // prefer left node when left_cost == right_cost
            recursiveInsert(node->left, prim);
        }
        // update box and primitive info
        node->initInterior(node->split_axis, node->left, node->right);
    }
    size_t livePrimitiveNum(BVHNode *node) const {
        size_t num = 0;
        if (node == nullptr) {
            return num;
        }
        if (node->node_type == BVHNodeType::LeafNode) {
            for (size_t i = 0; i < node->primitive_size; ++i) {
                if (primitives_[i + node->first_primitive_offset].handle != nullptr) {
                    num += 1;
                }
            }
        } else {
            // interior node
            num += livePrimitiveNum(node->left);
            num += livePrimitiveNum(node->right);
        }
        return num;
    }
    /// \brief helper function for erase
    void recursiveErase(std::vector<BVHNode *> &nodes_to_erase, BVHNode *node) {
        if (node == nullptr) {
            return;
        }

        if (livePrimitiveNum(node) == 0) {
            // no live primitive in this node
            nodes_to_erase.emplace_back(node);
            --total_nodes_;
            if (node->parent != nullptr) {
                // update parent's child pointer
                if (node->parent->left == node) {
                    // is left node
                    node->parent->left = nullptr;
                } else {
                    // is right node
                    node->parent->right = nullptr;
                }
            }
        } else {
            // update aabb and center
            geometry::AxisAlignedBound3f aabb;
            if (node->left != nullptr) {
                aabb.Union(node->left->box);
            }
            if (node->right != nullptr) {
                aabb.Union(node->right->box);
            }
            node->box = std::move(aabb);
        }
        recursiveErase(nodes_to_erase, node->parent);
    }
    BVHNode *recursiveBuildBVHTree(int start, int end, std::vector<BVHPrimitive> &ordered_prim,
                                   int &ordered_prim_offset) {
        int prim_size = end - start;
        if (prim_size < 1)
            return nullptr;
        ++total_nodes_;
        geometry::AxisAlignedBound3f bound;
        for (int i = start; i < end; ++i) {
            geometry::AxisAlignedBound3f &box = primitives_[i].aabb;
            bound.Union(box);
        }
        BVHNode *node = new BVHNode();
        if (bound.surfaceArea() == 0 || prim_size == 1) {
            // Create leaf _BVHBuildNode_
            int first_prim_offset = ordered_prim_offset;
            int j = 0;
            for (int i = start; i < end; ++i) {
                ordered_prim[first_prim_offset + j] = primitives_[i];
                leaf_map_[primitives_[i].handle] = node;
                ++j;
            }
            node->initLeaf(first_prim_offset, prim_size, std::move(bound));
            ordered_prim_offset += prim_size;
            return node;

        } else {
            geometry::AxisAlignedBound3f centroid_bound;
            for (int i = start; i < end; ++i) {
                centroid_bound.Union(primitives_[i].centroid);
            }
            int axis = centroid_bound.longestDim();
            int mid = (start + end) / 2;
            if (prim_size <= 4) {
                std::nth_element(primitives_.begin() + start, primitives_.begin() + mid, primitives_.begin() + end,
                                 [axis](const BVHPrimitive &a, const BVHPrimitive &b) {
                                     return a.aabb.center()[axis] < b.aabb.center()[axis];
                                 });
            } else {
                mid = partitionWithSAH(start, end, centroid_bound, axis);
            }
            BVHNode *child[2] = {recursiveBuildBVHTree(start, mid, ordered_prim, ordered_prim_offset),
                                 recursiveBuildBVHTree(mid, end, ordered_prim, ordered_prim_offset)};

            node->initInterior(axis, child[0], child[1]);
        }
        return node;
    }
    int partitionWithSAH(int start, int end, const geometry::AxisAlignedBound3f &centroid_bound, int axis) {
        constexpr int bucket_num = 12;
        int bucket_count[bucket_num] = {0};
        geometry::AxisAlignedBound3f bucket_bound[bucket_num];
        for (int i = start; i < end; ++i) {
            float n = centroid_bound.normalization(primitives_[i].centroid)[axis];
            int bucket_index = static_cast<int>(bucket_num * n);
            bucket_index = std::clamp(bucket_index, 0, bucket_num - 1);
            ++bucket_count[bucket_index];
            bucket_bound[bucket_index].Union(primitives_[i].aabb);
        }
        // Compute costs for splitting after each bucket
        constexpr int split_num = bucket_num - 1;
        float costs[split_num] = {0};
        // Partially initialize _costs_ using a forward scan over splits
        int count_below = 0;
        geometry::AxisAlignedBound3f bound_below;
        for (int i = 0; i < split_num; ++i) {
            bound_below.Union(bucket_bound[i]);
            count_below += bucket_count[i];
            costs[i] += count_below * bound_below.surfaceArea();
        }
        int count_above = 0;
        geometry::AxisAlignedBound3f bound_above;
        for (int i = split_num; i >= 1; --i) {
            bound_above.Union(bucket_bound[i]);
            count_above += bucket_count[i];
            costs[i - 1] += count_above * bound_above.surfaceArea();
        }

        // Find bucket to split at that minimizes SAH metric
        int min_bucket_index = -1;
        float min_cost = std::numeric_limits<float>::max();
        for (int i = 0; i < split_num; ++i) {
            // Compute cost for candidate split and update minimum if
            // necessary
            if (costs[i] < min_cost) {
                min_cost = costs[i];
                min_bucket_index = i;
            }
        }
        auto mid_iter =
            std::partition(primitives_.begin() + start, primitives_.begin() + end, [&](const BVHPrimitive &bp) {
                float n = centroid_bound.normalization(bp.centroid)[axis];
                int bucket_index = static_cast<int>(bucket_num * n);
                bucket_index = std::clamp(bucket_index, 0, bucket_num - 1);
                return bucket_index <= min_bucket_index;
            });
        return mid_iter - primitives_.begin();
    }

    BVHNode *buildUpperOnSAH(std::vector<BVHTreelet> &treelets, int start, int end) {
        int prim_size = end - start;
        if (prim_size < 1) {
            return nullptr;
        }
        if (prim_size == 1) {
            return treelets[start].nodes;
        }
        ++total_nodes_;
        geometry::AxisAlignedBound3f bound;
        for (int i = start; i < end; ++i) {
            bound.Union(treelets[i].nodes->box);
        }

        BVHNode *node = new BVHNode();
        geometry::AxisAlignedBound3f centroid_bound;
        for (int i = start; i < end; ++i) {
            centroid_bound.Union(treelets[i].nodes->box.center());
        }
        int axis = centroid_bound.longestDim();
        // printf("axis=%d\n", axis);
        int mid = partitionTreeletWithSAH(treelets, start, end, centroid_bound, axis);
        // printf("start=%d,end=%d,mid=%d\n", start, end, mid);
        if (mid - start < 1)
            mid = start + 1;
        else if (end - mid < 1)
            mid = end - 1;
        // BVHNode *child[2] = {buildUpperOnSAH(treelets, start, mid), buildUpperOnSAH(treelets, mid, end)};
        node->initInterior(axis, buildUpperOnSAH(treelets, start, mid), buildUpperOnSAH(treelets, mid, end));
        return node;
    }
    int partitionTreeletWithSAH(std::vector<BVHTreelet> &treelets, int start, int end,
                                const geometry::AxisAlignedBound3f &centroid_bound, int axis) {
        constexpr int bucket_num = 12;
        int bucket_count[bucket_num] = {0};
        geometry::AxisAlignedBound3f bucket_bound[bucket_num];
        for (int i = start; i < end; ++i) {
            float n = centroid_bound.normalization(treelets[i].nodes->box.center())[axis];
            int bucket_index = static_cast<int>(bucket_num * n);
            bucket_index = std::clamp(bucket_index, 0, bucket_num - 1);
            ++bucket_count[bucket_index];
            bucket_bound[bucket_index].Union(treelets[i].nodes->box);
        }
        // Compute costs for splitting after each bucket
        constexpr int split_num = bucket_num - 1;
        float costs[split_num] = {0};
        // Partially initialize _costs_ using a forward scan over splits
        int count_below = 0;
        geometry::AxisAlignedBound3f bound_below;
        for (int i = 0; i < split_num; ++i) {
            bound_below.Union(bucket_bound[i]);
            count_below += bucket_count[i];
            costs[i] += count_below * bound_below.surfaceArea();
        }
        int count_above = 0;
        geometry::AxisAlignedBound3f bound_above;
        for (int i = split_num; i >= 1; --i) {
            bound_above.Union(bucket_bound[i]);
            count_above += bucket_count[i];
            costs[i - 1] += count_above * bound_above.surfaceArea();
        }
        // Find bucket to split at that minimizes SAH metric
        int min_bucket_index = -1;
        float min_cost = std::numeric_limits<float>::max();
        for (int i = 0; i < split_num; ++i) {
            // Compute cost for candidate split and update minimum if
            // necessary
            if (costs[i] < min_cost) {
                min_cost = costs[i];
                min_bucket_index = i;
            }
        }
        auto mid_iter = std::partition(treelets.begin() + start, treelets.begin() + end, [&](const BVHTreelet &tl) {
            float n = centroid_bound.normalization(tl.nodes->box.center())[axis];
            int bucket_index = static_cast<int>(bucket_num * n);
            bucket_index = std::clamp(bucket_index, 0, bucket_num - 1);
            return bucket_index <= min_bucket_index;
        });
        return mid_iter - treelets.begin();
    }
    BVHNode *buildHLBVHTree(std::vector<BVHPrimitive> &ordered_prim) {
        int prim_size = primitives_.size();
        geometry::AxisAlignedBound3f res;
        for (auto &primitive : primitives_) {
            res.Union(primitive.aabb);
        }
        std::vector<MortonCode> mortons(prim_size);
        // single-thread calculate morton code
        // for (int i = 0; i < prim_size; ++i) {
        //     float morton_scale = 1024;
        //     Eigen::Vector3f offset = res.normalization(primitives_[i].centroid);
        //     mortons[i].encodeMorton3(offset * morton_scale);
        //     mortons[i].prim = &primitives_[i];
        // }
        // multi-thread calculate morton code
        utils::parallelIndexFor(0, prim_size, [&](int i) {
            float morton_scale = 1024;
            Eigen::Vector3f offset = res.normalization(primitives_[i].centroid);
            mortons[i].encodeMorton3(offset * morton_scale);
            mortons[i].prim = &primitives_[i];
        });
        radixSort(mortons, 30, 6, [](auto it) { return it->morton_code; });
        std::vector<BVHTreelet> treelets;
        for (int start = 0, end = 1; end <= (int)mortons.size(); ++end) {
            uint32_t mask = 0b00111111111111000000000000000000;
            // uint32_t mask = 0b00111111111111111111000000000000;
            if (end == (int)mortons.size() ||
                ((mortons[start].morton_code & mask) != (mortons[end].morton_code & mask))) {
                int primitive_size = end - start;
                // int max_bvhnodes = 2 * primitive_size - 1;
                treelets.emplace_back(BVHTreelet{start, primitive_size, nullptr});
                start = end;
            }
        }
        std::atomic<int> atomic_nodes(0);
        std::atomic<int> first_prim_offset(0);
        // single-thread build treelet
        // for (int i = 0; i < treelets.size(); ++i) {
        //     BVHTreelet &treelet = treelets[i];
        //     int nodes_created = 0;
        //     // total 30 bits, we use higher 12 bits for one cluster, subdivide from bit 28 to bit 0
        //     treelet.nodes = emitHLBVHTreeNodes(29 - 12, &mortons[treelet.start_index], ordered_prim,
        //                                        treelet.primitive_size, nodes_created, first_prim_offset);
        //     atomic_nodes += nodes_created;
        // }
        // multi-thread build treelet
        utils::parallelIndexFor(0, treelets.size(), [&](int i) {
            BVHTreelet &treelet = treelets[i];
            int nodes_created = 0;
            // total 30 bits, we use higher 12 bits for one cluster, subdivide from bit 28 to bit 0
            treelet.nodes = emitHLBVHTreeNodes(29 - 12, &mortons[treelet.start_index], ordered_prim,
                                               treelet.primitive_size, nodes_created, first_prim_offset);
            atomic_nodes += nodes_created;
        });
        total_nodes_ = atomic_nodes;
        return buildUpperOnSAH(treelets, 0, treelets.size());
    }
    BVHNode *emitHLBVHTreeNodes(int node_idx, MortonCode *mortons, std::vector<BVHPrimitive> &ordered_prims,
                                int primitive_size, int &total_nodes, std::atomic<int> &ordered_prim_offset) {
        if (node_idx == -1 || primitive_size <= max_prim_size_) {
            total_nodes++;
            BVHNode *node = new BVHNode();
            geometry::AxisAlignedBound3f box;
            int first_prim_offset = ordered_prim_offset.fetch_add(primitive_size);
            std::unique_lock<std::mutex> lk(leaf_mutex_);
            for (int i = 0; i < primitive_size; ++i) {
                ordered_prims[first_prim_offset + i] = *mortons[i].prim;
                box.Union(mortons[i].prim->aabb);
                leaf_map_[mortons[i].prim->handle] = node;
            }
            lk.unlock();
            node->initLeaf(first_prim_offset, primitive_size, std::move(box));
            return node;
        }
        uint32_t mask = 1 << node_idx;
        if ((mortons[0].morton_code & mask) == (mortons[primitive_size - 1].morton_code & mask)) {
            return emitHLBVHTreeNodes(node_idx - 1, mortons, ordered_prims, primitive_size, total_nodes,
                                      ordered_prim_offset);
        }
        int left_idx = 0;
        int right_idx = primitive_size - 1;
        while (left_idx + 1 != right_idx) {
            int mid = (left_idx + right_idx) / 2;
            if ((mortons[left_idx].morton_code & mask) == (mortons[mid].morton_code & mask))
                left_idx = mid;
            else
                right_idx = mid;
        }
        int split_offset = right_idx;
        BVHNode *node = new BVHNode();
        // BVHNode *child[2] = {
        //     emitHLBVHTreeNodes(node_idx - 1, mortons, ordered_prims, split_offset, total_nodes,
        //     ordered_prim_offset), emitHLBVHTreeNodes(node_idx - 1, &mortons[split_offset], ordered_prims,
        //     primitive_size - split_offset,
        //                         total_nodes, ordered_prim_offset)};
        node->initInterior(
            node_idx % 3,
            emitHLBVHTreeNodes(node_idx - 1, mortons, ordered_prims, split_offset, total_nodes, ordered_prim_offset),
            emitHLBVHTreeNodes(node_idx - 1, &mortons[split_offset], ordered_prims, primitive_size - split_offset,
                               total_nodes, ordered_prim_offset));
        return node;
    }
    // int flattenBVHTree(BVHNode *node, int &offset) {
    //     LinearBVHNode *linearNode = &nodes[offset];
    //     linearNode->node_type = node->node_type;
    //     linearNode->bounds = node->box;
    //     int current_offset = offset++;
    //     if (node->node_type == BVHNodeType::LeafNode) {
    //         linearNode->primitive_offset = node->first_primitive_offset;
    //         linearNode->primitive_size = node->primitive_size;
    //     } else {
    //         linearNode->axis = node->split_axis;
    //         linearNode->primitive_size = node->primitive_size;
    //         flattenBVHTree(node->left, offset);
    //         linearNode->second_child_offset = flattenBVHTree(node->right, offset);
    //     }
    //     return current_offset;
    // }
    template <typename IntersectionType>
    void rayIntersection(BVHNode *node, const geometry::Ray3f &ray, IntersectionType &intersection) const {
        if (!node) {
            intersection.is_hit = false;
            return;
        }

        geometry::RayIntersectionf res = node->box.rayIntersection(ray);
        // std::cout << "atfer=" << res.is_hit << ",t=" << res.t << std::endl;
        // node intersection
        if (!res.is_hit) {
            intersection.is_hit = false;
            return;
        }
        if (node->node_type == BVHNodeType::LeafNode) {
            // printf("primitive size=%d\n", node->primitive_size);
            for (size_t i = 0; i < node->primitive_size; ++i) {
                const BVHPrimitive &prim = primitives_[node->first_primitive_offset + i];
                if (prim.handle == nullptr) {
                    // prim is erased
                    continue;
                }
                IntersectionType tmp_inter = intersection;
                prim.ray_intersection(ray, tmp_inter);
                if (tmp_inter.is_hit) {
                    if (!intersection.is_hit) {
                        intersection = tmp_inter;
                    } else if (tmp_inter.t < intersection.t) {
                        intersection = tmp_inter;
                    }
                }
            }
            return;
        }
        IntersectionType left_intersection = intersection;
        rayIntersection(node->left, ray, left_intersection);
        IntersectionType right_intersection = intersection;
        rayIntersection(node->right, ray, right_intersection);
        if (!left_intersection.is_hit) {
            intersection = right_intersection;
            return;
        }
        if (!right_intersection.is_hit) {
            intersection = left_intersection;
            return;
        }
        intersection = left_intersection.t < right_intersection.t ? left_intersection : right_intersection;
    }

    template <typename RelationType>
    void regionSelection(BVHNode *node, const geometry::Frustum3f &region, RelationType &relations,
                         std::function<bool(geometry::ShapeRelation)> filter) const {
        if (node == nullptr) {
            return;
        }
        geometry::ShapeRelation rel = region.checkRelation(node->box);
        if (rel == geometry::ShapeRelation::Disjoint) {
            return;
        }
        if (node->node_type == BVHNodeType::LeafNode) {
            // printf("primitive size=%d\n", node->primitive_size);
            for (size_t i = 0; i < node->primitive_size; ++i) {
                const BVHPrimitive &prim = primitives_[node->first_primitive_offset + i];
                if (prim.handle == nullptr) {
                    // prim is erased
                    continue;
                }
                prim.region_selection(region, relations, filter);
            }
            return;
        }
        regionSelection(node->left, region, relations, filter);
        regionSelection(node->right, region, relations, filter);
    }
    void traverse(BVHNode *node, const std::function<void(const BVHNode &)> &callback = nullptr) const {
        if (node == nullptr) {
            return;
        }
        if (callback) {
            callback(*node);
        }
        traverse(node->left, callback);
        traverse(node->right, callback);
    }

    void deleteNode(BVHNode *node) {
        if (!node)
            return;
        deleteNode(node->left);
        // delete node->left;
        deleteNode(node->right);
        // delete node->right;
        delete node;
    }
    bool triggerRebuild() const { return dirty_count_ >= dirty_threshold_; }

    BVHSplitMethod split_method_{MIDDLE};
    std::vector<BVHPrimitive> primitives_;
    std::mutex leaf_mutex_;
    std::unordered_map<BVHPrimHandle, BVHNode *> leaf_map_;
    BVHNode *root_{nullptr};
    int max_prim_size_{1};
    int total_nodes_{0};
    // for rebuild thread
    mutable std::mutex tree_mutex_;
    std::queue<std::function<void()>> action_queue_;
    std::atomic<bool> in_rebuild_{false};
    // default policy to regenerate bvh: dirty_count exceed threshold
    int dirty_count_{0};
    int dirty_threshold_{10};
    TaskHandle handle_{-1};
};

} // namespace vernon::utils

#endif
