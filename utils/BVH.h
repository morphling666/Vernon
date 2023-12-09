#pragma once
#ifndef BVH_H
#define BVH_H

#include "arch/ecs/entity_manager.h"
#include "boundbox.h"
#include "parallel.h"
#include "utils.h"
#include "view_field.h"

#include <unordered_map>
#include <vector>

namespace Vernon {
namespace Utils {

struct MortonCode {
    MortonCode() : morton_code(0) {}
    MortonCode(const Eigen::Vector3f &v) { EncodeMorton3(v); }
    inline uint32_t LeftShift3(uint32_t x) {
        if (x == (1 << 10))
            --x;
        x = (x | (x << 16)) & 0b00000011000000000000000011111111;
        x = (x | (x << 8)) & 0b00000011000000001111000000001111;
        x = (x | (x << 4)) & 0b00000011000011000011000011000011;
        x = (x | (x << 2)) & 0b00001001001001001001001001001001;
        return x;
    }
    inline void EncodeMorton3(const Eigen::Vector3f &v) {
        morton_code = (LeftShift3(v.z()) << 2) | (LeftShift3(v.y()) << 1) | LeftShift3(v.x());
    }
    uint32_t morton_code;
    ECS::Entity prim;
};

enum BVHNodeType { LEAF_NODE, INTERIOR_NODE };

struct BVHNode {
    BVHNode(BVHNodeType type = LEAF_NODE) : primitive_size(0), node_type(type), left(nullptr), right(nullptr) {}
    BVHNode(int offset, const BoundBox3f &b, size_t n, BVHNodeType type = LEAF_NODE)
        : first_primitive_offset(offset), primitive_size(n), node_type(type), left(nullptr), right(nullptr), box(b) {}
    BVHNode(const BVHNode &bvh_node) {
        box = bvh_node.box;
        split_axis = bvh_node.split_axis;
        primitive_size = bvh_node.primitive_size;
        left = bvh_node.left;
        right = bvh_node.right;
        first_primitive_offset = bvh_node.first_primitive_offset;
        node_type = bvh_node.node_type;
        std::cout << "bvhnode copy" << std::endl;
    }
    BVHNode &operator=(const BVHNode &bvh_node) {
        box = bvh_node.box;
        split_axis = bvh_node.split_axis;
        primitive_size = bvh_node.primitive_size;
        left = bvh_node.left;
        right = bvh_node.right;
        first_primitive_offset = bvh_node.first_primitive_offset;
        node_type = bvh_node.node_type;
        std::cout << "bvhnode assign" << std::endl;
        return *this;
    }
    void initLeaf(int offset, size_t prims, const BoundBox3f &b) {
        first_primitive_offset = offset;
        primitive_size = prims;
        box = b;
        left = nullptr;
        right = nullptr;
        node_type = LEAF_NODE;
    }
    void initInterior(int axis, BVHNode *l, BVHNode *r) {
        split_axis = axis;
        left = l;
        right = r;
        if (l) {
            box.Union(l->box);
            primitive_size += l->primitive_size;
            first_primitive_offset = l->first_primitive_offset;
        }
        if (r) {
            box.Union(r->box);
            primitive_size += r->primitive_size;
            if (!l)
                first_primitive_offset = r->first_primitive_offset;
        }
        node_type = INTERIOR_NODE;
    }
    int split_axis;
    int first_primitive_offset;
    size_t primitive_size;
    BVHNodeType node_type;
    BVHNode *left;
    BVHNode *right;
    BoundBox3f box;
};

struct LinearBVHNode {
    BoundBox3f bounds;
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
    enum BVHSplitMethod { HLBVH, MIDDLE };
    BVHTree(ECS::EntityManager *manager) : _manager(manager), root(nullptr), total_nodes(0) {}
    BoundBox3f getRootBoundBox() {
        if (!root) {
            Eigen::Vector3f vert(0.0, 0.0, 0.0);
            return BoundBox3f(vert, vert);
        }
        return root->box;
    }
    template <typename Iterator, typename GetValue>
    BVHTree(Iterator begin, Iterator end, GetValue func, BVHSplitMethod method = MIDDLE) {
        buildBVHTree(begin, end, func, method);
    }
    template <typename Iterator> BVHTree(Iterator begin, Iterator end, BVHSplitMethod method = MIDDLE) {
        buildBVHTree(
            begin, end, [](auto it) { return *it; }, method);
    }
    template <typename Iterator, typename GetValue>
    void buildBVHTree(Iterator begin, Iterator end, GetValue func, BVHSplitMethod method = MIDDLE) {
        int prim_size = end - begin;
        buildBVHTree(begin, end, func, prim_size, method);
    }
    template <typename Iterator, typename GetValue>
    void buildBVHTree(Iterator begin, Iterator end, GetValue func, int prim_size, BVHSplitMethod method = MIDDLE) {
        split_method = method;
        if (prim_size <= 0)
            return;
        // , "Iterator inner type should be Primitive *"
        primitives.resize(prim_size);
        int i = 0;
        for (auto it = begin; it != end; ++it) {
            primitives[i++] = func(it);
        }
        std::vector<ECS::Entity> ordered_prim(prim_size);
        if (split_method == MIDDLE) {
            int ordered_prim_offset = 0;
            root = recursiveBuildBVHTree(0, prim_size, ordered_prim, ordered_prim_offset);
        } else
            root = buildHLBVHTree(ordered_prim);

        std::swap(primitives, ordered_prim);
        /*nodes.resize(total_nodes, LinearBVHNode());
        int offset = 0;
        flattenBVHTree(root, offset);*/
    }

    BVHNode *recursiveBuildBVHTree(int start, int end, std::vector<ECS::Entity> &ordered_prim,
                                   int &ordered_prim_offset) {
        int prim_size = end - start;
        if (prim_size < 1)
            return nullptr;
        ++total_nodes;
        BoundBox3f bound;
        for (int i = start; i < end; ++i) {
            BoundBox3f &box = _manager->getComponent<BoundBox3f>(primitives[i]);
            bound.Union(box);
        }
        BVHNode *node = new BVHNode();
        if (bound.surfaceArea() == 0 || prim_size == 1) {
            // Create leaf _BVHBuildNode_
            int first_prim_offset = ordered_prim_offset;
            int j = 0;
            for (int i = start; i < end; ++i) {
                ordered_prim[first_prim_offset + j] = primitives[i];
                ++j;
            }
            node->initLeaf(first_prim_offset, prim_size, bound);
            ordered_prim_offset += prim_size;
            return node;

        } else {
            BoundBox3f centroid_bound;
            for (int i = start; i < end; ++i) {
                BoundBox3f &box = _manager->getComponent<BoundBox3f>(primitives[i]);
                centroid_bound.Union(box.centroid);
            }
            int axis = centroid_bound.longestDim();
            int mid = (start + end) / 2;
            if (prim_size <= 4) {
                std::nth_element(primitives.begin() + start, primitives.begin() + mid, primitives.begin() + end,
                                 [this, axis](ECS::Entity a, ECS::Entity b) {
                                     return _manager->getComponent<BoundBox3f>(a).centroid[axis] <
                                            _manager->getComponent<BoundBox3f>(b).centroid[axis];
                                 });
            } else {
                mid = partitionWithSAH(start, end, centroid_bound, axis);
            }
            BVHNode *child[2] = {recursiveBuildBVHTree(start, mid, ordered_prim, ordered_prim_offset),
                                 recursiveBuildBVHTree(mid, end, ordered_prim, ordered_prim_offset)};
            // std::cout<<"child0="<<child[0]<<",child1="<<child[1]<<std::endl;
            node->initInterior(axis, child[0], child[1]);
        }
        return node;
    }
    int partitionWithSAH(int start, int end, BoundBox3f &centroid_bound, int axis) {
        constexpr int bucket_num = 12;
        int bucket_count[bucket_num] = {0};
        BoundBox3f bucket_bound[bucket_num];
        for (int i = start; i < end; ++i) {
            BoundBox3f &box = _manager->getComponent<BoundBox3f>(primitives[i]);
            int bucket_index = bucket_num * centroid_bound.normalization(box.centroid)[axis];
            if (bucket_index >= bucket_num)
                bucket_index = bucket_num - 1;
            ++bucket_count[bucket_index];
            bucket_bound[bucket_index].Union(box);
        }
        // Compute costs for splitting after each bucket
        constexpr int split_num = bucket_num - 1;
        float costs[split_num] = {0};
        // Partially initialize _costs_ using a forward scan over splits
        int count_below = 0;
        BoundBox3f bound_below;
        for (int i = 0; i < split_num; ++i) {
            bound_below.Union(bucket_bound[i]);
            count_below += bucket_count[i];
            costs[i] += count_below * bound_below.surfaceArea();
        }
        int count_above = 0;
        BoundBox3f bound_above;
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
        auto mid_iter = std::partition(primitives.begin() + start, primitives.begin() + end, [&](ECS::Entity bp) {
            BoundBox3f &tmp = _manager->getComponent<BoundBox3f>(bp);
            int bucket_index = bucket_num * centroid_bound.normalization(tmp.centroid)[axis];
            if (bucket_index >= bucket_num)
                bucket_index = bucket_num - 1;
            return bucket_index <= min_bucket_index;
        });
        return mid_iter - primitives.begin();
    }

    BVHNode *buildUpperOnSAH(std::vector<BVHTreelet> &treelets, int start, int end) {
        int prim_size = end - start;
        if (prim_size < 1) {
            // std::cout<<"no node"<<std::endl;
            return nullptr;
        }
        if (prim_size == 1)
            return treelets[start].nodes;
        ++total_nodes;
        BoundBox3f bound;
        for (int i = start; i < end; ++i) {
            bound.Union(treelets[i].nodes->box);
        }
        BVHNode *node = new BVHNode();
        BoundBox3f centroid_bound;
        for (int i = start; i < end; ++i) {
            centroid_bound.Union(treelets[i].nodes->box.centroid);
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
        // std::cout<<"child0="<<child[0]<<",child1="<<child[1]<<std::endl;
        node->initInterior(axis, buildUpperOnSAH(treelets, start, mid), buildUpperOnSAH(treelets, mid, end));
        return node;
    }
    int partitionTreeletWithSAH(std::vector<BVHTreelet> &treelets, int start, int end, BoundBox3f &centroid_bound,
                                int axis) {
        constexpr int bucket_num = 12;
        int bucket_count[bucket_num] = {0};
        BoundBox3f bucket_bound[bucket_num];
        for (int i = start; i < end; ++i) {
            int bucket_index = bucket_num * centroid_bound.normalization(treelets[i].nodes->box.centroid)[axis];
            if (bucket_index >= bucket_num)
                bucket_index = bucket_num - 1;
            ++bucket_count[bucket_index];
            bucket_bound[bucket_index].Union(treelets[i].nodes->box);
        }
        // Compute costs for splitting after each bucket
        constexpr int split_num = bucket_num - 1;
        float costs[split_num] = {0};
        // Partially initialize _costs_ using a forward scan over splits
        int count_below = 0;
        BoundBox3f bound_below;
        for (int i = 0; i < split_num; ++i) {
            bound_below.Union(bucket_bound[i]);
            count_below += bucket_count[i];
            costs[i] += count_below * bound_below.surfaceArea();
        }
        int count_above = 0;
        BoundBox3f bound_above;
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
            int bucket_index = bucket_num * centroid_bound.normalization(tl.nodes->box.centroid)[axis];
            // std::cout << "bucket index=" <<bucket_index << ",min_bucket_index="<<min_bucket_index<<std::endl;
            if (bucket_index >= bucket_num)
                bucket_index = bucket_num - 1;
            return bucket_index <= min_bucket_index;
        });
        return mid_iter - treelets.begin();
    }
    BVHNode *buildHLBVHTree(std::vector<ECS::Entity> &ordered_prim) {
        int prim_size = primitives.size();
        BoundBox3f res;
        for (auto &primitive : primitives) {
            res.Union(_manager->getComponent<BoundBox3f>(primitive));
        }
        std::vector<MortonCode> mortons(prim_size);
        // multi-thread execute loop
        // #pragma omp parallel
        // for(int i = 0; i < prim_size; ++i) {
        //     float morton_scale = 1024;
        //     Eigen::Vector3f offset = res.normalization(_manager->getComponent<BoundBox3f>(primitives[i]).centroid);
        //     mortons[i].EncodeMorton3(offset * morton_scale);
        //     mortons[i].prim = primitives[i];
        // }
        Parallel::parallelFor(0, prim_size, [&](int i) {
            float morton_scale = 1024;
            Eigen::Vector3f offset = res.normalization(_manager->getComponent<BoundBox3f>(primitives[i]).centroid);
            mortons[i].EncodeMorton3(offset * morton_scale);
            mortons[i].prim = primitives[i];
        });
        std::cout << "morton code size = " << mortons.size() << std::endl;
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
        // #pragma omp parallel
        // for (int i = 0; i < (int)treelets.size(); ++i) {
        //     BVHTreelet &treelet = treelets[i];
        //     int nodes_created = 0;
        //     // total 30 bits, we use higher 12 bits for one cluster, subdivide from bit 28 to bit 0
        //     treelet.nodes = emitHLBVHTreeNodes(29 - 12, &mortons[treelet.start_index], ordered_prim,
        //                                         treelet.primitive_size, nodes_created, first_prim_offset);
        //     atomic_nodes += nodes_created;
        // }
        Parallel::parallelFor(0, treelets.size(), [&](int i) {
            BVHTreelet &treelet = treelets[i];
            int nodes_created = 0;
            // total 30 bits, we use higher 12 bits for one cluster, subdivide from bit 28 to bit 0
            treelet.nodes = emitHLBVHTreeNodes(29 - 12, &mortons[treelet.start_index], ordered_prim,
                                               treelet.primitive_size, nodes_created, first_prim_offset);
            atomic_nodes += nodes_created;
        });
        total_nodes = atomic_nodes;
        std::cout << "build treelet, size=" << treelets.size() << std::endl;
        return buildUpperOnSAH(treelets, 0, treelets.size());
    }
    BVHNode *emitHLBVHTreeNodes(int node_idx, MortonCode *mortons, std::vector<ECS::Entity> &ordered_prims,
                                int primitive_size, int &total_nodes, std::atomic<int> &ordered_prim_offset) {
        if (node_idx == -1 || primitive_size <= max_prim_size) {
            total_nodes++;
            BVHNode *node = new BVHNode();
            BoundBox3f box;
            int first_prim_offset = ordered_prim_offset.fetch_add(primitive_size);
            for (int i = 0; i < primitive_size; ++i) {
                ordered_prims[first_prim_offset + i] = mortons[i].prim;
                box.Union(_manager->getComponent<BoundBox3f>(mortons[i].prim));
            }
            node->initLeaf(first_prim_offset, primitive_size, box);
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
        node->initInterior(
            node_idx % 3,
            emitHLBVHTreeNodes(node_idx - 1, mortons, ordered_prims, split_offset, total_nodes, ordered_prim_offset),
            emitHLBVHTreeNodes(node_idx - 1, &mortons[split_offset], ordered_prims, primitive_size - split_offset,
                               total_nodes, ordered_prim_offset));
        return node;
    }
    int flattenBVHTree(BVHNode *node, int &offset) {
        LinearBVHNode *linearNode = &nodes[offset];
        linearNode->node_type = node->node_type;
        linearNode->bounds = node->box;
        int current_offset = offset++;
        if (node->node_type == LEAF_NODE) {
            linearNode->primitive_offset = node->first_primitive_offset;
            linearNode->primitive_size = node->primitive_size;
        } else {
            linearNode->axis = node->split_axis;
            linearNode->primitive_size = node->primitive_size;
            flattenBVHTree(node->left, offset);
            linearNode->second_child_offset = flattenBVHTree(node->right, offset);
        }
        return current_offset;
    }
    template <typename IntersectionType>
    void rayIntersection(BVHNode *node, const Ray3f &ray, IntersectionType &intersection) {
        if (!node) {
            intersection.is_hit = false;
            return;
        }
        // cout << "before primtives=" << node->primtives << endl;
        Intersection res = node->box.intersection(ray);
        // cout << "atfer=" << res.first << ",t=" << res.second << endl;
        // node intersection
        if (!res.is_hit) {
            intersection.is_hit = false;
            return;
        }
        if (node->node_type == LEAF_NODE) {
            // printf("primitive size=%d\n", node->primitive_size);
            for (size_t i = 0; i < node->primitive_size; ++i) {
                IntersectionType tmp_inter;
                // std::cout<<"entity="<<primitives[node->first_primitive_offset + i]<<std::endl;
                // std::cout<<"ptr="<<&(_manager->getComponent<RayIntersectFunction>(primitives[node->first_primitive_offset
                // + i]))<<std::endl;
                _manager->getComponent<RayIntersectFunction>(primitives[node->first_primitive_offset + i])(ray,
                                                                                                           tmp_inter);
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
        IntersectionType left_intersection;
        rayIntersection(node->left, ray, left_intersection);
        IntersectionType right_intersection;
        rayIntersection(node->right, ray, right_intersection);
        if (left_intersection.is_hit == false) {
            intersection = right_intersection;
            return;
        }
        if (right_intersection.is_hit == false) {
            intersection = left_intersection;
            return;
        }
        intersection = left_intersection.t < right_intersection.t ? left_intersection : right_intersection;
    }
    template <typename IntersectionType> void rayIntersect(const Ray3f &ray, IntersectionType &intersection) {
        static_assert(std::is_base_of_v<Intersection, IntersectionType>,
                      "IntersectionType should be derived from Intersection");
        rayIntersection(root, ray, intersection);
    }
    template <typename RelationType>
    void regionSelection(BVHNode *node, ViewField &region, RelationType &relations,
                         std::function<bool(SurfaceRelationType)> filter) {
        if (!node)
            return;
        SurfaceRelationType rel = region.checkCollision(node->box);
        if (rel == ABOVE)
            return;
        if (node->node_type == LEAF_NODE) {
            // printf("primitive size=%d\n", node->primitive_size);
            for (size_t i = 0; i < node->primitive_size; ++i) {
                _manager->getComponent<RegionSelectFunction>(primitives[node->first_primitive_offset + i])(
                    region, relations, filter);
            }
            return;
        }
        regionSelection(node->left, region, relations, filter);
        regionSelection(node->right, region, relations, filter);
    }
    template <typename RelationType>
    void regionSelect(ViewField &region, RelationType &relations, std::function<bool(SurfaceRelationType)> filter) {
        regionSelection(root, region, relations, filter);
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
    void traverse(BVHNode *node) {
        if (!node)
            return;
        traverse(node->left);
        std::cout << "node type=" << node->node_type << "node aabb=" << node->box.minVertex << ", "
                  << node->box.maxVertex << std::endl;
        traverse(node->right);
    }
    void printTree() { traverse(root); }
    void clear() { deleteNode(root); }
    ~BVHTree() { deleteNode(root); }
    BVHSplitMethod split_method;
    std::vector<ECS::Entity> primitives;
    ECS::EntityManager *_manager;
    std::vector<LinearBVHNode> nodes;
    BVHNode *root;
    int max_prim_size = 1;
    int total_nodes;
};
} // namespace Utils

} // namespace Vernon

#endif // BVH_H
