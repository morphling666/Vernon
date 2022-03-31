#ifndef BVH_H
#define BVH_H

#include <vector>
#include "boundbox.h"
#include <unordered_map>

class Object;

struct BVHNode {
    BVHNode() {}
    BVHNode(BoundBox &b, size_t n) {
        box = b;
        primtives = n;
    }
    BVHNode(const BVHNode &bvh_node) {
        box = bvh_node.box;
        primtives = bvh_node.primtives;
    }
    BVHNode &operator=(const BVHNode &bvh_node) {
        box = bvh_node.box;
        primtives = bvh_node.primtives;
        return *this;
    }
    size_t primtives;
    BoundBox box;
    BVHNode *left;
    BVHNode *right;
};

class BVHTree {
public:
    BVHTree();
    void clear();
    void buildBVHTree(std::vector<BoundBox> &boxes);
    std::pair<bool, float> intersection(BVHNode *node, Ray &ray);
    std::pair<bool, float> intersection(Ray &ray);
    void flattenBVHTree();
    bool isIntersection(Ray &ray);
private:
    void recursiveBuildBVHTree(int start, int end, BVHNode *node, int axis);
    int partitionWithSAH(int start, int end, BoundBox &res_A, BoundBox &res_B);
    void depthFirstTraverse(BVHNode *node);
    std::vector<BoundBox> primitives;
    BVHNode *root;
    std::vector<BVHNode> flatten_nodes;
};

#endif // BVH_H
