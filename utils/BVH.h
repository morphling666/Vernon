#ifndef BVH_H
#define BVH_H

#include "boundbox.h"
#include <unordered_map>
#include <vector>

class Object;

struct BVHNode {
    BVHNode() : left(NULL), right(NULL), obj(NULL) {}
    BVHNode(BoundBox &b, size_t n, Object *o = NULL)
        : primtives(n), left(NULL), right(NULL), obj(o) {
        box = b;
    }
    BVHNode(const BVHNode &bvh_node) {
        box = bvh_node.box;
        primtives = bvh_node.primtives;
        left = bvh_node.left;
        right = bvh_node.right;
        obj = bvh_node.obj;
    }
    BVHNode &operator=(const BVHNode &bvh_node) {
        box = bvh_node.box;
        primtives = bvh_node.primtives;
        left = bvh_node.left;
        right = bvh_node.right;
        obj = bvh_node.obj;
        return *this;
    }
    size_t primtives;
    BoundBox box;
    BVHNode *left;
    BVHNode *right;
    Object *obj;
};

class BVHTree {
public:
    BVHTree();
    void clear();
    void buildBVHTree(std::vector<Object *> &objs);
    std::pair<bool, float> intersection(BVHNode *node, Ray &ray);
    std::pair<bool, float> intersection(Ray &ray);
    Object *intersectionWithObject(Ray &ray);
    Intersection rayIntersection(Ray &ray);
    std::pair<Object *, float> intersectionWithObject(BVHNode *node, Ray &ray);
    void flattenBVHTree();
    bool isIntersection(Ray &ray);
    void deleteNode(BVHNode *node);
    BoundBox getRootBoundbox();

private:
    void recursiveBuildBVHTree(int start, int end, BVHNode *node, int axis);
    int partitionWithSAH(int start, int end, BoundBox &res_A, BoundBox &res_B);
    void depthFirstTraverse(BVHNode *node);
    // std::vector<BoundBox> primitives;
    std::vector<Object *> objects;
    BVHNode *root;
    std::vector<BVHNode> flatten_nodes;
};

#endif // BVH_H
