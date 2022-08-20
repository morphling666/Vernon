#ifndef BVH_H
#define BVH_H

#include "boundbox.h"
#include <unordered_map>
#include <vector>

namespace Vernon {

class Object;

template <typename T>
struct BVHNode {
    BVHNode() : left(NULL), right(NULL) {
        obj = std::make_shared<T>();
    }
    BVHNode(BoundBox &b, size_t n, const std::shared_ptr<T> &o = std::make_shared<T>())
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
    Intersection rayIntersect(Ray &ray) {
        return obj->rayIntersect(ray);
    }
    size_t primtives;
    BoundBox box;
    BVHNode *left;
    BVHNode *right;
    //Object *obj;
    std::shared_ptr<T> obj;
};

template <typename T>
class BVHTree {
public:
    BVHTree() {
        root = NULL;
    }
    void buildBVHTree(std::vector<std::shared_ptr<T>> &objs) {
        if (!objs.size())
            return;
        BoundBox res;
        for (auto &obj : objs) {
            BoundBox box = obj->getBoundBox();
            res.Union(box);
        }
        float rectangle[3];
        rectangle[0] = res.maxVertex.x() - res.minVertex.x();
        rectangle[1] = res.maxVertex.y() - res.minVertex.y();
        rectangle[2] = res.maxVertex.z() - res.minVertex.z();
        float range = rectangle[0];
        int axis = 0;
        if (rectangle[1] > range) {
            range = rectangle[1];
            axis = 1;
        }
        if (rectangle[2] > range) {
            range = rectangle[2];
            axis = 2;
        }
        sort(objs.begin(), objs.end(), [&](const std::shared_ptr<T> &a, const std::shared_ptr<T> &b) {
            BoundBox A = a->getBoundBox();
            BoundBox B = b->getBoundBox();
            Eigen::Vector3f center_a = (A.maxVertex + B.minVertex) / 2;
            Eigen::Vector3f center_b = (A.maxVertex + B.minVertex) / 2;
            return center_a[axis] < center_b[axis];
        });

        if (objs.size() == 1)
            root = new BVHNode<T>(res, objs.size(), objs[0]);
        else
            root = new BVHNode<T>(res, objs.size());
        //    cout << "minVert:" << endl;
        //    cout << root->box.minVertex << endl;
        //    cout << "maxVert:" << endl;
        //    cout << root->box.maxVertex << endl;
        recursiveBuildBVHTree(objs, 0, objs.size(), root, axis);
    }
    Intersection rayIntersection(BVHNode<T> *node, Ray &ray) {
        if (!node) {
            return Intersection();
        }
        // cout << "before primtives=" << node->primtives << endl;
        Intersection res = node->box.intersection(ray);
        // cout << "atfer=" << res.first << ",t=" << res.second << endl;
        //node intersection
        if (!res.is_hit)
            return Intersection();
        if (node->primtives == 1) {
            return node->rayIntersect(ray);
        }
        Intersection left_intersection = rayIntersection(node->left, ray);
        Intersection right_intersection = rayIntersection(node->right, ray);
        if (left_intersection.is_hit == false)
            return right_intersection;
        if (right_intersection.is_hit == false)
            return left_intersection;
        return left_intersection.t < right_intersection.t ? left_intersection : right_intersection;
    }
    std::pair<BVHNode<T> *, Intersection> rayIntersectionWithNode(BVHNode<T> *node, Ray &ray) {
        if (!node) {
            return {NULL, Intersection()};
        }
        Intersection res = node->box.intersection(ray);
        // cout << "atfer=" << res.first << ",t=" << res.second << endl;
        //node intersection
        if (!res.is_hit)
            return {NULL, Intersection()};
        if (node->primtives == 1) {
            return {node, node->rayIntersect(ray)};
        }
        std::pair<BVHNode<T> *, Intersection> left_intersection = rayIntersectionWithNode(node->left, ray);
        std::pair<BVHNode<T> *, Intersection> right_intersection = rayIntersectionWithNode(node->right, ray);
        if (left_intersection.second.is_hit == false)
            return right_intersection;
        if (right_intersection.second.is_hit == false)
            return left_intersection;
        return left_intersection.second.t < right_intersection.second.t ? left_intersection : right_intersection;
    }
    BVHNode<T> *rayIntersectionWithNode(Ray &ray) {
        std::pair<BVHNode<T> *, Intersection> intersect = rayIntersectionWithNode(root, ray);
        return intersect.first;
    }
    Intersection rayIntersect(Ray &ray) {
        return rayIntersection(root, ray);
    }

    void flattenBVHTree() {
        depthFirstTraverse(root);
    }
    void deleteNode(BVHNode<T> *node) {
        if (!node)
            return;
        deleteNode(node->left);
        deleteNode(node->right);
        delete node;
    }
    BoundBox getRootBoundbox() {
        if (!root) {
            Eigen::Vector3f vert(0.0f, 0.0f, 0.0f);
            return BoundBox(vert, vert);
        }
        return root->box;
    }
    void clear() {
        deleteNode(root);
        root = NULL;
    }
    ~BVHTree() {
        clear();
    }
private:
    void recursiveBuildBVHTree(std::vector<std::shared_ptr<T>> &objects, int start, int end, BVHNode<T> *node, int axis) {
        if (end - start <= 1)
            return;
        BoundBox A, B;
        int index = partitionWithSAH(objects, start, end, A, B);
        // printf("partition index=%d\n", index);
        if (index - start >= 1) {
            if (index - start > 1)
                node->left = new BVHNode<T>(A, index - start);
            else
                node->left = new BVHNode<T>(A, index - start, objects[start]);
            recursiveBuildBVHTree(objects, start, index, node->left, axis);
        }
        if (end - index >= 1) {
            if (end - index > 1)
                node->right = new BVHNode<T>(B, end - index);
            else
                node->right = new BVHNode<T>(B, end - index, objects[index]);
            recursiveBuildBVHTree(objects, index, end, node->right, axis);
        }
    }
    int partitionWithSAH(std::vector<std::shared_ptr<T>> &objects, int start, int end, BoundBox &res_A, BoundBox &res_B) {
        if (end - start <= 1) {
            return start;
        }
        float minCost = std::numeric_limits<float>::max();
        int index = 0;
        for (int i = start + 1; i < end; ++i) {
            BoundBox A, B;
            for (int j = start; j < i; ++j) {
                A.Union(objects[j]->getBoundBox());
            }
            for (int j = i; j < end; ++j) {
                B.Union(objects[j]->getBoundBox());
            }
            float cost =
                A.surfaceArea() * (i - start) + B.surfaceArea() * (end - i);
            if (cost < minCost) {
                index = i;
                res_A = A;
                res_B = B;
            }
        }
        return index;
    }
    void depthFirstTraverse(BVHNode<T> *node) {
        if (!node)
            return;
        depthFirstTraverse(node->left);
        depthFirstTraverse(node->right);
    }
    // std::vector<BoundBox> primitives;
    // std::vector<std::unique_ptr<T>> &objects;
    BVHNode<T> *root;
};

}

#endif // BVH_H
