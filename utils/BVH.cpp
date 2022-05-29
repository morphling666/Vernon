#include "Scene.h"
using namespace Eigen;
using namespace std;

BVHTree::BVHTree() { root = NULL; }

void BVHTree::deleteNode(BVHNode *node) {
    if (!node)
        return;
    deleteNode(node->left);
    deleteNode(node->right);
    delete node;
}

void BVHTree::clear() {
    deleteNode(root);
    root = NULL;
}

BoundBox BVHTree::getRootBoundbox() {
    if (!root) {
        Vector3f vert(0.0f, 0.0f, 0.0f);
        return BoundBox(vert, vert);
    }
    return root->box;
}

std::pair<Object *, float> BVHTree::intersectionWithObject(BVHNode *node,
                                                           Ray &ray) {
    if (!node) {
        return pair<Object *, float>(NULL, 0);
    }
    // cout << "before primtives=" << node->primtives << endl;
    pair<bool, float> res = node->box.intersection(ray);
    // cout << "atfer=" << res.first << ",t=" << res.second << endl;
    if (!res.first)
        return pair<Object *, float>(NULL, 0);
    if (node->primtives == 1) {
        Intersection sect = node->obj->get_mesh()->rayIntersect(ray);
        if (sect.is_hit)
            return pair<Object *, float>(node->obj, sect.t);
        else
            return pair<Object *, float>(NULL, 0);
    }
    pair<Object *, float> left_intersection =
        intersectionWithObject(node->left, ray);
    pair<Object *, float> right_intersection =
        intersectionWithObject(node->right, ray);
    if (left_intersection.first == NULL)
        return right_intersection;
    if (right_intersection.first == NULL)
        return left_intersection;
    return left_intersection.second < right_intersection.second
               ? left_intersection
               : right_intersection;
}

Object *BVHTree::intersectionWithObject(Ray &ray) {
    if (!root) {
        return NULL;
    }
    pair<Object *, float> res = intersectionWithObject(root, ray);
    return res.first;
}

Intersection BVHTree::rayIntersection(Ray &ray) {
    Intersection sect;
    if (!root) {
        return sect;
    }
    pair<Object *, float> res = intersectionWithObject(root, ray);
    if (res.first == NULL)
        return sect;
    sect.is_hit = true;
    sect.t = res.second;
    return sect;
}

int BVHTree::partitionWithSAH(int start, int end, BoundBox &res_A,
                              BoundBox &res_B) {
    if (end - start <= 1) {
        return start;
    }
    float minCost = numeric_limits<float>::max();
    int index = 0;
    for (int i = start + 1; i < end; ++i) {
        BoundBox A, B;
        for (int j = start; j < i; ++j) {
            A.Union(objects[j]->get_mesh()->getBoundBox());
        }
        for (int j = i; j < end; ++j) {
            B.Union(objects[j]->get_mesh()->getBoundBox());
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

pair<bool, float> BVHTree::intersection(BVHNode *node, Ray &ray) {
    if (!node) {
        return pair<bool, float>(false, 0.0f);
    }
    pair<bool, float> res = node->box.intersection(ray);
    if (node->primtives == 1)
        return res;
    if (res.first)
        return intersection(root->left, ray);
    else
        return intersection(root->right, ray);
}

pair<bool, float> BVHTree::intersection(Ray &ray) {
    if (!root) {
        return pair<bool, float>(false, 0.0f);
    }
    pair<bool, float> res = root->box.intersection(ray);
    if (root->primtives == 1)
        return res;
    if (res.first)
        return intersection(root->left, ray);
    else
        return intersection(root->right, ray);
}

void BVHTree::recursiveBuildBVHTree(int start, int end, BVHNode *node,
                                    int axis) {
    if (end - start <= 1)
        return;
    BoundBox A, B;
    int index = partitionWithSAH(start, end, A, B);
    // printf("partition index=%d\n", index);
    if (index - start >= 1) {
        if (index - start > 1)
            node->left = new BVHNode(A, index - start);
        else
            node->left = new BVHNode(A, index - start, objects[start]);
        recursiveBuildBVHTree(start, index, node->left, axis);
    }
    if (end - index >= 1) {
        if (end - index > 1)
            node->right = new BVHNode(B, end - index);
        else
            node->right = new BVHNode(B, end - index, objects[index]);
        recursiveBuildBVHTree(index, end, node->right, axis);
    }
}

void BVHTree::buildBVHTree(std::vector<Object *> &objs) {
    if (!objs.size())
        return;
    BoundBox res;
    for (auto &obj : objs) {
        BoundBox box = obj->get_mesh()->getBoundBox();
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
    sort(objs.begin(), objs.end(), [&](const Object *a, const Object *b) {
        BoundBox A = a->get_mesh()->getBoundBox();
        BoundBox B = b->get_mesh()->getBoundBox();
        Vector3f center_a = (A.maxVertex + B.minVertex) / 2;
        Vector3f center_b = (A.maxVertex + B.minVertex) / 2;
        return center_a[axis] < center_b[axis];
    });
    objects = objs;
    if (objects.size() == 1)
        root = new BVHNode(res, objects.size(), objects[0]);
    else
        root = new BVHNode(res, objects.size());
    //    cout << "minVert:" << endl;
    //    cout << root->box.minVertex << endl;
    //    cout << "maxVert:" << endl;
    //    cout << root->box.maxVertex << endl;
    recursiveBuildBVHTree(0, objects.size(), root, axis);
}

void BVHTree::flattenBVHTree() { depthFirstTraverse(root); }

void BVHTree::depthFirstTraverse(BVHNode *node) {
    if (!node)
        return;
    depthFirstTraverse(node->left);
    depthFirstTraverse(node->right);
}
