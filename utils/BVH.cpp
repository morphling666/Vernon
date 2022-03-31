#include "Scene.h"
using namespace Eigen;
using namespace std;

BVHTree::BVHTree() {}

void BVHTree::clear() {

}

int BVHTree::partitionWithSAH(int start, int end, BoundBox &res_A, BoundBox &res_B){
    if(end - start <= 1) {
        return start;
    }
    float minCost = numeric_limits<float>::max();
    int index = 0;
    for(int i = start + 1; i < end; ++i) {
        BoundBox A, B;
        for(int j = start; j < i; ++j) {
            A.Union(primitives[j]);
        }
        for(int j = i; j < end; ++j) {
            B.Union(primitives[j]);
        }
        float cost = A.surfaceArea() * (i - start) + B.surfaceArea() * (end - i);
        if(cost < minCost) {
            index = i;
            res_A = A;
            res_B = B;
        }
    }
    return index;
}

pair<bool, float> BVHTree::intersection(BVHNode *node, Ray &ray) {
    if(!node) {
        return pair<bool, float>(false, 0.0f);
    }
    pair<bool, float> res = node->box.intersection(ray);
    if(node->primtives == 1)
        return res;
    if(res.first)
        return intersection(root->left, ray);
    else
        return intersection(root->right, ray);
}

pair<bool, float> BVHTree::intersection(Ray &ray) {
    if(!root) {
        return pair<bool, float>(false, 0.0f);
    }
    pair<bool, float> res = root->box.intersection(ray);
    if(root->primtives == 1)
        return res;
    if(res.first)
        return intersection(root->left, ray);
    else
        return intersection(root->right, ray);
}

void BVHTree::recursiveBuildBVHTree(int start, int end, BVHNode *node, int axis) {
    if(end - start <= 1)
        return;
    BoundBox A, B;
    int index = partitionWithSAH(start, end, A, B);
    if(index - start >= 1) {
        node->left = new BVHNode(A, index - start);
        recursiveBuildBVHTree(start, index, node->left, axis);
    }
    if(end - index >= 1) {
        node->right = new BVHNode(B, end - index);
        recursiveBuildBVHTree(index, end, node->right, axis);
    }

}

void BVHTree::buildBVHTree(std::vector<BoundBox> &boxes) {
    BoundBox res;
    for(size_t i=0;i<boxes.size();++i){
        res.Union(boxes[i]);
    }
    float rectangle[3];
    rectangle[0] = res.maxVertex.x() - res.minVertex.x();
    rectangle[1] = res.maxVertex.y() - res.minVertex.y();
    rectangle[2] = res.maxVertex.z() - res.minVertex.z();
    float range = rectangle[0];
    int axis = 0;
    if(rectangle[1] > range){
        range = rectangle[1];
        axis = 1;
    }
    if(rectangle[2] > range){
        range = rectangle[2];
        axis = 2;
    }
    sort(boxes.begin(),boxes.end(), [&](const BoundBox &a, const BoundBox &b){
        Vector3f center_a = (a.maxVertex + a.minVertex) / 2;
        Vector3f center_b = (b.maxVertex + b.minVertex) / 2;
        return center_a[axis] < center_b[axis];
    });
    primitives = boxes;
    root = new BVHNode(res, boxes.size());
    recursiveBuildBVHTree(0, boxes.size(), root, axis);
}

void BVHTree::flattenBVHTree() {
    depthFirstTraverse(root);
}

void BVHTree::depthFirstTraverse(BVHNode *node) {
    if(!node)
        return;
    depthFirstTraverse(node->left);
    depthFirstTraverse(node->right);
}
