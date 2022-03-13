#include "octree.h"
#include <iostream>
#include <queue>

using namespace std;

Octree::Octree() {
    std::pair<float, float> x_range(-1.0f, 1.0f);
    std::pair<float, float> y_range(-1.0f, 1.0f);
    std::pair<float, float> z_range(-1.0f, 1.0f);
    root = new OctreeNode(x_range, y_range, z_range);
    depth = 0;
    generateTree();
}

Octree::Octree(size_t dep) {
    std::pair<float, float> x_range(-1.0f, 1.0f);
    std::pair<float, float> y_range(-1.0f, 1.0f);
    std::pair<float, float> z_range(-1.0f, 1.0f);
    root = new OctreeNode(x_range, y_range, z_range);
    depth = dep;
    generateTree();
}

void Octree::generateTree() {
    queue<OctreeNode *> q;
    q.push(root);
    size_t i = 0;
    while (i != depth) {
        queue<OctreeNode *> tmp;
        // cout<<q.size()<<endl;
        while (!q.empty()) {
            OctreeNode *node = q.front();
            for (int j = 0; j < 8; ++j) {
                pair<float, float> x;
                pair<float, float> y;
                pair<float, float> z;
                if (j % 2 == 0) {
                    x = {(node->x_range.second + node->x_range.first) / 2,
                         node->x_range.second};
                } else {
                    x = {node->x_range.first,
                         (node->x_range.second + node->x_range.first) / 2};
                }
                if (j % 4 < 2) {
                    y = {(node->y_range.second + node->y_range.first) / 2,
                         node->y_range.second};
                } else {
                    y = {node->y_range.first,
                         (node->y_range.second + node->y_range.first) / 2};
                }
                if (j < 4) {
                    z = {node->z_range.first,
                         (node->z_range.second + node->z_range.first) / 2};
                } else {
                    z = {(node->z_range.second + node->z_range.first) / 2,
                         node->z_range.second};
                }
                // cout<<"point="<<x.first<<", "<<x.second<<", "<<y.first<<",
                // "<<y.second<<", "<<z.first<<", "<<z.second<<endl;
                OctreeNode *newNode = new OctreeNode(x, y, z);
                node->nodeList.emplace_back(newNode);
                tmp.push(node->nodeList[j]);
            }
            q.pop();
        }
        q = tmp;
        ++i;
    }
}

vector<OctreeNode *> *Octree::getLeefNode() {
    vector<OctreeNode *> *nodeList = new vector<OctreeNode *>();
    queue<OctreeNode *> q;
    q.push(root);
    size_t i = 0;
    while (i != depth) {
        queue<OctreeNode *> tmp;
        while (!q.empty()) {
            OctreeNode *node = q.front();
            for (int j = 0; j < 8; ++j) {
                pair<float, float> x = node->nodeList[j]->x_range;
                pair<float, float> y = node->nodeList[j]->y_range;
                pair<float, float> z = node->nodeList[j]->z_range;
                tmp.push(node->nodeList[j]);
                // cout<<"point="<<x.first<<", "<<x.second<<", "<<y.first<<",
                // "<<y.second<<", "<<z.first<<", "<<z.second<<endl;
            }
            q.pop();
        }
        q = tmp;
        ++i;
    }
    while (!q.empty()) {
        nodeList->emplace_back(q.front());
        q.pop();
    }
    return nodeList;
}
