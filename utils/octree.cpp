#include "octree.h"
#include <iostream>
#include <queue>
using namespace Eigen;
using namespace std;

namespace Vernon {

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

Octree::Octree(const BoundBox &box, int dep) {
    root = new OctreeNode(box);
    depth = dep;
    generateTree();
}

// boundbox layout: think as Tensor HWC
std::unique_ptr<std::vector<BoundBox>> getChildrenNode(OctreeNode *node) {
    unique_ptr<vector<BoundBox>> boxes;
    float mid_x = (node->box.minVertex.x() + node->box.maxVertex.x()) / 2.0;
    float mid_y = (node->box.minVertex.y() + node->box.maxVertex.y()) / 2.0;
    float mid_z = (node->box.minVertex.z() + node->box.maxVertex.z()) / 2.0;
    Vector3f minVertex;
    Vector3f maxVertex;
    // 0
    minVertex = Vector3f(node->box.minVertex.x(), mid_y, mid_z);
    maxVertex = Vector3f(mid_x, node->box.maxVertex.y(), node->box.maxVertex.z());
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 1
    minVertex = Vector3f(node->box.minVertex.x(), mid_y, node->box.minVertex.z());
    maxVertex = Vector3f(mid_x, node->box.maxVertex.y(), mid_z);
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 2
    minVertex = Vector3f(mid_x, mid_y, mid_z);
    maxVertex = Vector3f(node->box.maxVertex.x(), node->box.maxVertex.y(), node->box.maxVertex.z());
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 3
    minVertex = Vector3f(mid_x, mid_y, node->box.minVertex.z());
    maxVertex = Vector3f(node->box.maxVertex.x(), node->box.maxVertex.y(), mid_z);
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 4
    minVertex = Vector3f(node->box.minVertex.x(), node->box.minVertex.y(), mid_z);
    maxVertex = Vector3f(mid_x, mid_y, node->box.maxVertex.z());
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 5
    minVertex = Vector3f(node->box.minVertex.x(), node->box.minVertex.y(), node->box.minVertex.z());
    maxVertex = Vector3f(mid_x, mid_y, mid_z);
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 6
    minVertex = Vector3f(mid_x, node->box.minVertex.y(), mid_z);
    maxVertex = Vector3f(node->box.maxVertex.x(), mid_y, node->box.maxVertex.z());
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    // 7
    minVertex = Vector3f(mid_x, node->box.minVertex.y(), node->box.minVertex.z());
    maxVertex = Vector3f(node->box.maxVertex.x(), mid_y, mid_z);
    boxes->emplace_back(BoundBox(minVertex, maxVertex));
    return boxes;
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

unique_ptr<vector<OctreeNode *>> Octree::getLeefNode() {
    unique_ptr<vector<OctreeNode *>> nodeList = make_unique<vector<OctreeNode *>>();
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

// 4 5
// 6 7
// ----
// 0 1
// 2 3

void Octree::buildHierarchy(vector<Vector3f> &points, int max_level) {
    root = new OctreeNode();
    root->box.buildBox(points);
    queue<OctreeNode *> q;
    q.push(root);
    depth = max_level;
    for (int i = 0; i < max_level; ++i) {
        queue<OctreeNode *> tmp;
        // cout<<q.size()<<endl;
        while (!q.empty()) {
            OctreeNode *node = q.front();
            Vector3f centroid = node->box.centroid;
            for (int j = 0; j < 8; ++j) {
                OctreeNode *newNode = new OctreeNode();
                BoundBox box;
                if (j == 0) {
                    box = BoundBox(node->box.minVertex, centroid);
                } else if (j == 1) {
                    Vector3f minVertex(centroid.x(), node->box.minVertex.y(),
                                       node->box.minVertex.z());
                    Vector3f maxVertex(node->box.maxVertex.x(), centroid.y(),
                                       centroid.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 2) {
                    Vector3f minVertex(node->box.minVertex.x(),
                                       node->box.minVertex.y(), centroid.z());
                    Vector3f maxVertex(centroid.x(), centroid.y(),
                                       node->box.maxVertex.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 3) {
                    Vector3f minVertex(centroid.x(), node->box.minVertex.y(),
                                       centroid.z());
                    Vector3f maxVertex(node->box.maxVertex.x(), centroid.y(),
                                       node->box.maxVertex.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 4) {
                    Vector3f minVertex(node->box.minVertex.x(), centroid.y(),
                                       node->box.minVertex.z());
                    Vector3f maxVertex(centroid.x(), node->box.maxVertex.y(),
                                       centroid.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 5) {
                    Vector3f minVertex(centroid.x(), centroid.y(),
                                       node->box.minVertex.z());
                    Vector3f maxVertex(node->box.maxVertex.x(),
                                       node->box.maxVertex.y(), centroid.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 6) {
                    Vector3f minVertex(node->box.minVertex.x(), centroid.y(),
                                       centroid.z());
                    Vector3f maxVertex(centroid.x(), node->box.maxVertex.y(),
                                       node->box.maxVertex.z());
                    box = BoundBox(minVertex, maxVertex);
                } else if (j == 7) {
                    box = BoundBox(centroid, node->box.maxVertex);
                }
                bool is_empty_box = true;
                vector<int> vert_idx;
                for (size_t k = 0; k < points.size(); ++k) {
                    if (box.isInBox(points[k])) {
                        is_empty_box = false;
                        vert_idx.emplace_back(k);
                    }
                }
                if (!is_empty_box) {
                    newNode->value = vert_idx;
                    node->nodeList.emplace_back(newNode);
                    tmp.push(newNode);
                }
            }
            q.pop();
        }
        q = tmp;
    }
}

void Octree::deleteNode(OctreeNode *node) {
    if (!node)
        return;
    int size = node->nodeList.size();
    for(int i = 0; i < size; ++i) {
        deleteNode(node->nodeList[i]);
    }
    delete node;
}

Octree::~Octree() {
    deleteNode(root);
}

}
