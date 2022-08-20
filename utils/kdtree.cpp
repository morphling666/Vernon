#include "kdtree.h"
#include <algorithm>
#include <iostream>
#include <queue>
#include <stack>
#include <unordered_map>
using namespace std;
using namespace Eigen;

namespace Vernon {

bool compareX(const Vector3f &a, const Vector3f &b) {
    if (abs(a.x() - b.x()) < 1e-6) {
        if (abs(a.y() - b.y()) < 1e-6) {
            return a.z() < b.z();
        } else
            return a.y() < b.y();
    } else {
        return a.x() < b.x();
    }
}

bool compareY(const Vector3f &a, const Vector3f &b) {
    if (abs(a.y() - b.y()) < 1e-6) {
        if (abs(a.x() - b.x()) < 1e-6) {
            return a.z() < b.z();
        } else
            return a.x() < b.x();
    } else {
        return a.y() < b.y();
    }
}

bool compareZ(const Vector3f &a, const Vector3f &b) {
    if (abs(a.z() - b.z()) < 1e-6) {
        if (abs(a.x() - b.x()) < 1e-6) {
            return a.y() < b.y();
        } else
            return a.x() < b.x();
    } else {
        return a.z() < b.z();
    }
}

#define X_AXIS 0
#define Y_AXIS 1
#define Z_AXIS 2

KdTree::KdTree(vector<Vector3f> &points) {
    size = points.size();
    sort(points.begin(), points.end(), compareX);
    int index = points.size() / 2;
    root = new KdTreeNode(points[index], index, 0);
    root->left = generateNode(root, points, 0, index, Y_AXIS);
    root->right = generateNode(root, points, index + 1, points.size(), Y_AXIS);
}

KdTreeNode *KdTree::generateNode(KdTreeNode *parent, vector<Vector3f> &points,
                                 int left, int right, int split) {
    if (right <= left) {
        return NULL;
    }
    switch (split) {
    case X_AXIS:
        sort(points.begin() + left, points.begin() + right, compareX);
        break;
    case Y_AXIS:
        sort(points.begin() + left, points.begin() + right, compareY);
        break;
    case Z_AXIS:
        sort(points.begin() + left, points.begin() + right, compareZ);
        break;
    default:
        cerr << "unknown axis" << endl;
        return NULL;
    }

    int index = left + (right - left) / 2;
    KdTreeNode *node = new KdTreeNode(points[index], index, split);
    node->parent = parent;
    node->left = generateNode(node, points, left, index, (split + 1) % 3);
    node->right = generateNode(node, points, index + 1, right, (split + 1) % 3);
    return node;
}

bool isSmaller(Vector3f &v, KdTreeNode *node) {
    switch (node->split) {
    case X_AXIS:
        return compareX(v, node->value);
    case Y_AXIS:
        return compareY(v, node->value);
    case Z_AXIS:
        return compareZ(v, node->value);
    default:
        cerr << "unknown axis" << endl;
        return false;
    }
}

void search_node(KdTreeNode *tmp, stack<KdTreeNode *> &vertex_stack,
                 Vector3f &v) {
    while (tmp) {
        vertex_stack.push(tmp);
        if (isSmaller(v, tmp)) {
            tmp = tmp->left;
        } else {
            tmp = tmp->right;
        }
    }
}

bool isLeef(KdTreeNode *node) {
    if (node->left || node->right)
        return false;
    return true;
}

vector<int> *KdTree::verify(float radius, int k, vector<Vector3f> &points,
                            Vector3f &v) {
    vector<int> *index = new vector<int>();
    priority_queue<float, vector<float>, greater<float>> dist;
    unordered_map<float, int> dist_to_vert;
    for (size_t i = 0; i < points.size(); ++i) {
        float distance = (v - points[i]).lpNorm<1>();
        dist.push(distance);
        dist_to_vert[distance] = i;
    }
    while (k) {
        cout << "dist=" << dist.top() << endl;
        float distance = dist.top();
        if (distance > radius)
            break;
        index->emplace_back(dist_to_vert[distance]);
        dist.pop();
        --k;
    }
    // cout<<endl;
    return index;
}

vector<int> *KdTree::kNN(float radius, int k, Vector3f &v) {
    vector<int> *vertex_set = new vector<int>();
    priority_queue<float> distance;
    unordered_map<float, KdTreeNode *> dist_to_vert;
    stack<KdTreeNode *> vertex_stack;
    search_node(root, vertex_stack, v);
    KdTreeNode *prev_node = NULL;
    vector<bool> visited(size, false);
    while (!vertex_stack.empty()) {
        KdTreeNode *tmp = vertex_stack.top();
        if (visited[tmp->index] == true) {
            vertex_stack.pop();
            prev_node = tmp;
            continue;
        }
        visited[tmp->index] = true;
        // cout<<" ("<<tmp->value.x()<<", "<<tmp->value.y()<<",
        // "<<tmp->value.z()<<")"<<endl;
        float dist = (tmp->value - v).lpNorm<1>();
        if (distance.size() < k) {
            distance.push(dist);
            dist_to_vert[dist] = tmp;
        } else if (distance.top() > dist) {
            dist_to_vert.erase(distance.top());
            distance.pop();
            distance.push(dist);
            dist_to_vert[dist] = tmp;
        }
        // vertex_stack.pop();
        if (!isLeef(tmp) &&
            (abs(tmp->value[tmp->split] - v[tmp->split]) < distance.top())) {
            if (tmp->left == prev_node)
                search_node(tmp->right, vertex_stack, v);
            else if (tmp->right == prev_node) {
                search_node(tmp->left, vertex_stack, v);
            }
        } else {
            vertex_stack.pop();
        }
        prev_node = tmp;
    }
    for (auto it = dist_to_vert.begin(); it != dist_to_vert.end(); ++it) {
        if (it->first < radius)
            vertex_set->emplace_back(it->second->index);
        // cout<<"dist="<<it->first<<"
        // ("<<it->second->value(0)<<","<<it->second->value(1)<<","<<it->second->value(2)<<")"<<endl;
    }
    return vertex_set;
}

void KdTree::printNode() {
    queue<KdTreeNode *> q;
    q.push(root);
    while (!q.empty()) {
        queue<KdTreeNode *> tmp;
        cout << "split=" << q.front()->split << " ";
        while (!q.empty()) {
            KdTreeNode *node = q.front();
            cout << "(" << node->value.x() << "," << node->value.y() << ","
                 << node->value.z() << ") ";
            if (node->left)
                tmp.push(node->left);
            if (node->right)
                tmp.push(node->right);
            q.pop();
        }
        q = tmp;
        cout << endl;
    }
}

}
