#ifndef KDTREE_H
#define KDTREE_H
#include <eigen3/Eigen/Eigen>
#include <queue>
#include <vector>

namespace Vernon {

struct KdTreeNode {
    KdTreeNode(Eigen::Vector3f &v, int idx, int sp) {
        value = v;
        index = idx;
        split = sp;
    }
    Eigen::Vector3f value;
    int index;
    int split;
    KdTreeNode *left;
    KdTreeNode *right;
    KdTreeNode *parent;
};

class KdTree {
public:
    KdTree() {}
    KdTree(std::vector<Eigen::Vector3f> &points);
    std::vector<int> *kNN(float radius, int k, Eigen::Vector3f &v);
    std::vector<int> *verify(float radius, int k,
                             std::vector<Eigen::Vector3f> &points,
                             Eigen::Vector3f &v);
    void printNode();

private:
    KdTreeNode *generateNode(KdTreeNode *parent,
                             std::vector<Eigen::Vector3f> &points, int left,
                             int right, int split);
    KdTreeNode *root;
    size_t size;
};

}

#endif // KDTREE_H
