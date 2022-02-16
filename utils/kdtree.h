#ifndef KDTREE_H
#define KDTREE_H
#include <eigen3/Eigen/Eigen>
#include <vector>
#include <queue>

struct KdTreeNode{
    KdTreeNode(Eigen::Vector3f &v, int idx, int sp){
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

class KdTree
{
public:
    KdTree(std::vector<Eigen::Vector3f> &points);
    std::vector<KdTreeNode *> *kNN(int k, Eigen::Vector3f &v);
    std::vector<int> *verify(int k, std::vector<Eigen::Vector3f> &points, Eigen::Vector3f &v);
    void printNode();
private:
    KdTreeNode *generateNode(KdTreeNode *parent, std::vector<Eigen::Vector3f> &points, int left, int right, int split);
    KdTreeNode *root;
    std::vector<std::priority_queue<KdTreeNode *>> p;
};

#endif // KDTREE_H
