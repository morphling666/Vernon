#ifndef OCTREE_H
#define OCTREE_H

//#include "basic_shape/mesh/mesh.h"
#include <vector>

struct OctreeNode {
    OctreeNode(std::pair<float, float> &x, std::pair<float, float> &y,
               std::pair<float, float> &z) {
        x_range = x;
        y_range = y;
        z_range = z;
    }
    // std::vector<HalfEdgeVertex *> points_set;
    std::vector<OctreeNode *> nodeList;
    std::pair<float, float> x_range;
    std::pair<float, float> y_range;
    std::pair<float, float> z_range;
};

class Octree {
public:
    Octree();
    Octree(size_t dep);
    std::vector<OctreeNode *> *getLeefNode();
    ~Octree() { delete root; }

private:
    void generateTree();
    OctreeNode *root;
    size_t depth;
};

#endif
