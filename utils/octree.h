#ifndef OCTREE_H
#define OCTREE_H

//#include "basic_shape/mesh/mesh.h"
//#include "boundbox.h"
#include "boundbox_new.h"
#include <eigen3/Eigen/Eigen>
#include <vector>

namespace Vernon {
// TODO: use template to generalize value type
struct OctreeNode {
    OctreeNode() {}
    OctreeNode(const BoundBox3f &bb) {
        box = bb;
        x_range = {bb.minVertex.x(), bb.maxVertex.x()};
        y_range = {bb.minVertex.y(), bb.maxVertex.y()};
        z_range = {bb.minVertex.z(), bb.maxVertex.z()};
    }
    OctreeNode(std::pair<float, float> &x, std::pair<float, float> &y, std::pair<float, float> &z) {
        x_range = x;
        y_range = y;
        z_range = z;
    }
    // std::vector<HalfEdgeVertex *> points_set;
    std::vector<OctreeNode *> nodeList;
    std::pair<float, float> x_range;
    std::pair<float, float> y_range;
    std::pair<float, float> z_range;
    BoundBox3f box;
    std::vector<int> value;
};

class Octree {
public:
    Octree(const BoundBox3f &box, int dep);
    Octree(size_t dep);
    Octree();
    std::unique_ptr<std::vector<OctreeNode *>> getLeefNode();
    std::unique_ptr<std::vector<BoundBox3f>> getChildrenNode(OctreeNode *node);
    void buildHierarchy(std::vector<Eigen::Vector3f> &points, int max_level = 4);
    void deleteNode(OctreeNode *node);
    ~Octree();

private:
    void generateTree();
    OctreeNode *root;
    size_t depth;
};

} // namespace Vernon

#endif
