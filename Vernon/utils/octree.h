#ifndef OCTREE_H
#define OCTREE_H

#include <eigen3/Eigen/Eigen>
#include <vector>

#include "geometry/common/bound.hpp"

namespace Vernon {
namespace Utils {
// TODO: use template to generalize value type
struct OctreeNode {
    OctreeNode() {}
    OctreeNode(const Geometry::AxisAlignedBound3f &bb) {
        box = bb;
        x_range = {bb.minVertex().x(), bb.maxVertex().x()};
        y_range = {bb.minVertex().y(), bb.maxVertex().y()};
        z_range = {bb.minVertex().z(), bb.maxVertex().z()};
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
    Geometry::AxisAlignedBound3f box;
    std::vector<int> value;
};

class Octree {
public:
    Octree(const Geometry::AxisAlignedBound3f &box, int dep);
    Octree(size_t dep);
    Octree();
    std::vector<OctreeNode *> getLeefNode();
    std::vector<Geometry::AxisAlignedBound3f> getChildrenNode(OctreeNode *node);
    void buildHierarchy(std::vector<Eigen::Vector3f> &points, int max_level = 4);
    void deleteNode(OctreeNode *node);
    ~Octree();

private:
    void generateTree();
    OctreeNode *root;
    size_t depth;
};

} // namespace Utils
} // namespace Vernon

#endif
