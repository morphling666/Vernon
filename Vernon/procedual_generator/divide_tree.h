#ifndef DIVIDETREE_H
#define DIVIDETREE_H

#include "utils/graph.h"

namespace vernon {

class DivideTree : public Graph {
public:
    DivideTree();
    std::vector<float> height_map;
    std::vector<Eigen::Vector3f> nodes_position;
};

} // namespace vernon
#endif // DIVIDETREE_H
