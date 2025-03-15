#include "marching_cubes.h"
// #include <iostream>
using namespace std;
using namespace Eigen;

namespace vernon {
namespace geometry {

MarchingCubes::MarchingCubes() {
    edgeMap[1] = {0, 1};
    edgeMap[2] = {1, 2};
    edgeMap[3] = {2, 3};
    edgeMap[4] = {3, 0};
    edgeMap[5] = {4, 5};
    edgeMap[6] = {5, 6};
    edgeMap[7] = {6, 7};
    edgeMap[8] = {7, 4};
    edgeMap[9] = {0, 4};
    edgeMap[10] = {1, 5};
    edgeMap[11] = {3, 7};
    edgeMap[12] = {2, 6};
    octree = make_unique<utils::Octree>(0);
}

MarchingCubes::MarchingCubes(const AxisAlignedBound3f &box, int level) {
    edgeMap[1] = {0, 1};
    edgeMap[2] = {1, 2};
    edgeMap[3] = {2, 3};
    edgeMap[4] = {3, 0};
    edgeMap[5] = {4, 5};
    edgeMap[6] = {5, 6};
    edgeMap[7] = {6, 7};
    edgeMap[8] = {7, 4};
    edgeMap[9] = {0, 4};
    edgeMap[10] = {1, 5};
    edgeMap[11] = {3, 7};
    edgeMap[12] = {2, 6};
    octree = make_unique<utils::Octree>(box, level);
}

MarchingCubes::MarchingCubes(int level) {
    edgeMap[1] = {0, 1};
    edgeMap[2] = {1, 2};
    edgeMap[3] = {2, 3};
    edgeMap[4] = {3, 0};
    edgeMap[5] = {4, 5};
    edgeMap[6] = {5, 6};
    edgeMap[7] = {6, 7};
    edgeMap[8] = {7, 4};
    edgeMap[9] = {0, 4};
    edgeMap[10] = {1, 5};
    edgeMap[11] = {3, 7};
    edgeMap[12] = {2, 6};
    octree = make_unique<utils::Octree>(level);
}

} // namespace geometry
} // namespace vernon
