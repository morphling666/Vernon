#include "utils/boundbox_new.h"
#include "utils/utils.h"
#include <iostream>
using namespace Vernon;
using namespace std;

int main() {
    // vector test
//    std::vector<Eigen::Vector3f> vertices(3, Eigen::Vector3f::Zero());
//    vertices[0] = Eigen::Vector3f::Zero();
//    vertices[1] = Eigen::Vector3f(4.6,1.0, 3.2);
//    vertices[2] = Eigen::Vector3f(2, 3.5, 0);
//    BoundBox3f aabb(vertices.begin(), vertices.end());
//    std::cout << "aabb minvertex=" << aabb.minVertex << std::endl;
//    std::cout << "aabb maxvertex=" << aabb.maxVertex << std::endl;
//    SphereBoundBox3f sbb(vertices.begin(), vertices.end());
//    std::cout << "sbb radius=" << sbb.radius() << std::endl;
//    // map test
//    std::unordered_map<int, Eigen::Vector3f> vertice_map;
//    vertice_map[1] = Eigen::Vector3f::Zero();
//    vertice_map[3] = Eigen::Vector3f(4.6,1.0, 3.2);
//    vertice_map[5] = Eigen::Vector3f(2, 3.5, 0);
//    BoundBox3f aabb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) {
//        return it->second;
//    });
//    std::cout << "aabb minvertex=" << aabb_for_map.minVertex << std::endl;
//    std::cout << "aabb maxvertex=" << aabb_for_map.maxVertex << std::endl;
//    SphereBoundBox3f sbb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) {
//        return it->second;
//    });
//    std::cout << "sbb radius=" << sbb_for_map.radius() << std::endl;
    std::vector<int> numbers{23, 56, 290, 21, 93, 38, 178, 312, 112};
    radixSort(numbers, 10, 2);
    for (auto &num : numbers)
        std::cout<<num<<" ";
    std::cout<<std::endl;
	return 0;
}
