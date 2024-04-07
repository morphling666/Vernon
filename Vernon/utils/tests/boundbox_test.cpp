#include "geometry/common/boundbox.h"
#include <iostream>
using namespace Vernon::Geometry;
using namespace std;
class TestImpl {
public:
    ~TestImpl() { dtor(); }
    void *ptr;
    std::function<void()> dtor;
};

int main() {
    // vector test
    std::vector<Eigen::Vector3f> vertices(3, Eigen::Vector3f::Zero());
    vertices[0] = Eigen::Vector3f::Zero();
    vertices[1] = Eigen::Vector3f(4.6, 1.0, 3.2);
    vertices[2] = Eigen::Vector3f(2, 3.5, 0);
    BoundBox3f aabb(vertices.begin(), vertices.end());
    std::cout << "aabb minvertex=" << aabb.minVertex() << std::endl;
    std::cout << "aabb maxvertex=" << aabb.maxVertex() << std::endl;
    SphereBoundBox3f sbb(vertices.begin(), vertices.end());
    std::cout << "sbb radius=" << sbb.radius() << std::endl;
    // map test
    std::unordered_map<int, Eigen::Vector3f> vertice_map;
    vertice_map[1] = Eigen::Vector3f::Zero();
    vertice_map[3] = Eigen::Vector3f(4.6, 1.0, 3.2);
    vertice_map[5] = Eigen::Vector3f(2, 3.5, 0);
    BoundBox3f aabb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) { return it->second; });
    std::cout << "aabb minvertex=" << aabb_for_map.minVertex() << std::endl;
    std::cout << "aabb maxvertex=" << aabb_for_map.maxVertex() << std::endl;
    SphereBoundBox3f sbb_for_map(vertice_map.begin(), vertice_map.end(), [](auto it) { return it->second; });
    std::cout << "sbb radius=" << sbb_for_map.radius() << std::endl;
    std::unique_ptr<TestImpl> impl = std::make_unique<TestImpl>();
    BoundBox3f *aabb3f = new BoundBox3f(vertices.begin(), vertices.end());
    impl->ptr = aabb3f;
    impl->dtor = [aabb3f]() { delete aabb3f; };
    return 0;
}
