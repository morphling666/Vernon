// #include "utils/bvh_new.h"
#include "utils/bvh.h"
#include <random>
using namespace Vernon;

struct VertexTest {
    VertexTest(const Eigen::Vector3f &pos) : position(pos) {
        Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
        Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
        aabb.buildBox(min_v, max_v);
        centroid = pos;
    }
    void rayIntersect(const Ray3f &ray, Intersection &inter) {
        Eigen::Vector3f restrict_dir = position - ray.position;
        float one_minus_costheta = 1.0 - restrict_dir.normalized().dot(ray.direction);
        // std::cout<<"costheta pos="<<one_minus_costheta<<std::endl;
        if (one_minus_costheta >= 0 && one_minus_costheta < 1e-6) {
            inter.is_hit = true;
            inter.t = restrict_dir.norm();
            // std::cout<<"hit pos="<<ray.position + inter.t * ray.direction <<std::endl;
        }
    }
    BoundBox3f aabb;
    Eigen::Vector3f centroid;
    Eigen::Vector3f position;
};

int main() {
    const int test_num = 1000000;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<VertexTest *> primitives;
    for (int i = 0; i < test_num; ++i) {
        Eigen::Vector3f test_p;
        test_p.x() = u(e);
        test_p.y() = u(e);
        test_p.z() = u(e);
        VertexTest *vertex = new VertexTest(test_p);
        primitives.emplace_back(vertex);
    }
    VertexTest *vertex = new VertexTest(Eigen::Vector3f(3, 3, 3));
    primitives.emplace_back(vertex);
    std::cout << "generate vertex end" << std::endl;
    Utils::BVHTree<VertexTest> bvh(primitives.begin(), primitives.end(), Utils::BVHTree<VertexTest>::HLBVH);
    // BVHTree bvh(primitives.begin(), primitives.end());
    std::cout << "build bvh end" << std::endl;
    Intersection intersect;
    bvh.rayIntersect(Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
    std::cerr << "inter=" << intersect.is_hit << ",t=" << intersect.t << std::endl;
    int size = primitives.size();
    for (int i = 0; i < size; ++i)
        delete primitives[i];
    return 0;
}
