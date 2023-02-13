#include <random>
#include "utils/bvh_new.h"
using namespace Vernon;

struct VertexTest : public Primitive {
    VertexTest(const VernonVector3 &pos) : position(pos) {
        VernonVector3 min_v = pos - VernonVector3(0.1, 0.1, 0.1);
        VernonVector3 max_v = pos + VernonVector3(0.1, 0.1, 0.1);
        aabb.buildBox(min_v, max_v);
        centroid = pos;
    }
    Intersection rayIntersect(const Ray3f &ray) override {
        Intersection inter;
        VernonVector3 restrict_dir = position - ray.position;
        float one_minus_costheta = 1.0 - restrict_dir.normalized().dot(ray.direction);
        //std::cout<<"costheta pos="<<one_minus_costheta<<std::endl;
        if (one_minus_costheta >= 0 && one_minus_costheta < 1e-6) {
            inter.is_hit = true;
            inter.t = restrict_dir.norm();
            //std::cout<<"hit pos="<<ray.position + inter.t * ray.direction <<std::endl;
        }
        return inter;
    }
    VernonVector3 position;
};

int main() {
    const int test_num = 1000000;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<Vernon::Primitive *> primitives;
    for (int i = 0; i < test_num; ++i) {
        VernonVector3 test_p;
        test_p.x() = u(e);
        test_p.y() = u(e);
        test_p.z() = u(e);
        VertexTest *vertex = new VertexTest(test_p);
        primitives.emplace_back(vertex);
    }
    VertexTest *vertex = new VertexTest(VernonVector3(3, 3, 3));
    primitives.emplace_back(vertex);
    std::cout << "generate vertex end" <<std::endl;
    BVHTree bvh(primitives.begin(), primitives.end(), BVHTree::HLBVH);
    //BVHTree bvh(primitives.begin(), primitives.end());
    std::cout << "build bvh end" <<std::endl;
    Intersection intersect = bvh.rayIntersect(Ray3f(Vernon::VernonVector3(0, 0, 0), VernonVector3(1, 1, 1)));
    std::cerr << "inter=" << intersect.is_hit<<",t="<<intersect.t<<std::endl;
    int size = primitives.size();
    for (int i = 0; i < size; ++i)
        delete primitives[i];
    return 0;
}
