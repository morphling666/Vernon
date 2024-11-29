#include "arch/ecs_old/entity_manager.h"
#include "utils/bvh.h"
#include <gtest/gtest.h>
#include <random>
using namespace Vernon;

// struct VertexTest {
//     VertexTest(const Eigen::Vector3f &pos) : position(pos) {
//         Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
//         Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
//         aabb.buildBox(min_v, max_v);
//         centroid = pos;
//     }
//     void rayIntersect(const Ray3f &ray, Intersection &inter) {
//         Eigen::Vector3f restrict_dir = position - ray.position;
//         float one_minus_costheta = 1.0 - restrict_dir.normalized().dot(ray.direction);
//         // std::cout<<"costheta pos="<<one_minus_costheta<<std::endl;
//         if (one_minus_costheta >= 0 && one_minus_costheta < 1e-6) {
//             inter.is_hit = true;
//             inter.t = restrict_dir.norm();
//             // std::cout<<"hit pos="<<ray.position + inter.t * ray.direction <<std::endl;
//         }
//     }
//     BoundBox3f aabb;
//     Eigen::Vector3f centroid;
//     Eigen::Vector3f position;
// };

struct VertexTest {
    VertexTest() : position(Eigen::Vector3f::Zero()), centroid(Eigen::Vector3f::Zero()) {}
    VertexTest(const Eigen::Vector3f &point) : position(point), centroid(point) {}
    Eigen::Vector3f position;
    Eigen::Vector3f centroid;
};

using VertexTestArche = ECS::ArcheType<VertexTest, Geometry::AxisAlignedBound3f, Geometry::RayIntersectFunction>;
class TestSytem {
public:
    TestSytem(ECS::EntityManager *manager) : _manager(manager) {}
    void initEntity(ECS::Entity vertex, const Eigen::Vector3f &pos) {
        _manager->getComponent<VertexTest>(vertex).position = pos;
        _manager->getComponent<VertexTest>(vertex).centroid = pos;
        Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
        Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
        _manager->getComponent<Geometry::AxisAlignedBound3f>(vertex).buildBound(min_v, max_v);
        _manager->getComponent<Geometry::RayIntersectFunction>(vertex) =
            [this, vertex](const Geometry::Ray3f &ray, Geometry::RayIntersectionf &inter) {
                // std::cout <<"inter vertex="<<vertex<<std::endl;
                Eigen::Vector3f &position = _manager->getComponent<VertexTest>(vertex).position;
                Eigen::Vector3f restrict_dir = position - ray.position();
                float one_minus_costheta = 1.0 - restrict_dir.normalized().dot(ray.direction());
                // std::cout<<"costheta pos="<<one_minus_costheta<<std::endl;
                if (one_minus_costheta >= 0 && one_minus_costheta < 1e-6) {
                    inter.is_hit = true;
                    inter.t = restrict_dir.norm();
                    // std::cout<<"hit pos="<<ray.position + inter.t * ray.direction <<std::endl;
                }
            };
    }

protected:
    ECS::EntityManager *_manager;
};

class BVHTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    BVHTest() {}

    // Class members declared here can be used by all tests in the test suite
    // for Foo.
    ECS::EntityManager manager;
};

TEST_F(BVHTest, BVHEcs) {
    TestSytem system(&manager);
    const int test_num = 1000000;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<ECS::Entity> primitives = manager.createEntity<VertexTestArche>(test_num + 1);
    std::cout << "start vertex init" << std::endl;
    for (int i = 0; i < test_num; ++i) {
        Eigen::Vector3f test_p;
        test_p.x() = u(e);
        test_p.y() = u(e);
        test_p.z() = u(e);
        system.initEntity(primitives[i], test_p);
    }
    system.initEntity(primitives[test_num], Eigen::Vector3f(3, 3, 3));
    std::cout << "generate vertex end" << std::endl;
    Utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [this](auto it) {
            Utils::BVHPrimitive prim;
            prim.centroid = manager.getComponent<VertexTest>(*it).centroid;
            prim.aabb = manager.getComponent<Geometry::AxisAlignedBound3f>(*it);
            prim.ray_intersection = manager.getComponent<Geometry::RayIntersectFunction>(*it);
            return prim;
        },
        Utils::BVHTree::HLBVH);
    // BVHTree bvh(primitives.begin(), primitives.end());
    std::cout << "build bvh end" << std::endl;
    Geometry::RayIntersectionf intersect;
    bvh.rayIntersect(Geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
    std::cout << "inter=" << intersect.is_hit << ",t=" << intersect.t << std::endl;
    EXPECT_EQ(intersect.is_hit, true);
}

// TEST_F(BVHTest, BVHNormal) {
//     const int test_num = 1000000;
//     std::random_device r;
//     std::default_random_engine e{r()};
//     std::uniform_real_distribution<float> u(-100.0f, 100.0f);
//     std::vector<VertexTest *> primitives;
//     for (int i = 0; i < test_num; ++i) {
//         Eigen::Vector3f test_p;
//         test_p.x() = u(e);
//         test_p.y() = u(e);
//         test_p.z() = u(e);
//         VertexTest *vertex = new VertexTest(test_p);
//         primitives.emplace_back(vertex);
//     }
//     VertexTest *vertex = new VertexTest(Eigen::Vector3f(3, 3, 3));
//     primitives.emplace_back(vertex);
//     std::cout << "generate vertex end" << std::endl;
//     Utils::BVHTree bvh(
//         primitives.begin(), primitives.end(),
//         [this](auto it) {
//             Utils::BVHPrimitive prim;
//             prim.centroid = it.centroid;
//             prim.aabb = &(manager.getComponent<Geometry::BoundBox3f>(*it));
//             prim.ray_intersection = manager.getComponent<Geometry::RayIntersectFunction>(*it);
//             return prim;
//         },
//         Utils::BVHTree::HLBVH);
//     // BVHTree bvh(primitives.begin(), primitives.end());
//     std::cout << "build bvh end" << std::endl;
//     Geometry::Intersection intersect;
//     bvh.rayIntersect(Geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
//     std::cerr << "inter=" << intersect.is_hit << ",t=" << intersect.t << std::endl;
//     int size = primitives.size();
//     for (int i = 0; i < size; ++i)
//         delete primitives[i];
// }
