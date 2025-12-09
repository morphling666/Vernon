#include "arch/ecs_old/entity_manager.h"
#include "utils/bvh.hpp"
#include <gtest/gtest.h>
#include <random>
using namespace vernon;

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

using VertexTestArche = ecs::ArcheType<VertexTest, geometry::AxisAlignedBound3f, geometry::RayIntersectFunction>;
class TestSytem {
public:
    TestSytem(ecs::EntityManager *manager) : _manager(manager) {}
    void initEntity(ecs::Entity vertex, const Eigen::Vector3f &pos) {
        _manager->getComponent<VertexTest>(vertex).position = pos;
        _manager->getComponent<VertexTest>(vertex).centroid = pos;
        Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
        Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
        _manager->getComponent<geometry::AxisAlignedBound3f>(vertex).buildBound(min_v, max_v);
        _manager->getComponent<geometry::RayIntersectFunction>(vertex) =
            [this, vertex](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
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
    ecs::EntityManager *_manager;
};

class BVHTest : public testing::Test {
protected:
    // You can remove any or all of the following functions if their bodies would
    // be empty.

    BVHTest() {}

    // Class members declared here can be used by all tests in the test suite
    // for Foo.
    ecs::EntityManager manager;
};

TEST_F(BVHTest, BVHEcs) {
    TestSytem system(&manager);
    const int test_num = 1000000;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<ecs::Entity> primitives = manager.createEntity<VertexTestArche>(test_num + 1);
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
    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [this](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = manager.getComponent<VertexTest>(*iter).centroid;
            prim.aabb = manager.getComponent<geometry::AxisAlignedBound3f>(*iter);
            prim.ray_intersection = manager.getComponent<geometry::RayIntersectFunction>(*iter);
            return prim;
        },
        utils::BVHTree::HLBVH);
    // BVHTree bvh(primitives.begin(), primitives.end());
    std::cout << "build bvh end" << std::endl;
    geometry::RayIntersectionf intersect;
    bvh.rayIntersect(geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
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
//     utils::BVHTree bvh(
//         primitives.begin(), primitives.end(),
//         [this](auto it) {
//             utils::BVHPrimitive prim;
//             prim.centroid = it.centroid;
//             prim.aabb = &(manager.getComponent<geometry::BoundBox3f>(*it));
//             prim.ray_intersection = manager.getComponent<geometry::RayIntersectFunction>(*it);
//             return prim;
//         },
//         utils::BVHTree::HLBVH);
//     // BVHTree bvh(primitives.begin(), primitives.end());
//     std::cout << "build bvh end" << std::endl;
//     geometry::Intersection intersect;
//     bvh.rayIntersect(geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
//     std::cerr << "inter=" << intersect.is_hit << ",t=" << intersect.t << std::endl;
//     int size = primitives.size();
//     for (int i = 0; i < size; ++i)
//         delete primitives[i];
// }
