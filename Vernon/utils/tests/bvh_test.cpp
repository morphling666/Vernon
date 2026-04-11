#include "arch/ecs_old/entity_manager.h"
#include "utils/bvh.hpp"
#include <gtest/gtest.h>
#include <random>
using namespace vernon;

struct VertexTest {
    VertexTest() : position(Eigen::Vector3f::Zero()), centroid(Eigen::Vector3f::Zero()) {}
    VertexTest(const Eigen::Vector3f &point) : position(point), centroid(point) {}
    Eigen::Vector3f position;
    Eigen::Vector3f centroid;
};

using VertexTestArche = ecs::ArcheType<VertexTest, geometry::AxisAlignedBound3f, geometry::RayIntersectFunction>;
class TestSytem {
public:
    TestSytem(ecs::EntityManager *manager) : manager_(manager) {}
    void initEntity(ecs::Entity vertex, const Eigen::Vector3f &pos) {
        manager_->getComponent<VertexTest>(vertex).position = pos;
        manager_->getComponent<VertexTest>(vertex).centroid = pos;
        Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
        Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
        manager_->getComponent<geometry::AxisAlignedBound3f>(vertex).buildBound(min_v, max_v);
        manager_->getComponent<geometry::RayIntersectFunction>(vertex) =
            [this, vertex](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
                // std::cout <<"inter vertex="<<vertex<<std::endl;
                Eigen::Vector3f &position = manager_->getComponent<VertexTest>(vertex).position;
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

private:
    ecs::EntityManager *manager_;
};

TEST(BVHTest, BVHEcs) {
    ecs::EntityManager manager;
    TestSytem system(&manager);
    const int test_num = 1000000;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<ecs::Entity> primitives = manager.createEntity<VertexTestArche>(test_num + 1);

    for (int i = 0; i < test_num; ++i) {
        Eigen::Vector3f test_p;
        test_p.x() = u(e);
        test_p.y() = u(e);
        test_p.z() = u(e);
        system.initEntity(primitives[i], test_p);
    }
    system.initEntity(primitives[test_num], Eigen::Vector3f(3, 3, 3));

    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [&manager](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = manager.getComponent<VertexTest>(*iter).centroid;
            prim.aabb = manager.getComponent<geometry::AxisAlignedBound3f>(*iter);
            prim.ray_intersection = manager.getComponent<geometry::RayIntersectFunction>(*iter);
            return prim;
        },
        utils::BVHTree::HLBVH);

    geometry::RayIntersectionf intersect;
    bvh.rayIntersect(geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
    // std::cout << "inter=" << intersect.is_hit << ",t=" << intersect.t << std::endl;
    EXPECT_EQ(intersect.is_hit, true);
    EXPECT_LT(intersect.t, 5.197);
}

struct SimpleShape {
    SimpleShape(const Eigen::Vector3f &pos) : position(pos), center(pos) {
        Eigen::Vector3f min_v = pos - Eigen::Vector3f(0.1, 0.1, 0.1);
        Eigen::Vector3f max_v = pos + Eigen::Vector3f(0.1, 0.1, 0.1);
        aabb.buildBound(min_v, max_v);
    }
    void rayIntersect(const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
        Eigen::Vector3f restrict_dir = position - ray.position();
        float one_minus_costheta = 1.0 - restrict_dir.normalized().dot(ray.direction());
        // std::cout<<"costheta pos="<<one_minus_costheta<<std::endl;
        if (one_minus_costheta >= 0 && one_minus_costheta < 1e-6) {
            inter.is_hit = true;
            inter.t = restrict_dir.norm();
            // std::cout<<"hit pos="<<ray.position + inter.t * ray.direction <<std::endl;
        }
    }
    geometry::AxisAlignedBound3f aabb;
    Eigen::Vector3f center;
    Eigen::Vector3f position;
};

// Shared setup for BVHRebuild step-by-step tests: build primitives; ray (0,0,0)->(1,1,1) must hit.
static void makeBvhRebuildPrerequisites(int test_num, std::vector<SimpleShape> &primitives_out,
                                        std::default_random_engine &e, std::uniform_real_distribution<float> &u) {
    primitives_out.clear();
    primitives_out.reserve(test_num * 2 + 1);
    for (int i = 0; i < test_num; ++i) {
        primitives_out.emplace_back(Eigen::Vector3f(u(e), u(e), u(e)));
    }
    primitives_out.emplace_back(Eigen::Vector3f(3, 3, 3));
}

static void expectRayHit(const utils::BVHTree &bvh) {
    geometry::RayIntersectionf intersect;
    bvh.rayIntersect(geometry::Ray3f(Eigen::Vector3f(0, 0, 0), Eigen::Vector3f(1, 1, 1)), intersect);
    EXPECT_TRUE(intersect.is_hit) << "Ray (0,0,0)->(1,1,1) should hit";
    EXPECT_LT(intersect.t, 5.197f);
}

// Step 1: Refit only — use to isolate memory/thread issues in refitOne/refitImpl.
TEST(BVHTest, BVHRefitOnly) {
    const int test_num = 1000;
    const int leaf_size = 4;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<SimpleShape> primitives;
    makeBvhRebuildPrerequisites(test_num, primitives, e, u);

    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = iter->center;
            prim.aabb = iter->aabb;
            prim.ray_intersection = [iter](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
                iter->rayIntersect(ray, inter);
            };
            return prim;
        },
        utils::BVHTree::HLBVH, leaf_size);
    expectRayHit(bvh);

    for (int i = 0; i < test_num; ++i) {
        utils::BVHPrimitive prim;
        SimpleShape &shape = primitives[i];
        prim.handle = &shape;
        SimpleShape new_shape(Eigen::Vector3f(u(e), u(e), u(e)));
        prim.centroid = new_shape.center;
        prim.aabb = new_shape.aabb;
        prim.ray_intersection = [i, &primitives](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
            primitives[i].rayIntersect(ray, inter);
        };
        bvh.refitOne(prim);
        expectRayHit(bvh);
    }
}

// Step 2: Erase only — use to isolate memory/thread issues in erase/eraseImpl.
TEST(BVHTest, BVHEraseOnly) {
    const int test_num = 1000;
    const int leaf_size = 4;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<SimpleShape> primitives;
    makeBvhRebuildPrerequisites(test_num, primitives, e, u);

    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = iter->center;
            prim.aabb = iter->aabb;
            prim.ray_intersection = [iter](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
                iter->rayIntersect(ray, inter);
            };
            return prim;
        },
        utils::BVHTree::HLBVH, leaf_size);
    expectRayHit(bvh);

    for (int i = 0; i < test_num; ++i) {
        SimpleShape &shape = primitives[i];
        bvh.erase(&shape);
        expectRayHit(bvh);
    }
}

// Step 3: Insert only — use to isolate memory/thread issues in insert/insertImpl.
TEST(BVHTest, BVHInsertOnly) {
    const int test_num = 1000;
    const int leaf_size = 4;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<SimpleShape> primitives;
    makeBvhRebuildPrerequisites(test_num, primitives, e, u);

    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = iter->center;
            prim.aabb = iter->aabb;
            prim.ray_intersection = [iter](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
                iter->rayIntersect(ray, inter);
            };
            return prim;
        },
        utils::BVHTree::HLBVH, leaf_size);
    expectRayHit(bvh);

    for (int i = 0; i < test_num; ++i) {
        utils::BVHPrimitive prim;
        primitives.emplace_back(Eigen::Vector3f(u(e), u(e), u(e)));
        SimpleShape &shape = primitives.back();
        prim.handle = &shape;
        prim.centroid = shape.center;
        prim.aabb = shape.aabb;
        prim.ray_intersection = [i, test_num, &primitives](const geometry::Ray3f &ray,
                                                           geometry::RayIntersectionf &inter) {
            primitives[i + 1 + test_num].rayIntersect(ray, inter);
        };
        bvh.insert(prim);
        expectRayHit(bvh);
    }
}

TEST(BVHTest, BVHRebuild) {
    const int test_num = 10000;
    const int max_leaf_size = 10;
    std::random_device r;
    std::default_random_engine e{r()};
    std::uniform_real_distribution<float> u(-100.0f, 100.0f);
    std::vector<SimpleShape> primitives;
    primitives.reserve(test_num * 2 + 1);
    for (int i = 0; i < test_num; ++i) {
        Eigen::Vector3f test_p;
        test_p.x() = u(e);
        test_p.y() = u(e);
        test_p.z() = u(e);
        primitives.emplace_back(test_p);
    }
    primitives.emplace_back(Eigen::Vector3f(3, 3, 3));

    utils::BVHTree bvh(
        primitives.begin(), primitives.end(),
        [](auto iter) {
            utils::BVHPrimitive prim;
            prim.handle = &(*iter);
            prim.centroid = iter->center;
            prim.aabb = iter->aabb;
            prim.ray_intersection = [iter](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
                iter->rayIntersect(ray, inter);
            };
            return prim;
        },
        utils::BVHTree::HLBVH, 3);

    expectRayHit(bvh);

    for (int i = 0; i < test_num; ++i) {
        utils::BVHPrimitive prim;
        SimpleShape &shape = primitives[i];
        prim.handle = &shape;
        SimpleShape new_shape(Eigen::Vector3f(u(e), u(e), u(e)));
        prim.centroid = new_shape.center;
        prim.aabb = new_shape.aabb;
        prim.ray_intersection = [i, &primitives](const geometry::Ray3f &ray, geometry::RayIntersectionf &inter) {
            primitives[i].rayIntersect(ray, inter);
        };
        bvh.refitOne(prim);
        expectRayHit(bvh);
    }
    for (int i = 0; i < test_num; ++i) {
        utils::BVHPrimitive prim;
        SimpleShape &shape = primitives[i];
        bvh.erase(&shape);
        expectRayHit(bvh);
    }
    for (int i = 0; i < test_num; ++i) {
        utils::BVHPrimitive prim;
        primitives.emplace_back(Eigen::Vector3f(u(e), u(e), u(e)));
        SimpleShape &shape = primitives.back();
        prim.handle = &shape;
        prim.centroid = shape.center;
        prim.aabb = shape.aabb;
        prim.ray_intersection = [i, test_num, &primitives](const geometry::Ray3f &ray,
                                                           geometry::RayIntersectionf &inter) {
            primitives[i + 1 + test_num].rayIntersect(ray, inter);
        };
        bvh.insert(prim);
        expectRayHit(bvh);
    }
}
