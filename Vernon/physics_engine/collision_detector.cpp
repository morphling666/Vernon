#include "collision_detector.h"
#include "articulation.h"
#include "geometry/common/bound_tree.hpp"
#include "physics_traits.h"
#include "scene/transform_hierarchy.h"

namespace vernon {
namespace physics {
namespace {

struct Proxy {
    world::Entity collider;
    Option<world::Entity> body;
    const ColliderShape *shape;
    ColliderPose world_from_collider;
};

/// The shape's world bound; none for a plane, which has none.
Option<geometry::AxisAlignedBound3d> worldBound(const ColliderShape &shape, const ColliderPose &world_from_collider) {
    return std::visit(
        [&](const auto &placed) -> Option<geometry::AxisAlignedBound3d> {
            if constexpr (std::is_same_v<std::decay_t<decltype(placed)>, geometry::PlaneSurface3f>) {
                return none;
            } else {
                const geometry::AxisAlignedBound3d local = placed.aabb().template cast<f64>();
                return geometry::AxisAlignedBound3d::fromCenter(world_from_collider.mapPoint(local.center()),
                                                                world_from_collider.linear().cwiseAbs() *
                                                                    local.halfExtent());
            }
        },
        shape);
}

} // namespace

std::vector<geometry::ContactManifoldd> contacts(const ColliderShape &a, const ColliderPose &world_from_a,
                                                 const ColliderShape &b, const ColliderPose &world_from_b, f64 margin) {
    return std::visit(
        [&](const auto &left, const auto &right) -> std::vector<geometry::ContactManifoldd> {
            if constexpr (geometry::is_collidable<std::decay_t<decltype(left)>, std::decay_t<decltype(right)>>) {
                return geometry::contacts(left, world_from_a, right, world_from_b, margin);
            } else {
                return {};
            }
        },
        a, b);
}

bool movable(const ColliderShape &shape) {
    return std::visit([](const auto &held) { return geometry::is_convex_shape<std::decay_t<decltype(held)>>; }, shape);
}

Option<world::Entity> colliderBody(BodyLookup world, world::Entity collider) {
    world::Entity entity = collider;
    // Not `Body::cast`: the walk runs per collider per step, and a rejection builds a message.
    while (!world.admits<Body>(entity)) {
        const auto local = world.get<ParentFromLocal>(entity);
        if (!local || !world.alive(local->get().parent)) {
            return none;
        }
        entity = local->get().parent;
    }
    return entity;
}

Result<std::vector<ColliderContact>, std::string> detectContacts(ContactScan world, f64 margin) {
    if (!(margin >= 0.0)) {
        return Err(std::string("a contact margin must not be negative"));
    }
    std::vector<Proxy> proxies;
    Option<std::string> error;
    world.each<PlacedCollider>([&](const PlacedCollider &placed) {
        if (error) {
            return;
        }
        auto pose = placed.worldFromCollider();
        if (!pose) {
            error = std::move(pose).unwrap_err();
            return;
        }
        const Option<world::Entity> body = colliderBody(world, placed.entity());
        if (body && !movable(placed.collider().shape)) {
            error = "collider " + world::describe(placed.entity()) + " moves with body " + world::describe(*body) +
                    ", but a plane, triangle mesh or heightmap must be static";
            return;
        }
        proxies.push_back({placed.entity(), body, &placed.collider().shape, pose.unwrap()});
    });
    if (error) {
        return Err(std::move(*error));
    }

    std::vector<usize> bounded;
    std::vector<geometry::AxisAlignedBound3d> bounds;
    std::vector<usize> planes;
    for (usize i = 0; i < proxies.size(); ++i) {
        if (auto bound = worldBound(*proxies[i].shape, proxies[i].world_from_collider)) {
            bounded.push_back(i);
            // Each bound grows by half the margin, so that two overlap when their shapes are within it.
            bounds.push_back(geometry::AxisAlignedBound3d::fromCenter(
                bound->center(), bound->halfExtent() + Eigen::Vector3d::Constant(0.5 * margin)));
        } else {
            planes.push_back(i);
        }
    }
    std::vector<ColliderContact> found;
    const auto test = [&](const Proxy &a, const Proxy &b) {
        // An empty entity stands for no body, so two static colliders also match.
        if (a.body.value_or(world::Entity{}) == b.body.value_or(world::Entity{})) {
            return;
        }
        for (geometry::ContactManifoldd &manifold :
             contacts(*a.shape, a.world_from_collider, *b.shape, b.world_from_collider, margin)) {
            found.push_back({a.collider, b.collider, a.body, b.body, std::move(manifold)});
        }
    };
    // A fresh tree each call: bodies have moved since the last one.
    const geometry::BoundTree3d tree(bounds);
    for (u32 item = 0; item < bounded.size(); ++item) {
        tree.query(bounds[item], [&](u32 other) {
            if (other > item) {
                test(proxies[bounded[item]], proxies[bounded[other]]);
            }
        });
    }
    for (const usize plane : planes) {
        for (const usize other : bounded) {
            test(proxies[plane], proxies[other]);
        }
    }
    return Ok(std::move(found));
}

} // namespace physics
} // namespace vernon
