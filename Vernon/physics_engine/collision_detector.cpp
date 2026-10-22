#include "collision_detector.h"
#include "articulation.h"
#include "geometry/common/spatial_hashing.h"
#include "scene/transform_hierarchy.h"

namespace vernon {
namespace physics {
namespace {

/// A placed collider as the spatial hash sees it.
struct Proxy {
    world::Entity collider;
    Option<world::Entity> body;
    PlacedShape shape;

    geometry::SphereBound<f32, 3> getSphereBound() const {
        return std::visit(
            [](const auto &placed) { return *placed.bound().template get<geometry::SphereBound<f32, 3>>(); }, shape);
    }
};

bool isBody(const world::World &world, world::Entity entity) {
    return world.has<RigidMotion>(entity) || world.has<PointMotion>(entity) || world.has<Articulation>(entity);
}

} // namespace

PlacedShape placeShape(const Collider &collider, const ColliderPose &world_from_collider) {
    const auto place = [&](const Eigen::Vector3f &point) -> Eigen::Vector3f {
        return world_from_collider.mapPoint(point.cast<f64>()).cast<f32>();
    };
    return std::visit(
        [&](const auto &shape) -> PlacedShape {
            using Shape = std::decay_t<decltype(shape)>;
            if constexpr (std::is_same_v<Shape, geometry::Sphere3f>) {
                return geometry::SphereCollider3f(shape.radius(), place(shape.center()));
            } else if constexpr (std::is_same_v<Shape, geometry::Box3f>) {
                return geometry::BoxCollider3f(shape.size(), place(shape.center()),
                                               (world_from_collider.linear() * shape.orient().cast<f64>()).cast<f32>());
            } else {
                return geometry::CapsuleCollider3f(place(shape.startPoint()), place(shape.endPoint()), shape.radius());
            }
        },
        collider.shape);
}

geometry::CollisionResult3f collide(const PlacedShape &a, const PlacedShape &b) {
    return std::visit([](const auto &left, const auto &right) { return left.collisionDetection(right); }, a, b);
}

Option<world::Entity> colliderBody(const world::World &world, world::Entity collider) {
    world::Entity entity = collider;
    while (!isBody(world, entity)) {
        const auto local = world.get<ParentFromLocal>(entity);
        if (!local || !world.alive(local->get().parent)) {
            return none;
        }
        entity = local->get().parent;
    }
    return entity;
}

Result<std::vector<ColliderContact>, std::string> detectContacts(world::World &world) {
    std::vector<Proxy> proxies;
    Option<std::string> error;
    world.each<Collider, WorldFromLocal>(
        [&](world::Entity entity, const Collider &collider, const WorldFromLocal &world_from_local) {
            const auto pose = transformAs<ColliderPose>(world_from_local.transform);
            if (!pose) {
                if (!error) {
                    error = "collider " + world::describe(entity) + " is not placed by a rigid transform";
                }
                return;
            }
            proxies.push_back({entity, colliderBody(world, entity), placeShape(collider, pose->get())});
        });
    if (error) {
        return Err(std::move(*error));
    }

    // A fresh hash each call: bodies have moved since the last one.
    SpatialHashing3f<Proxy> hashing;
    hashing.buildSptialHashing(proxies.begin(), proxies.end(), [](Proxy &proxy) { return &proxy; });
    std::vector<ColliderContact> contacts;
    for (const auto &[a, b] : hashing.broadPhaseCollisionDetection()) {
        // An empty entity stands for no body, so two static colliders also match.
        if (a->body.value_or(world::Entity{}) == b->body.value_or(world::Entity{})) {
            continue;
        }
        geometry::CollisionResult3f result = collide(a->shape, b->shape);
        if (result.collision()) {
            contacts.push_back({a->collider, b->collider, a->body, b->body, std::move(result)});
        }
    }
    return Ok(std::move(contacts));
}

} // namespace physics
} // namespace vernon
