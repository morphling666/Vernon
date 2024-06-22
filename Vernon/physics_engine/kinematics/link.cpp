#include "link.h"
#include "geometry/common/convex_hull.h"
#include "physics_engine/rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Link::Link(const std::string &name) : Geometry::Object(name) {
    physics_material = std::make_shared<RigidBody>();
    // link may have multiple mesh
    _collider = std::make_shared<Geometry::ColliderGroup3f>();
}

float &Link::mass() { return std::dynamic_pointer_cast<RigidBody>(physics_material)->mass(); }

const float &Link::mass() const { return std::dynamic_pointer_cast<RigidBody>(physics_material)->mass(); }

Eigen::Matrix3f &Link::inertia() { return std::dynamic_pointer_cast<RigidBody>(physics_material)->inertia(); }

const Eigen::Matrix3f &Link::inertia() const {
    return std::dynamic_pointer_cast<RigidBody>(physics_material)->inertia();
}

RigidBody &Link::rigidBody() { return *std::dynamic_pointer_cast<RigidBody>(physics_material); }

const RigidBody &Link::rigidBody() const { return *std::dynamic_pointer_cast<RigidBody>(physics_material); }

void Link::addCollider(const std::shared_ptr<Geometry::PolygonMesh> &cld) {
    std::dynamic_pointer_cast<Geometry::ColliderGroup3f>(_collider)->appendCollider(
        std::make_shared<Geometry::ConvexHull>(cld));
}

std::vector<std::shared_ptr<Geometry::PolygonMesh>> Link::getGeometry() {
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> geo;
    for (auto &child : _primitives) {
        geo.emplace_back(std::dynamic_pointer_cast<Geometry::PolygonMesh>(child));
    }
    return geo;
}

std::vector<std::shared_ptr<Geometry::PolygonMesh>> Link::getCollider() {
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> clds;
    for (auto &child : std::dynamic_pointer_cast<Geometry::ColliderGroup3f>(_collider)->colliders()) {
        clds.emplace_back(std::dynamic_pointer_cast<Geometry::ConvexHull>(child)->convexHull());
    }
    return clds;
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon