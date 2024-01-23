#include "link.h"
#include "geometry/common/convex_hull.h"
#include "physics_engine/rigid_body.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

Link::Link(const std::string &name) : Geometry::Object(name) {
    physics_material = std::make_shared<RigidBody>();
    // link may have multiple mesh
    _shape = std::make_shared<Geometry::PrimitiveGroup>();
    _collider = std::make_shared<Geometry::ColliderGroup3f>();
}

Link::Link(const Link &link) { *this = link; }

Link &Link::operator=(const Link &link) {
    _name = link._name;
    _shape = link._shape->clone();
    physics_material = link.physics_material->clone();
    _collider = link._collider->clone();
    _colidable = link._colidable;
    _freeze = link._freeze;
    link_id = link.link_id;
    return *this;
}

float &Link::mass() { return std::dynamic_pointer_cast<RigidBody>(physics_material)->mass(); }

const float &Link::mass() const { return std::dynamic_pointer_cast<RigidBody>(physics_material)->mass(); }

Eigen::Matrix3f &Link::inertia() { return std::dynamic_pointer_cast<RigidBody>(physics_material)->inertia(); }

const Eigen::Matrix3f &Link::inertia() const {
    return std::dynamic_pointer_cast<RigidBody>(physics_material)->inertia();
}

RigidBody &Link::rigidBody() { return *std::dynamic_pointer_cast<RigidBody>(physics_material); }

const RigidBody &Link::rigidBody() const { return *std::dynamic_pointer_cast<RigidBody>(physics_material); }

void Link::addGeometry(const std::shared_ptr<Geometry::PolygonMesh> &mesh) {
    std::dynamic_pointer_cast<Geometry::PrimitiveGroup>(_shape)->packIntoGroup(mesh);
}

void Link::addCollider(const std::shared_ptr<Geometry::PolygonMesh> &cld) {
    std::dynamic_pointer_cast<Geometry::ColliderGroup3f>(_collider)->appendCollider(
        std::make_shared<Geometry::ConvexHull>(cld));
}

std::vector<std::shared_ptr<Geometry::PolygonMesh>> Link::getGeometry() {
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> geo;
    for (auto &child : std::dynamic_pointer_cast<Geometry::PrimitiveGroup>(_shape)->children()) {
        geo.emplace_back(std::dynamic_pointer_cast<Geometry::PolygonMesh>(child.second));
    }
    return std::move(geo);
}

std::vector<std::shared_ptr<Geometry::PolygonMesh>> Link::getCollider() {
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> clds;
    for (auto &child : std::dynamic_pointer_cast<Geometry::ColliderGroup3f>(_collider)->colliders()) {
        clds.emplace_back(std::dynamic_pointer_cast<Geometry::ConvexHull>(child)->convexHull());
    }
    return std::move(clds);
}

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon