#ifndef LINK_H
#define LINK_H

#include "geometry/mesh/polygon_mesh.h"
#include "scene/object.h"

namespace Vernon {
namespace PhysicsEngine {
namespace Kinematics {

class Link : public Geometry::Object {
public:
    Link(const std::string &name);
    Link(const Link &link);
    Link &operator=(const Link &link);
    float &mass();
    const float &mass() const;
    Eigen::Matrix3f &inertia();
    const Eigen::Matrix3f &inertia() const;
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> getGeometry();
    std::vector<std::shared_ptr<Geometry::PolygonMesh>> getCollider();
    RigidBody &rigidBody();
    const RigidBody &rigidBody() const;
    void addGeometry(const std::shared_ptr<Geometry::PolygonMesh> &mesh);
    void addCollider(const std::shared_ptr<Geometry::PolygonMesh> &cld);
    int link_id;
};

} // namespace Kinematics
} // namespace PhysicsEngine
} // namespace Vernon

#endif