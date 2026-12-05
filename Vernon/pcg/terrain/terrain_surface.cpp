#include "pcg/terrain/terrain_surface.h"

#include <cmath>

namespace vernon {
namespace {

/// The east of a plane whose up is `up`: the unit z axis cross up, or x where up is along z. roads.py's `_SpherePlane`
/// matches it.
Eigen::Vector3d eastOf(const Eigen::Vector3d &up) {
    Eigen::Vector3d east = Eigen::Vector3d::UnitZ().cross(up);
    if (east.norm() < 1e-12) {
        east = Eigen::Vector3d::UnitX();
    }
    return east.normalized();
}

SurfacePlane planeAlong(const Eigen::Vector3d &up, const Eigen::Vector3d &at) {
    const Eigen::Vector3d east = eastOf(up);
    return SurfacePlane{up, east, up.cross(east), at};
}

} // namespace

Eigen::Vector3d SphereSurface::chartFoot(u32 chart, const Eigen::Vector2d &face) const {
    return planet_->cubeFaceToXYZ<f64>(chart, face.x(), face.y()).normalized();
}

Eigen::Matrix3d SphereSurface::axes(const Eigen::Vector3d &foot) const {
    return GlobalPosition::getENUBasisFromDirection(foot);
}

Eigen::Vector3d SphereSurface::lift(const Eigen::Vector3d &foot, f64 height) const {
    return foot * (planet_->radius() + height);
}

std::tuple<u32, f64, f64> SphereSurface::tileAt(const Eigen::Vector3d &foot, u32 lod) const {
    return Planet::mapToTileFractional(foot, lod);
}

SurfacePlane SphereSurface::tangentPlane(const Eigen::Vector3d &point) const {
    return planeAlong(point.norm() > 1e-6 ? point.normalized() : Eigen::Vector3d::UnitZ(), point);
}

Result<SurfacePlane, std::string> SphereSurface::anchorPlane(const Eigen::Vector3d &anchor) const {
    if (!anchor.allFinite() || std::abs(anchor.norm() - 1.0) > 1e-6) {
        return Err(std::string("the road's anchor is not a unit direction"));
    }
    const Eigen::Vector3d up = anchor.normalized();
    return Ok(planeAlong(up, up * planet_->radius()));
}

Eigen::Vector3d SphereSurface::planeFoot(const SurfacePlane &plane, const Eigen::Vector2d &p) const {
    return (plane.up + ((plane.east * p.x()) + (plane.north * p.y())) / planet_->radius()).normalized();
}

Eigen::Vector3d PlaneSurface::chartFoot(u32 /*chart*/, const Eigen::Vector2d &face) const {
    return {face.x() * (length_ / 2.0), face.y() * (length_ / 2.0), 0.0};
}

Eigen::Vector3d PlaneSurface::lift(const Eigen::Vector3d &foot, f64 height) const {
    return {foot.x(), foot.y(), height};
}

std::tuple<u32, f64, f64> PlaneSurface::tileAt(const Eigen::Vector3d &foot, u32 lod) const {
    const auto tiles = static_cast<f64>(1ULL << lod);
    return {0U, ((foot.x() / length_) + 0.5) * tiles, ((foot.y() / length_) + 0.5) * tiles};
}

SurfacePlane PlaneSurface::tangentPlane(const Eigen::Vector3d &point) const {
    return SurfacePlane{Eigen::Vector3d::UnitZ(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), footOf(point)};
}

Result<SurfacePlane, std::string> PlaneSurface::anchorPlane(const Eigen::Vector3d &anchor) const {
    if (!anchor.allFinite() || anchor.z() != 0.0 || std::abs(anchor.x()) > length_ / 2.0 ||
        std::abs(anchor.y()) > length_ / 2.0) {
        return Err(std::string("the road's anchor is not a point of the landscape"));
    }
    return Ok(tangentPlane(anchor));
}

Eigen::Vector3d PlaneSurface::planeFoot(const SurfacePlane &plane, const Eigen::Vector2d &p) const {
    return plane.at + (plane.east * p.x()) + (plane.north * p.y());
}

} // namespace vernon
