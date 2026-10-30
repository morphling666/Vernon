#ifndef VERNON_SCENE_TERRAIN_SURFACE_H
#define VERNON_SCENE_TERRAIN_SURFACE_H

#include "procedual_generator/landscape.h"

#include <string>
#include <tuple>

namespace vernon {

/// A plane tangent to a terrain surface: its up, east and north, and the surface point it touches at.
struct SurfacePlane {
    Eigen::Vector3d up = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d east = Eigen::Vector3d::UnitX();
    Eigen::Vector3d north = Eigen::Vector3d::UnitY();
    Eigen::Vector3d at = Eigen::Vector3d::Zero();
};

/// The shape a terrain's tiles lie on, in its own coordinates: a sphere's in planet (ECEF) meters, a landscape's on the
/// xy plane centered on its origin, +z up. What tiles carry is placed through it, so it stands on either.
///
/// A foot is a point of the surface's datum, height 0, as the surface keys it: on a sphere the unit direction from its
/// center, on a plane the point itself. Heights are along the up at a foot.
class TerrainSurface {
public:
    virtual ~TerrainSurface() = default;

    /// The foot of face point (a, b), both in [-1, 1], of chart `chart` (a cube face, or a landscape's only chart 0).
    virtual Eigen::Vector3d chartFoot(u32 chart, const Eigen::Vector2d &face) const = 0;
    /// The foot under surface point `point`.
    virtual Eigen::Vector3d footOf(const Eigen::Vector3d &point) const = 0;
    /// The unit up at `foot`.
    virtual Eigen::Vector3d up(const Eigen::Vector3d &foot) const = 0;
    /// East, north and up at `foot`, as columns.
    virtual Eigen::Matrix3d axes(const Eigen::Vector3d &foot) const = 0;
    /// The surface point `height` above `foot`.
    virtual Eigen::Vector3d lift(const Eigen::Vector3d &foot, f64 height) const = 0;
    /// The chart `foot` lies on and its fractional tile coordinates there at `lod`, in tiles from the chart's corner.
    virtual std::tuple<u32, f64, f64> tileAt(const Eigen::Vector3d &foot, u32 lod) const = 0;
    /// The plane touching the surface under surface point `point`.
    virtual SurfacePlane tangentPlane(const Eigen::Vector3d &point) const = 0;
    /// The plane a road site anchored at `anchor` (`RoadShape::anchor`) is laid on; why the anchor is none of this
    /// surface's otherwise.
    virtual Result<SurfacePlane, std::string> anchorPlane(const Eigen::Vector3d &anchor) const = 0;
    /// The foot of point `p` of `plane`, in meters east and north of where it touches, as the server projected it.
    virtual Eigen::Vector3d planeFoot(const SurfacePlane &plane, const Eigen::Vector2d &p) const = 0;
};

/// A planet's sphere. Points of a site plane project onto it along their rays from its center, so planes anchored
/// apart meet exactly. A road anchor is the unit direction to the anchor.
class SphereSurface final : public TerrainSurface {
public:
    /// The planet must outlive the surface.
    explicit SphereSurface(const Planet &planet) : planet_(&planet) {}

    Eigen::Vector3d chartFoot(u32 chart, const Eigen::Vector2d &face) const override;
    Eigen::Vector3d footOf(const Eigen::Vector3d &point) const override { return point.normalized(); }
    Eigen::Vector3d up(const Eigen::Vector3d &foot) const override { return foot; }
    Eigen::Matrix3d axes(const Eigen::Vector3d &foot) const override;
    Eigen::Vector3d lift(const Eigen::Vector3d &foot, f64 height) const override;
    std::tuple<u32, f64, f64> tileAt(const Eigen::Vector3d &foot, u32 lod) const override;
    SurfacePlane tangentPlane(const Eigen::Vector3d &point) const override;
    Result<SurfacePlane, std::string> anchorPlane(const Eigen::Vector3d &anchor) const override;
    Eigen::Vector3d planeFoot(const SurfacePlane &plane, const Eigen::Vector2d &p) const override;

private:
    const Planet *planet_;
};

/// A landscape's square plane, `length` meters across and centered on its origin. Its east and north are x and y
/// everywhere. A road anchor is the anchor's point on it, z 0.
class PlaneSurface final : public TerrainSurface {
public:
    explicit PlaneSurface(f64 length) : length_(length) {}

    Eigen::Vector3d chartFoot(u32 chart, const Eigen::Vector2d &face) const override;
    Eigen::Vector3d footOf(const Eigen::Vector3d &point) const override { return {point.x(), point.y(), 0.0}; }
    Eigen::Vector3d up(const Eigen::Vector3d & /*foot*/) const override { return Eigen::Vector3d::UnitZ(); }
    Eigen::Matrix3d axes(const Eigen::Vector3d & /*foot*/) const override { return Eigen::Matrix3d::Identity(); }
    Eigen::Vector3d lift(const Eigen::Vector3d &foot, f64 height) const override;
    std::tuple<u32, f64, f64> tileAt(const Eigen::Vector3d &foot, u32 lod) const override;
    SurfacePlane tangentPlane(const Eigen::Vector3d &point) const override;
    Result<SurfacePlane, std::string> anchorPlane(const Eigen::Vector3d &anchor) const override;
    Eigen::Vector3d planeFoot(const SurfacePlane &plane, const Eigen::Vector2d &p) const override;

private:
    f64 length_;
};

} // namespace vernon

#endif
