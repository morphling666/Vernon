#ifndef VERNON_GEOMETRY_SHAPES_H
#define VERNON_GEOMETRY_SHAPES_H

#include "geometry/surface_mesh/surface_mesh.h"

namespace vernon::geometry {

/// \brief A surface of revolution about +y. `profile` holds (radius, height) points, bottom to top along the outside
/// for outward faces; a point of radius 0 is a pole on the axis. Each other point becomes a ring of `segments` points
/// at (r cos a, h, -r sin a). Corner uv0: u is a / 2 pi, v the arc length fraction along the profile; the corners of
/// the seam take u = 1 where their face spans it. `closed` joins the last profile point back to the first.
SurfaceMesh latheMesh(const std::vector<Eigen::Vector2f> &profile, u32 segments, bool closed = false);

/// \brief centered on the origin; each face maps the whole uv square
SurfaceMesh boxMesh(const Eigen::Vector3f &size = Eigen::Vector3f::Ones());
/// \brief in the xz plane facing +y and centered on the origin, `width` along x and `depth` along z; uv0 runs with x
/// and z across the plane
SurfaceMesh planeMesh(f32 width = 1.0F, f32 depth = 1.0F, u32 width_cells = 1, u32 depth_cells = 1);
SurfaceMesh sphereMesh(f32 radius = 0.5F, u32 segments = 24, u32 rings = 12);
/// \brief along y, centered on the origin
SurfaceMesh cylinderMesh(f32 length = 1.0F, f32 radius = 0.2F, u32 segments = 8);
/// \brief base at y = 0, apex at y = `height`
SurfaceMesh coneMesh(f32 radius = 2.0F, f32 height = 1.0F, u32 segments = 8);
/// \brief along y, centered on the origin; `length` is the cylinder between the two hemispheres
SurfaceMesh capsuleMesh(f32 length = 1.0F, f32 radius = 0.2F, u32 segments = 16, u32 hemisphere_rings = 4);
/// \brief around y; the tube spans `inner_radius` to `outer_radius` from the axis
SurfaceMesh torusMesh(f32 inner_radius = 0.4F, f32 outer_radius = 0.5F, u32 segments = 24, u32 tube_segments = 12);
/// \brief from the origin along +y: a shaft, then a cone head
SurfaceMesh arrowMesh(f32 shaft_length = 0.6F, f32 shaft_radius = 0.01F, f32 head_length = 0.2F,
                      f32 head_radius = 0.04F, u32 segments = 8);
/// \brief along y and centered on the origin: a shaft with a cone head at each end
SurfaceMesh doubleArrowMesh(f32 shaft_length = 0.6F, f32 shaft_radius = 0.01F, f32 head_length = 0.2F,
                            f32 head_radius = 0.04F, u32 segments = 8);

} // namespace vernon::geometry

#endif
