#ifndef VERNON_GEOMETRY_POLYGON_TRIANGULATION_H
#define VERNON_GEOMETRY_POLYGON_TRIANGULATION_H

#include "utils/option.hpp"
#include "utils/types.h"

#include <Eigen/Core>
#include <array>
#include <vector>

namespace vernon::geometry {

/// \brief n - 2 triangles of indices into `polygon`, a closed loop of n >= 3 points, each in the loop's orientation
/// and together using every loop edge once. A polygon that projects onto its Newell plane as a simple polygon gets
/// that projection's constrained Delaunay triangulation; any other one gets `minimumDihedralTriangulation`.
std::vector<std::array<u32, 3>> triangulatePolygon(const std::vector<Eigen::Vector3f> &polygon);

using QuadTriangles = std::array<std::array<u32, 3>, 2>;

/// \brief `triangulatePolygon(quad)` without allocating when the quad projects onto its Newell plane as a strictly
/// convex quad; none for any other quad
Option<QuadTriangles> triangulateConvexQuad(const std::array<Eigen::Vector3f, 4> &quad);

/// \brief the triangulation of the loop without interior vertices whose largest dihedral angle between adjacent
/// triangles is smallest, ties broken by least total area (Liepa 2003); O(n^3) time
std::vector<std::array<u32, 3>> minimumDihedralTriangulation(const std::vector<Eigen::Vector3f> &polygon);

/// \brief whether `triangles` triangulate a loop of n vertices: n - 2 triangles in the loop's orientation, every loop
/// edge used once and every other edge by two triangles in opposite directions
bool isPolygonTriangulation(usize n, const std::vector<std::array<u32, 3>> &triangles);

} // namespace vernon::geometry

#endif
