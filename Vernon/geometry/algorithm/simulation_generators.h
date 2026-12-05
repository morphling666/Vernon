#ifndef VERNON_GEOMETRY_ALGORITHM_SIMULATION_GENERATORS_H
#define VERNON_GEOMETRY_ALGORITHM_SIMULATION_GENERATORS_H

#include "geometry/common/polyline.hpp"
#include "geometry/surface_mesh/surface_mesh.h"
#include "geometry/volume_mesh/tet_mesh.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <array>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief A rectangular sheet of `cells` quads spanning `size` along the world axes `axes` from `origin`, optionally
/// cut into `strips` side by side along its first axis with `gap` between them.
struct SheetGrid {
    Eigen::Vector2d size{Eigen::Vector2d::Ones()};
    std::array<u32, 2> cells{1, 1};
    Eigen::Vector3d origin{Eigen::Vector3d::Zero()};
    std::array<u32, 2> axes{0, 1};
    u32 strips{1};
    f64 gap{};
};

/// \brief Triangles over points with a uv per point.
struct UvSurface {
    std::vector<Eigen::Vector3d> positions;
    std::vector<Eigen::Vector2d> uvs;
    std::vector<std::array<u32, 3>> triangles;

    /// \brief a uv per point, triangles naming points, finite values
    Result<Unit, std::string> validate() const;
};

/// \brief The grid's strips one after another, wound counterclockwise seen from the cross of the grid's axes. A
/// strip's point (i, j) is `j * (cells[0] / strips + 1) + i` past the strips before it; its quads are split along
/// alternating diagonals, every quad's first triangle before any second one; its uvs span [0, 1] over its own extent,
/// projected across its flattest axis.
Result<UvSurface, std::string> gridSheet(const SheetGrid &grid);

/// \brief `sheet` and after it a back sheet of the same points and uvs wound the other way, so a sheet drawn without
/// culling shades each side with its own normals.
UvSurface twoSided(const UvSurface &sheet);

/// \brief The tet mesh's unshared faces, gathered corner by corner and tet by tet, each face's corners split by the
/// axis its normal leans to most (so a box's sides shade flat) and given uvs projected along that axis. Points are
/// (mesh point, side) pairs in ascending order, side `2 * axis + (normal along axis > 0)`.
UvSurface boundarySurface(const TetMesh &mesh);

/// \brief Per polyline point a ring of `tube_sides` points at `radius` about its tangent (from the point before it to
/// the one after it), rings joined along each strand, wound outward. Each ring's frame is its strand's first carried
/// by the least rotation between consecutive tangents; u runs around a ring, v along the strand.
Result<UvSurface, std::string> tubeSurface(const Polyline &line, f64 radius);
inline constexpr u32 tube_sides = 8;

/// \brief The surface as a mesh of a point per position and a face per triangle, in order, with each corner's uv0 its
/// point's uv.
Result<SurfaceMesh, std::string> surfaceMesh(const UvSurface &surface);
/// \brief `mesh`'s points and its faces' `faceTriangles` in face order, each point taking the uv0 of the first corner
/// at it, or (0, 0) where no corner is or the mesh has no uv0.
UvSurface pointSurface(const SurfaceMesh &mesh);

/// \brief A box of `cells` cubes from `origin`, each split into six tets around its main diagonal (Kuhn), so
/// neighbors' faces match. Point (i, j, k) is `(k * (ny + 1) + j) * (nx + 1) + i`; the tets are listed path by path,
/// each path over the cubes in point order, with corners 2 and 3 swapped where the path winds negatively.
Result<TetMesh, std::string> boxTets(const Eigen::Vector3d &size, const std::array<u32, 3> &cells,
                                     const Eigen::Vector3d &origin);

/// \brief One strand of `segments` equal segments from `from` to `to`.
Result<Polyline, std::string> linePolyline(const Eigen::Vector3d &from, const Eigen::Vector3d &to, u32 segments);

/// \brief `points` projected onto the plane across `normal_axis`, each axis scaled to the points' extent along it.
std::vector<Eigen::Vector2d> planarUvs(const std::vector<Eigen::Vector3d> &points, u32 normal_axis);
/// \brief the axis along which `points` spread least, the lowest of equal ones
u32 flattestAxis(const std::vector<Eigen::Vector3d> &points);

/// \brief `count + 1` points spaced evenly from 0 to `length`, the last exactly `length`.
std::vector<f64> evenSpacing(f64 length, u32 count);

/// \brief `tets` with corners 2 and 3 swapped where the signed volume is negative.
void orientTets(const std::vector<Eigen::Vector3d> &positions, std::vector<std::array<u32, 4>> &tets);

} // namespace vernon::geometry

#endif
