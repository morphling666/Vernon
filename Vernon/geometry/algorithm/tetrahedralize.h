#ifndef VERNON_GEOMETRY_ALGORITHM_TETRAHEDRALIZE_H
#define VERNON_GEOMETRY_ALGORITHM_TETRAHEDRALIZE_H

#include "geometry/volume_mesh/tet_mesh.h"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <array>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief The generalized winding number of the triangles at each query (Jacobson et al. 2013): their signed solid
/// angles (Van Oosterom and Strackee 1983) summed over 4 pi, 1 inside a closed outward surface and 0 outside.
std::vector<f64> windingNumbers(const std::vector<Eigen::Vector3d> &queries, const std::vector<Eigen::Vector3d> &points,
                                const std::vector<std::array<u32, 3>> &triangles);

/// \brief Points and tets with no mesh invariants checked yet.
struct TetSoup {
    std::vector<Eigen::Vector3d> positions;
    std::vector<std::array<u32, 4>> tets;
};

/// \brief The body-centered cubic tets over the box from `low` to `high` (Molino et al. 2003): the grid of `cell`
/// spacing over the box padded by one cell, then its cell centers; each two centers adjacent across a grid face make
/// four tets with that face's edges, listed axis by axis, then edge by edge, then cell by cell. Every tet is oriented
/// positive.
TetSoup bccLattice(const Eigen::Vector3d &low, const Eigen::Vector3d &high, f64 cell);

/// \brief The closed, outward triangle surface filled with a BCC lattice of `cell` spacing and carved to the tets
/// whose centroid or a corner lies inside it (winding number above one half), plus each tet enclosing an `anchors`
/// point (`TetMesh::enclosing` on the lattice), so a render mesh's points each lie in a kept tet. The kept tets keep
/// their lattice order over only the points they use, renumbered in lattice order.
Result<TetMesh, std::string> tetrahedralize(const std::vector<Eigen::Vector3d> &points,
                                            const std::vector<std::array<u32, 3>> &triangles, f64 cell,
                                            const std::vector<Eigen::Vector3d> &anchors);

} // namespace vernon::geometry

#endif
