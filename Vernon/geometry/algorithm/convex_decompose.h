#ifndef VERNON_GEOMETRY_CONVEX_DECOMPOSE_H
#define VERNON_GEOMETRY_CONVEX_DECOMPOSE_H

#include "geometry/common/convex_hull.hpp"
#include "geometry/surface_mesh/surface_mesh.h"
#include "utils/option.hpp"
#include "utils/result.hpp"

#include <string>
#include <vector>

namespace vernon::geometry {

/// How `convexDecompose` splits a mesh. See specs/geometry/design.md, "Convex decomposition".
struct ConvexDecomposition {
    /// A piece is kept whole once the volume it covers fills all but this fraction of its hull.
    f64 max_volume_error{0.1};
    /// At least 1.
    u32 max_pieces{16};
    /// The voxels filling the mesh's bound, from 10000 to 10000000: more find thinner parts and take longer.
    u32 voxels{100000};
    /// The most points a piece keeps, from 8 to 2048.
    u32 max_piece_points{64};
    /// A mesh whose hull bounds no volume is spread to this thickness along its principal axes thinner than it; 0
    /// leaves such a mesh an error.
    f64 min_thickness{0.0};
};

struct ConvexPieces {
    std::vector<ConvexHullf> hulls;
    /// The thickness a flat or thin mesh's hull was spread to, if it was.
    Option<f64> thickened;
};

/// \brief Convex pieces covering what `mesh` encloses: its hull alone when that is within `max_volume_error` of the
/// mesh's volume, else V-HACD 4's pieces. A mesh that is not closed encloses no volume to compare, so it is its hull.
/// An error when the mesh has fewer than 4 points, its hull bounds no volume and cannot be thickened, or V-HACD
/// leaves no piece.
Result<ConvexPieces, std::string> convexDecompose(const SurfaceMesh &mesh, const ConvexDecomposition &options = {});

} // namespace vernon::geometry

#endif
