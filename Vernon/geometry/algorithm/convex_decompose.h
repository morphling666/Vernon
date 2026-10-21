#ifndef VERNON_GEOMETRY_CONVEX_Decomposition_H
#define VERNON_GEOMETRY_CONVEX_Decomposition_H

#include "geometry/surface_mesh/surface_mesh.h"
#include <cstdint>

namespace vernon::geometry {

class ConvexDecomposition {
public:
    enum FillMode : uint8_t { FloodFill, RaycastFill, SurfaceOnly };
    struct Parameters {
        // resolution must be GE 10000, LE 10000000
        uint32_t resolution{400000};
        // max_convex_hulls must GE 1 and LE 100000
        uint32_t max_convex_hulls{64};
        // max_recursive_depth must GE 2 and LE 64
        uint32_t max_recursive_depth{10};
        // max_vertices_per_ch must be GE 8, LE 2048
        uint32_t max_vertices_per_ch{64};
        // min_edge_length must GE 1 and LE 32
        uint32_t min_edge_length{2};

        // minimum_volume_percent_error_tol must GE 0.001 and LE 10
        double minimum_volume_percent_error_tol{1};
        // fill mode must be FloodFill, RaycastFill and SurfaceOnly
        FillMode fill_mode{FloodFill};
        // shrink_wrap enable or not
        bool shrink_wrap{true};
        bool find_best_plane{false};
    };
    ConvexDecomposition(const Parameters &params);
    /// The convex pieces V-HACD splits the volume `mesh` encloses into, each a closed hull.
    Result<std::vector<SurfaceMesh>, std::string> decompose(const SurfaceMesh &mesh) const;

private:
    Parameters params_;
};

} // namespace vernon::geometry
#endif
