#include "convex_decompose.h"
#include "geometry/common.h"
#include "quick_hull.h"
#include "utils/format.hpp"
#include <cstdint>
#include <unordered_map>
#include <vector>
#define ENABLE_VHACD_IMPLEMENTATION 1
#define VHACD_DISABLE_THREADING 1
#include "VHACD.h"

namespace vernon::geometry {

ConvexDecomposition::ConvexDecomposition(const Parameters &params) : params_(params) {}

void ConvexDecomposition::decompose(const SurfaceMesh &mesh) {
    //------------------------------------------------------------
    // 1. Prepare a simple triangle mesh (your mesh goes here)
    //------------------------------------------------------------
    /// TODO: expose data buffer in mesh
    size_t vertex_num = mesh.vertexIndice().size();
    size_t face_num = mesh.faceIndice().size();
    // std::vector<float> points;
    // points.reserve(vertex_num * 3);
    // std::vector<uint32_t> triangles;
    // triangles.reserve(face_num * 3);
    // std::unordered_map<VertexId, size_t> offset_map;
    // size_t i = 0;
    // for (const auto &vid : mesh.vertexIndice()) {
    //     Eigen::Vector3f pos = mesh.vertex(vid);
    //     points.emplace_back(pos.x());
    //     points.emplace_back(pos.y());
    //     points.emplace_back(pos.z());
    //     offset_map[vid] = i++;
    // }

    // for (const auto &fid : mesh.faceIndice()) {
    //     const IndexFace &face = mesh.indexFace(fid);
    //     for (const auto &tri : face.triangles) {
    //         triangles.emplace_back(offset_map[tri.a]);
    //         triangles.emplace_back(offset_map[tri.b]);
    //         triangles.emplace_back(offset_map[tri.c]);
    //     }
    // }
    std::vector<float> points = {
        // x, y, z
        0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f,
    };

    std::vector<uint32_t> triangles = {0, 1, 2};
    //------------------------------------------------------------
    // 2. Set parameters (use defaults first)
    //------------------------------------------------------------
    VHACD::IVHACD::Parameters vhacd_params;

    // OPTIONAL tuning examples:
    vhacd_params.m_resolution = params_.resolution;           // voxel resolution
    vhacd_params.m_maxConvexHulls = params_.max_convex_hulls; // max hull count
    vhacd_params.m_minimumVolumePercentErrorAllowed = params_.minimum_volume_percent_error_tol;
    vhacd_params.m_maxRecursionDepth = params_.max_recursive_depth;
    vhacd_params.m_shrinkWrap = params_.shrink_wrap;
    vhacd_params.m_fillMode = static_cast<VHACD::FillMode>(params_.fill_mode);
    vhacd_params.m_maxNumVerticesPerCH = params_.max_vertices_per_ch;
    vhacd_params.m_findBestPlane = params_.find_best_plane;
    vhacd_params.m_minEdgeLength = params_.min_edge_length;

    //------------------------------------------------------------
    // 3. Create V-HACD instance
    //------------------------------------------------------------
    VHACD::IVHACD *iface = VHACD::CreateVHACD();
    //------------------------------------------------------------
    // 4. Compute decomposition
    //------------------------------------------------------------
    bool ok = iface->Compute(points.data(), (uint32_t)points.size() / 3, triangles.data(),
                             (uint32_t)triangles.size() / 3, vhacd_params);

    if (!ok) {
        VERNON_PANIC("VHACD decomposition failed!");
        iface->Release();
        return;
    }

    //------------------------------------------------------------
    // 5. Retrieve decomposition results
    //------------------------------------------------------------
    const uint32_t hull_count = iface->GetNConvexHulls();
    std::cout << "Generated " << hull_count << " convex hulls.\n";
    if (hull_count == 0) {
        /// TODO: Fallback to generate convexhull
    }

    VHACD::IVHACD::ConvexHull hull;

    for (uint32_t i = 0; i < hull_count; i++) {
        iface->GetConvexHull(i, hull);

        std::cout << "Hull " << i << " | vertices=" << hull.m_points.size()
                  << " | triangles=" << hull.m_triangles.size() << "\n";

        // hull.m_points  -> float array [x,y,z, ...]
        // hull.m_triangles -> uint32_t array [i0,i1,i2, ...]

        // Example: convert to your engine mesh format here
    }

    //------------------------------------------------------------
    // 6. Always release
    //------------------------------------------------------------
    iface->Release();
}

} // namespace vernon::geometry