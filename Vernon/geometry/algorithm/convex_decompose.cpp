#include "convex_decompose.h"
#include "quick_hull.h"
#include <cstdint>
#include <vector>
#define ENABLE_VHACD_IMPLEMENTATION 1
#define VHACD_DISABLE_THREADING 1
#include "VHACD.h"

namespace vernon::geometry {

ConvexDecomposition::ConvexDecomposition(const Parameters &params) : params_(params) {}

Result<std::vector<SurfaceMesh>, std::string> ConvexDecomposition::decompose(const SurfaceMesh &mesh) const {
    std::vector<f32> points;
    points.reserve(mesh.pointCount() * 3);
    for (const Eigen::Vector3f &position : mesh.positions()) {
        points.insert(points.end(), {position.x(), position.y(), position.z()});
    }
    std::vector<u32> triangles;
    for (const FaceIndex face : mesh.faces()) {
        for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
            for (const CornerIndex corner : triangle) {
                triangles.push_back(mesh.cornerPoint(corner).value);
            }
        }
    }
    if (triangles.empty()) {
        return Err(std::string("convex decomposition needs a mesh with faces"));
    }

    VHACD::IVHACD::Parameters vhacd_params;
    vhacd_params.m_resolution = params_.resolution;
    vhacd_params.m_maxConvexHulls = params_.max_convex_hulls;
    vhacd_params.m_minimumVolumePercentErrorAllowed = params_.minimum_volume_percent_error_tol;
    vhacd_params.m_maxRecursionDepth = params_.max_recursive_depth;
    vhacd_params.m_shrinkWrap = params_.shrink_wrap;
    vhacd_params.m_fillMode = static_cast<VHACD::FillMode>(params_.fill_mode);
    vhacd_params.m_maxNumVerticesPerCH = params_.max_vertices_per_ch;
    vhacd_params.m_findBestPlane = params_.find_best_plane;
    vhacd_params.m_minEdgeLength = params_.min_edge_length;

    VHACD::IVHACD *vhacd = VHACD::CreateVHACD();
    const bool computed = vhacd->Compute(points.data(), static_cast<u32>(points.size() / 3), triangles.data(),
                                         static_cast<u32>(triangles.size() / 3), vhacd_params);
    std::vector<SurfaceMesh> hulls;
    if (computed) {
        VHACD::IVHACD::ConvexHull hull;
        for (u32 index = 0; index < vhacd->GetNConvexHulls(); ++index) {
            vhacd->GetConvexHull(index, hull);
            std::vector<Eigen::Vector3d> hull_points;
            for (const VHACD::Vertex &point : hull.m_points) {
                hull_points.emplace_back(point.mX, point.mY, point.mZ);
            }
            hulls.push_back(QuickHull(hull_points).generate());
        }
    }
    vhacd->Release();
    if (!computed || hulls.empty()) {
        return Err(std::string("V-HACD found no convex decomposition"));
    }
    return Ok(std::move(hulls));
}

} // namespace vernon::geometry
