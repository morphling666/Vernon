#include "convex_decompose.h"
#include "quick_hull.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <limits>
#include <numeric>
#include <vector>
#define ENABLE_VHACD_IMPLEMENTATION 1
#define VHACD_DISABLE_THREADING 1
#include "VHACD.h"

namespace vernon::geometry {
namespace {

/// The volume a closed mesh encloses, summed over signed tetrahedra; none for a mesh with an open or non-manifold edge.
Option<f64> enclosedVolume(const SurfaceMesh &mesh) {
    std::vector<u32> faces_per_edge(mesh.edgeCount(), 0);
    f64 six_volume = 0.0;
    for (const FaceIndex face : mesh.faces()) {
        for (const CornerIndex corner : mesh.faceCorners(face)) {
            ++faces_per_edge[mesh.cornerEdge(corner).value];
        }
        for (const std::array<CornerIndex, 3> &triangle : mesh.faceTriangles(face)) {
            const auto point = [&](usize i) -> Eigen::Vector3d {
                return mesh.positions()[mesh.cornerPoint(triangle[i]).value].cast<f64>();
            };
            six_volume += point(0).dot(point(1).cross(point(2)));
        }
    }
    if (faces_per_edge.empty() ||
        std::any_of(faces_per_edge.begin(), faces_per_edge.end(), [](u32 count) { return count != 2; })) {
        return none;
    }
    return std::abs(six_volume) / 6.0;
}

struct Hull {
    ConvexHullf hull;
    f64 volume{0.0};
};

Result<Hull, std::string> hullOf(const std::vector<Eigen::Vector3d> &points) {
    SurfaceMesh mesh = QuickHull(points).generate();
    const f64 volume = enclosedVolume(mesh).value_or(0.0);
    ConvexHullf hull(std::move(mesh));
    if (auto valid = hull.validate(); !valid) {
        return Err("its convex hull bounds no volume (" + std::move(valid).unwrap_err() + ")");
    }
    return Ok(Hull{std::move(hull), volume});
}

/// \brief The points spread to `thickness` along each principal axis they span less of; none when they span at least
/// that along every axis.
Option<std::vector<Eigen::Vector3d>> spread(std::vector<Eigen::Vector3d> points, f64 thickness) {
    const Eigen::Vector3d mean =
        std::accumulate(points.begin(), points.end(), Eigen::Vector3d::Zero().eval()) / static_cast<f64>(points.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const Eigen::Vector3d &point : points) {
        covariance += (point - mean) * (point - mean).transpose();
    }
    const Eigen::Matrix3d axes = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(covariance).eigenvectors();
    Eigen::Vector3d low = Eigen::Vector3d::Constant(std::numeric_limits<f64>::infinity());
    Eigen::Vector3d high = -low;
    for (const Eigen::Vector3d &point : points) {
        const Eigen::Vector3d local = axes.transpose() * (point - mean);
        low = low.cwiseMin(local);
        high = high.cwiseMax(local);
    }
    const Eigen::Vector3d extent = high - low;
    bool spread_any = false;
    for (int axis = 0; axis < 3; ++axis) {
        if (extent[axis] >= thickness) {
            continue;
        }
        spread_any = true;
        const Eigen::Vector3d offset = 0.5 * (thickness - extent[axis]) * axes.col(axis);
        const usize count = points.size();
        for (usize i = 0; i < count; ++i) {
            points.push_back(points[i] - offset);
            points[i] += offset;
        }
    }
    if (!spread_any) {
        return none;
    }
    return points;
}

Result<std::vector<ConvexHullf>, std::string> vhacd(const SurfaceMesh &mesh, const ConvexDecomposition &options) {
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
    VHACD::IVHACD::Parameters parameters;
    parameters.m_resolution = options.voxels;
    parameters.m_maxConvexHulls = options.max_pieces;
    parameters.m_minimumVolumePercentErrorAllowed = 100.0 * options.max_volume_error;
    parameters.m_maxNumVerticesPerCH = options.max_piece_points;
    // Only closed meshes come here, so the default flood fill finds their inside without leaking through holes.

    VHACD::IVHACD *decomposer = VHACD::CreateVHACD();
    const bool computed = decomposer->Compute(points.data(), static_cast<u32>(points.size() / 3), triangles.data(),
                                              static_cast<u32>(triangles.size() / 3), parameters);
    std::vector<ConvexHullf> pieces;
    if (computed) {
        VHACD::IVHACD::ConvexHull piece;
        for (u32 index = 0; index < decomposer->GetNConvexHulls(); ++index) {
            decomposer->GetConvexHull(index, piece);
            std::vector<Eigen::Vector3d> piece_points;
            for (const VHACD::Vertex &point : piece.m_points) {
                piece_points.emplace_back(point.mX, point.mY, point.mZ);
            }
            // V-HACD may leave slivers that bound no volume; they cover nothing the other pieces miss.
            if (auto hull = hullOf(piece_points)) {
                pieces.push_back(std::move(hull).unwrap().hull);
            }
        }
    }
    decomposer->Release();
    if (pieces.empty()) {
        return Err(std::string("V-HACD left no piece that bounds a volume"));
    }
    return Ok(std::move(pieces));
}

} // namespace

Result<ConvexPieces, std::string> convexDecompose(const SurfaceMesh &mesh, const ConvexDecomposition &options) {
    if (!(options.max_volume_error >= 0.0 && options.max_volume_error < 1.0) || options.max_pieces < 1 ||
        options.voxels < 10000 || options.voxels > 10000000 || options.max_piece_points < 8 ||
        options.max_piece_points > 2048 || !(options.min_thickness >= 0.0)) {
        return Err(std::string("convex decomposition options are out of range"));
    }
    if (mesh.pointCount() < 4) {
        return Err(std::string("a mesh of fewer than 4 points bounds no volume"));
    }
    std::vector<Eigen::Vector3d> points;
    for (const Eigen::Vector3f &position : mesh.positions()) {
        points.push_back(position.cast<f64>());
    }
    auto hull = hullOf(points);
    if (!hull) {
        if (options.min_thickness > 0.0) {
            if (auto spread_points = spread(points, options.min_thickness)) {
                if (auto thick = hullOf(*spread_points)) {
                    return Ok(ConvexPieces{{std::move(thick).unwrap().hull}, options.min_thickness});
                }
            }
        }
        return Err(std::move(hull).unwrap_err());
    }
    const Option<f64> volume = enclosedVolume(mesh);
    if (!volume || *volume >= (1.0 - options.max_volume_error) * hull.unwrap().volume) {
        return Ok(ConvexPieces{{std::move(hull).unwrap().hull}, none});
    }
    auto pieces = vhacd(mesh, options);
    if (!pieces) {
        return Err(std::move(pieces).unwrap_err());
    }
    return Ok(ConvexPieces{std::move(pieces).unwrap(), none});
}

} // namespace vernon::geometry
