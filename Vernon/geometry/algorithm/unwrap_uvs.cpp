#include "unwrap_uvs.h"

#include "geometry/algorithm/bijective_parameterization.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

namespace vernon::geometry {

namespace {

struct Chart {
    std::vector<FaceIndex> faces;
    std::vector<PointIndex> points;
    std::map<u32, u32> local;
    std::vector<Eigen::Vector2d> uvs;
    Eigen::Vector2d min;
    Eigen::Vector2d extent;
};

/// Faces joined across edges with two faces; an edge with more faces is an error.
Result<std::vector<Chart>, std::string> findCharts(const SurfaceMesh &mesh) {
    auto held = mesh.radialEdgeAdjacency();
    if (!held) {
        return Err(std::string("UnwrapUVs navigates the radial-edge adjacency, which the mesh does not hold"));
    }
    const RadialEdgeAdjacency adjacency = held.unwrap();
    std::vector<i64> chart_of(mesh.faceCount(), -1);
    std::vector<Chart> charts;
    for (FaceIndex seed : mesh.faces()) {
        if (chart_of[seed.value] >= 0) {
            continue;
        }
        const auto id = static_cast<i64>(charts.size());
        Chart chart;
        std::vector<FaceIndex> stack{seed};
        chart_of[seed.value] = id;
        while (!stack.empty()) {
            const FaceIndex face = stack.back();
            stack.pop_back();
            chart.faces.push_back(face);
            for (const CornerIndex corner : mesh.faceCorners(face)) {
                const std::vector<CornerIndex> radial = adjacency.edgeCorners(mesh.cornerEdge(corner)).collect();
                if (radial.size() > 2) {
                    return Err("edge " + std::to_string(mesh.cornerEdge(corner).value) + " has " +
                               std::to_string(radial.size()) + " faces; UnwrapUVs needs a manifold mesh");
                }
                for (const CornerIndex other : radial) {
                    const FaceIndex neighbor = adjacency.cornerFace(other);
                    if (chart_of[neighbor.value] < 0) {
                        chart_of[neighbor.value] = id;
                        stack.push_back(neighbor);
                    }
                }
            }
        }
        charts.push_back(std::move(chart));
    }
    return Ok(std::move(charts));
}

ParameterizationChart toParameterizationChart(const SurfaceMesh &mesh, Chart &chart) {
    ParameterizationChart result;
    for (FaceIndex face : chart.faces) {
        for (const std::array<CornerIndex, 3> &corners : mesh.faceTriangles(face)) {
            std::array<u32, 3> &triangle = result.triangles.emplace_back();
            for (usize c = 0; c < 3; ++c) {
                const PointIndex point = mesh.cornerPoint(corners[c]);
                auto [entry, added] = chart.local.emplace(point.value, static_cast<u32>(chart.points.size()));
                if (added) {
                    chart.points.push_back(point);
                    result.positions.push_back(mesh.positions()[point.value].cast<f64>());
                }
                triangle[c] = entry->second;
            }
        }
    }
    return result;
}

/// Shelf packing: tallest charts first, rows about as wide as the square root of the total box area, so the layout
/// is roughly square. Returns the side length of the square that holds the layout.
f64 packCharts(std::vector<Chart> &charts) {
    f64 box_area = 0.0;
    f64 widest = 0.0;
    for (const Chart &chart : charts) {
        box_area += chart.extent.x() * chart.extent.y();
        widest = std::max(widest, chart.extent.x());
    }
    const f64 gap = 0.02 * std::sqrt(box_area);
    const f64 row_width = std::max(widest, std::sqrt(box_area));
    std::vector<usize> order(charts.size());
    std::iota(order.begin(), order.end(), 0U);
    std::sort(order.begin(), order.end(),
              [&charts](usize a, usize b) { return charts[a].extent.y() > charts[b].extent.y(); });
    Eigen::Vector2d cursor = Eigen::Vector2d::Zero();
    f64 row_height = 0.0;
    f64 side = 0.0;
    for (usize index : order) {
        Chart &chart = charts[index];
        if (cursor.x() > 0.0 && cursor.x() + chart.extent.x() > row_width) {
            cursor = {0.0, cursor.y() + row_height + gap};
            row_height = 0.0;
        }
        const Eigen::Vector2d offset = cursor - chart.min;
        for (Eigen::Vector2d &uv : chart.uvs) {
            uv += offset;
        }
        side = std::max({side, cursor.x() + chart.extent.x(), cursor.y() + chart.extent.y()});
        row_height = std::max(row_height, chart.extent.y());
        cursor.x() += chart.extent.x() + gap;
    }
    return side;
}

} // namespace

std::vector<AttributeKey> UnwrapUVs::reads() const { return {attributes::position.key()}; }

std::vector<AttributeKey> UnwrapUVs::writes() const { return {attributes::uv0.key()}; }

Result<Unit, std::string> UnwrapUVs::run(SurfaceMesh &mesh) const {
    auto found = findCharts(mesh);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    std::vector<Chart> charts = std::move(found).unwrap();
    for (usize c = 0; c < charts.size(); ++c) {
        Chart &chart = charts[c];
        auto uvs = parameterizeBijective(toParameterizationChart(mesh, chart));
        if (!uvs) {
            return Err("chart " + std::to_string(c) + " of face " + std::to_string(chart.faces.front().value) + ": " +
                       uvs.unwrap_err());
        }
        chart.uvs = std::move(uvs).unwrap();
        Eigen::Vector2d max = chart.uvs.front();
        chart.min = chart.uvs.front();
        for (const Eigen::Vector2d &uv : chart.uvs) {
            chart.min = chart.min.cwiseMin(uv);
            max = max.cwiseMax(uv);
        }
        chart.extent = max - chart.min;
    }
    const f64 side = charts.empty() ? 1.0 : packCharts(charts);

    auto written = mesh.attributes().writable(attributes::uv0);
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    std::vector<Eigen::Vector2f> &uv0 = written.unwrap().get();
    for (const Chart &chart : charts) {
        for (FaceIndex face : chart.faces) {
            for (const CornerIndex corner : mesh.faceCorners(face)) {
                uv0[corner.value] = (chart.uvs[chart.local.at(mesh.cornerPoint(corner).value)] / side).cast<f32>();
            }
        }
    }
    return Ok(unit);
}

} // namespace vernon::geometry
