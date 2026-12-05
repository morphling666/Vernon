#include "geometry/common/sdf_shape.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>
#include <unordered_set>

namespace vernon::geometry {
namespace {

/// The Z-order code of a cube's non-negative integer keys, each below 2^21.
u64 morton(const Eigen::Vector3d &key) {
    u64 code = 0;
    for (int bit = 0; bit < 21; ++bit) {
        for (int axis = 0; axis < 3; ++axis) {
            code |= ((static_cast<u64>(key(axis)) >> bit) & 1U) << ((3 * bit) + axis);
        }
    }
    return code;
}

} // namespace

std::vector<Eigen::Vector3d> surfacePoints(const std::vector<Eigen::Vector3d> &vertices,
                                           const std::vector<std::array<u32, 3>> &faces, f64 spacing) {
    std::set<u32> used;
    for (const std::array<u32, 3> &face : faces) {
        used.insert(face.begin(), face.end());
    }
    std::vector<Eigen::Vector3d> every;
    for (const u32 vertex : used) {
        every.push_back(vertices[vertex]);
    }
    const usize corners = every.size();
    std::vector<i64> steps(faces.size());
    for (usize face = 0; face < faces.size(); ++face) {
        f64 longest = 0.0;
        for (int k = 0; k < 3; ++k) {
            longest = std::max(longest, (vertices[faces[face][k]] - vertices[faces[face][(k + 2) % 3]]).norm());
        }
        steps[face] = std::max(static_cast<i64>(std::ceil(longest / (0.5 * spacing))), i64{1});
    }
    // Candidates group by step count, ascending, then by face, so the first candidate of a cube is the one sdf.py
    // keeps.
    for (const i64 n : std::set<i64>(steps.begin(), steps.end())) {
        for (usize face = 0; face < faces.size(); ++face) {
            if (steps[face] != n) {
                continue;
            }
            const Eigen::Vector3d &a = vertices[faces[face][0]];
            const Eigen::Vector3d &b = vertices[faces[face][1]];
            const Eigen::Vector3d &c = vertices[faces[face][2]];
            const auto scale = static_cast<f64>(n);
            for (i64 i = 0; i <= n; ++i) {
                for (i64 j = 0; i + j <= n; ++j) {
                    every.push_back((static_cast<f64>(n - i - j) / scale * a) + (static_cast<f64>(i) / scale * b) +
                                    (static_cast<f64>(j) / scale * c));
                }
            }
        }
    }
    Eigen::Vector3d low = every[0];
    for (const Eigen::Vector3d &point : every) {
        low = low.cwiseMin(point);
    }
    std::vector<Eigen::Vector3d> points;
    std::vector<u64> codes;
    std::unordered_set<u64> taken;
    for (usize at = 0; at < every.size(); ++at) {
        const u64 code = morton(((every[at] - low) / spacing).array().floor().matrix());
        if (taken.insert(code).second || at < corners) {
            points.push_back(every[at]);
            codes.push_back(code);
        }
    }
    std::vector<usize> order(points.size());
    std::iota(order.begin(), order.end(), 0);
    std::stable_sort(order.begin(), order.end(), [&](usize x, usize y) { return codes[x] < codes[y]; });
    std::vector<Eigen::Vector3d> sorted;
    sorted.reserve(points.size());
    for (const usize at : order) {
        sorted.push_back(points[at]);
    }
    return sorted;
}

SdfShape SdfShape::build(SurfaceMesh mesh, SparseSdf field, f64 spacing, const std::vector<Eigen::Vector3d> &vertices,
                         const std::vector<std::array<u32, 3>> &faces) {
    std::vector<Eigen::Vector3d> points = surfacePoints(vertices, faces, spacing);
    std::vector<Chunk> chunks;
    for (usize start = 0; start < points.size(); start += point_chunk) {
        const usize end = std::min(start + point_chunk, points.size());
        Eigen::Vector3d lower = points[start];
        Eigen::Vector3d upper = points[start];
        for (usize at = start; at < end; ++at) {
            lower = lower.cwiseMin(points[at]);
            upper = upper.cwiseMax(points[at]);
        }
        const Eigen::Vector3d center = (lower + upper) / 2.0;
        f64 radius = 0.0;
        for (usize at = start; at < end; ++at) {
            radius = std::max(radius, (points[at] - center).norm());
        }
        chunks.push_back(Chunk{center, radius});
    }
    Eigen::Vector3d extent = Eigen::Vector3d::Zero();
    for (const std::array<u32, 3> &face : faces) {
        for (const u32 vertex : face) {
            extent = extent.cwiseMax(vertices[vertex].cwiseAbs());
        }
    }
    return SdfShape(std::make_shared<const Data>(
        Data{std::move(mesh), std::move(field), spacing, std::move(points), std::move(chunks), extent}));
}

Result<SdfShape, std::string> SdfShape::cook(SurfaceMesh mesh, i32 cells, Option<f64> band, Option<f64> spacing) {
    const auto [vertices, faces] = splitTriangles(mesh);
    auto field = SparseSdf::cook(vertices, faces, cells, band);
    if (!field) {
        return Err(std::move(field).unwrap_err());
    }
    const f64 apart = spacing ? *spacing : 2.0 * field.unwrap().h();
    if (!(apart > 0.0) || !std::isfinite(apart)) {
        return Err(std::string("a shape's surface points have a positive spacing"));
    }
    return Ok(build(std::move(mesh), std::move(field).unwrap(), apart, vertices, faces));
}

Result<SdfShape, std::string> SdfShape::fromParts(SurfaceMesh mesh, SparseSdf field, f64 spacing) {
    if (!(spacing > 0.0) || !std::isfinite(spacing)) {
        return Err(std::string("a shape's surface points have a positive spacing"));
    }
    const auto [vertices, faces] = splitTriangles(mesh);
    if (faces.empty()) {
        return Err(std::string("a shape's mesh has faces"));
    }
    SdfShape shape = build(std::move(mesh), std::move(field), spacing, vertices, faces);
    if (auto valid = shape.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(shape));
}

Result<Unit, std::string> SdfShape::validate() const {
    if (auto valid = data_->field.validate(); !valid) {
        return valid;
    }
    const std::vector<Eigen::Vector3d> &points = data_->points;
    if (points.empty()) {
        return Err(std::string("a shape has surface points"));
    }
    if (data_->chunks.size() != (points.size() + point_chunk - 1) / point_chunk) {
        return Err(std::string("a shape's chunks do not cover its points"));
    }
    const auto within = [](f64 value, f64 limit) { return value <= (limit * (1.0 + 1e-12)) + 1e-12; };
    for (usize at = 0; at < points.size(); ++at) {
        const Chunk &chunk = data_->chunks[at / point_chunk];
        if (!within((points[at] - chunk.center).norm(), chunk.radius)) {
            return Err(std::string("a surface point lies outside its chunk's sphere"));
        }
        for (int axis = 0; axis < 3; ++axis) {
            if (!within(std::abs(points[at](axis)), data_->extent(axis))) {
                return Err(std::string("a surface point lies outside the shape's extent"));
            }
        }
        if (std::abs(data_->field.sample(points[at]).distance) > data_->field.h()) {
            return Err(std::string("a surface point lies off the field's zero level by more than a cell"));
        }
    }
    return Ok(unit);
}

} // namespace vernon::geometry
