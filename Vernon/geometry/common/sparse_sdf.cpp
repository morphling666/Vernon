#include "geometry/common/sparse_sdf.h"

#include "geometry/common/bound_tree.hpp"

#include <algorithm>
#include <cmath>

namespace vernon::geometry {

namespace {

using Triangle = std::array<Eigen::Vector3d, 3>;

/// \brief the point of a triangle closest to `p`, by Ericson's Voronoi regions ("Real-Time Collision Detection" 5.1.5)
Eigen::Vector3d closestPoint(const Eigen::Vector3d &p, const Triangle &triangle) {
    const auto &[a, b, c] = triangle;
    const Eigen::Vector3d ab = b - a;
    const Eigen::Vector3d ac = c - a;
    const Eigen::Vector3d ap = p - a;
    const f64 d1 = ab.dot(ap);
    const f64 d2 = ac.dot(ap);
    if (d1 <= 0 && d2 <= 0) {
        return a;
    }
    const Eigen::Vector3d bp = p - b;
    const f64 d3 = ab.dot(bp);
    const f64 d4 = ac.dot(bp);
    if (d3 >= 0 && d4 <= d3) {
        return b;
    }
    const f64 vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0 && d1 >= 0 && d3 <= 0) {
        return a + (ab * (d1 / (d1 - d3)));
    }
    const Eigen::Vector3d cp = p - c;
    const f64 d5 = ab.dot(cp);
    const f64 d6 = ac.dot(cp);
    if (d6 >= 0 && d5 <= d6) {
        return c;
    }
    const f64 vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0 && d2 >= 0 && d6 <= 0) {
        return a + (ac * (d2 / (d2 - d6)));
    }
    const f64 va = (d3 * d6) - (d5 * d4);
    if (va <= 0 && (d4 - d3) >= 0 && (d5 - d6) >= 0) {
        return b + ((c - b) * ((d4 - d3) / ((d4 - d3) + (d5 - d6))));
    }
    const f64 denominator = va + vb + vc;
    return a + (ab * (vb / denominator)) + (ac * (vc / denominator));
}

/// \brief the signed solid angle a triangle subtends at `p` (Van Oosterom and Strackee 1983)
f64 solidAngle(const Eigen::Vector3d &p, const Triangle &triangle) {
    const Eigen::Vector3d x = triangle[0] - p;
    const Eigen::Vector3d y = triangle[1] - p;
    const Eigen::Vector3d z = triangle[2] - p;
    const f64 lx = x.norm();
    const f64 ly = y.norm();
    const f64 lz = z.norm();
    const f64 numerator = x.dot(y.cross(z));
    const f64 denominator = (lx * ly * lz) + (x.dot(y) * lz) + (x.dot(z) * ly) + (y.dot(z) * lx);
    return 2 * std::atan2(numerator, denominator);
}

/// The mesh's triangles of nonzero area under a bound tree.
class Surface {
public:
    Surface(const std::vector<Eigen::Vector3d> &vertices, const std::vector<std::array<u32, 3>> &faces) {
        std::vector<AxisAlignedBound3d> bounds;
        for (const std::array<u32, 3> &face : faces) {
            const Triangle triangle{vertices[face[0]], vertices[face[1]], vertices[face[2]]};
            if ((triangle[1] - triangle[0]).cross(triangle[2] - triangle[0]).norm() > 0) {
                triangles_.push_back(triangle);
                bounds.emplace_back(triangle.begin(), triangle.end());
            }
        }
        tree_ = BoundTree3d(bounds);
    }

    f64 unsignedDistance(const Eigen::Vector3d &p) const {
        return std::sqrt(
            tree_.nearest(p, [&](u32 item) { return (closestPoint(p, triangles_[item]) - p).squaredNorm(); }));
    }
    bool inside(const Eigen::Vector3d &p) const {
        f64 angle = 0;
        for (const Triangle &triangle : triangles_) {
            angle += solidAngle(p, triangle);
        }
        return std::abs(angle / (4 * EIGEN_PI)) > 0.5;
    }
    f64 signedDistance(const Eigen::Vector3d &p) const {
        const f64 distance = unsignedDistance(p);
        return inside(p) ? -distance : distance;
    }

    /// \brief The signed distance at each corner of a grid of `count` corners from `origin`, `step` apart, x fastest.
    /// A corner takes the sign of an earlier neighbor farther than `step` from the surface, since then no surface
    /// passes between them; only corners near the surface pay for the winding number.
    std::vector<f64> grid(const Eigen::Vector3d &origin, f64 step, const Eigen::Vector3i &count) const {
        std::vector<f64> distances(static_cast<usize>(count.prod()));
        for (i32 z = 0; z < count.z(); ++z) {
            for (i32 y = 0; y < count.y(); ++y) {
                for (i32 x = 0; x < count.x(); ++x) {
                    const usize at = static_cast<usize>(x + (count.x() * (y + (count.y() * z))));
                    const Eigen::Vector3d p = origin + (Eigen::Vector3d(x, y, z) * step);
                    const f64 distance = unsignedDistance(p);
                    Option<f64> known;
                    const std::array<std::pair<bool, usize>, 3> earlier{{
                        {x > 0, at - 1},
                        {y > 0, at - static_cast<usize>(count.x())},
                        {z > 0, at - static_cast<usize>(count.x() * count.y())},
                    }};
                    for (const auto &[exists, neighbor] : earlier) {
                        if (exists && std::abs(distances[neighbor]) > step) {
                            known = distances[neighbor];
                            break;
                        }
                    }
                    const bool negative = known ? *known < 0 : inside(p);
                    distances[at] = negative ? -distance : distance;
                }
            }
        }
        return distances;
    }

private:
    std::vector<Triangle> triangles_;
    BoundTree3d tree_;
};

/// \brief A grid of `cells` cells of size `cell` from the origin, sampled trilinearly at `at` in cells, its values by
/// corner from `value(x, y, z)`.
template <typename Value>
SparseSdf::Sample trilinear(const Eigen::Vector3d &at, const Eigen::Vector3i &cells, f64 cell, Value &&value) {
    Eigen::Vector3i corner;
    for (int axis = 0; axis < 3; ++axis) {
        corner(axis) = std::clamp(static_cast<i32>(std::floor(at(axis))), 0, cells(axis) - 1);
    }
    const Eigen::Vector3d t = at - corner.cast<f64>();
    SparseSdf::Sample result{0, Eigen::Vector3d::Zero()};
    for (int dz = 0; dz < 2; ++dz) {
        for (int dy = 0; dy < 2; ++dy) {
            for (int dx = 0; dx < 2; ++dx) {
                const f64 v = value(corner.x() + dx, corner.y() + dy, corner.z() + dz);
                const f64 wx = dx != 0 ? t.x() : 1 - t.x();
                const f64 wy = dy != 0 ? t.y() : 1 - t.y();
                const f64 wz = dz != 0 ? t.z() : 1 - t.z();
                result.distance += v * wx * wy * wz;
                result.gradient += v * Eigen::Vector3d((dx != 0 ? 1 : -1) * wy * wz, wx * (dy != 0 ? 1 : -1) * wz,
                                                       wx * wy * (dz != 0 ? 1 : -1));
            }
        }
    }
    result.gradient /= cell;
    return result;
}

usize sampleAt(i32 x, i32 y, i32 z) {
    return static_cast<usize>(x + (SparseSdf::brick_side * (y + (SparseSdf::brick_side * z))));
}

} // namespace

f64 signedDistance(const Eigen::Vector3d &point, const std::vector<Eigen::Vector3d> &vertices,
                   const std::vector<std::array<u32, 3>> &faces) {
    return Surface(vertices, faces).signedDistance(point);
}

Result<SparseSdf, std::string> SparseSdf::cook(const std::vector<Eigen::Vector3d> &vertices,
                                               const std::vector<std::array<u32, 3>> &faces, i32 cells,
                                               Option<f64> band) {
    if (faces.empty() || vertices.empty()) {
        return Err(std::string("a field is cooked from a mesh with faces"));
    }
    for (const Eigen::Vector3d &vertex : vertices) {
        if (!vertex.allFinite()) {
            return Err(std::string("a field is cooked from a mesh with finite vertices"));
        }
    }
    for (const std::array<u32, 3> &face : faces) {
        if (std::any_of(face.begin(), face.end(), [&](u32 v) { return v >= vertices.size(); })) {
            return Err(std::string("a face names a vertex past the mesh's"));
        }
    }
    if (cells < brick) {
        return Err("a field has at least " + std::to_string(brick) + " cells along its longest axis");
    }
    Eigen::Vector3d lower = vertices[0];
    Eigen::Vector3d upper = vertices[0];
    for (const Eigen::Vector3d &vertex : vertices) {
        lower = lower.cwiseMin(vertex);
        upper = upper.cwiseMax(vertex);
    }
    SparseSdf sdf;
    sdf.h_ = (upper - lower).maxCoeff() / cells;
    if (!(sdf.h_ > 0)) {
        return Err(std::string("a field is cooked from a mesh with volume"));
    }
    sdf.band_ = band ? *band : 2 * sdf.h_;
    if (!(sdf.band_ >= 0) || !std::isfinite(sdf.band_)) {
        return Err(std::string("a field's band is finite and not negative"));
    }
    const f64 span = brick * sdf.h_;
    // The box holds the band and one more cell around the surface, in whole bricks.
    const f64 reach = sdf.band_ + sdf.h_;
    for (int axis = 0; axis < 3; ++axis) {
        sdf.bricks_(axis) = std::max(1, static_cast<i32>(std::ceil((upper(axis) - lower(axis) + (2 * reach)) / span)));
    }
    sdf.low_ = ((lower + upper) / 2) - (sdf.bricks_.cast<f64>() * (span / 2));

    const Surface surface(vertices, faces);
    sdf.coarse_ = surface.grid(sdf.low_, span, sdf.bricks_ + Eigen::Vector3i::Ones());
    // A point of a brick lies within the band only if the brick's center lies within the band and half its diagonal.
    const f64 keep = sdf.band_ + (span * std::sqrt(3.0) / 2);
    sdf.index_.assign(static_cast<usize>(sdf.bricks_.prod()), -1);
    i32 rows = 0;
    for (i32 z = 0; z < sdf.bricks_.z(); ++z) {
        for (i32 y = 0; y < sdf.bricks_.y(); ++y) {
            for (i32 x = 0; x < sdf.bricks_.x(); ++x) {
                const Eigen::Vector3d origin = sdf.low_ + (Eigen::Vector3d(x, y, z) * span);
                if (surface.unsignedDistance(origin + Eigen::Vector3d::Constant(span / 2)) > keep) {
                    continue;
                }
                sdf.index_[static_cast<usize>(x + (sdf.bricks_.x() * (y + (sdf.bricks_.y() * z))))] = rows++;
                const std::vector<f64> brick_values =
                    surface.grid(origin, sdf.h_, Eigen::Vector3i::Constant(brick_side));
                sdf.samples_.insert(sdf.samples_.end(), brick_values.begin(), brick_values.end());
            }
        }
    }
    return Ok(std::move(sdf));
}

std::pair<std::vector<Eigen::Vector3d>, std::vector<std::array<u32, 3>>> splitTriangles(const SurfaceMesh &mesh) {
    std::vector<Eigen::Vector3d> vertices;
    for (const Eigen::Vector3f &position : mesh.positions()) {
        vertices.push_back(position.cast<f64>());
    }
    std::vector<std::array<u32, 3>> faces;
    for (const FaceIndex face : mesh.faces()) {
        for (const std::array<CornerIndex, 3> &corners : mesh.faceTriangles(face)) {
            faces.push_back({mesh.cornerPoint(corners[0]).value, mesh.cornerPoint(corners[1]).value,
                             mesh.cornerPoint(corners[2]).value});
        }
    }
    return {std::move(vertices), std::move(faces)};
}

Result<SparseSdf, std::string> SparseSdf::cook(const SurfaceMesh &mesh, i32 cells, Option<f64> band) {
    const auto [vertices, faces] = splitTriangles(mesh);
    return cook(vertices, faces, cells, band);
}

Result<SparseSdf, std::string> SparseSdf::fromParts(const Eigen::Vector3d &low, f64 h, const Eigen::Vector3i &bricks,
                                                    f64 band, std::vector<f64> coarse, std::vector<i32> index,
                                                    std::vector<f64> samples) {
    SparseSdf sdf;
    sdf.low_ = low;
    sdf.h_ = h;
    sdf.bricks_ = bricks;
    sdf.band_ = band;
    sdf.coarse_ = std::move(coarse);
    sdf.index_ = std::move(index);
    sdf.samples_ = std::move(samples);
    if (auto valid = sdf.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(sdf));
}

SparseSdf::Sample SparseSdf::sample(const Eigen::Vector3d &point) const {
    const Eigen::Vector3i cells = bricks_ * brick;
    const Eigen::Vector3d u = (point - low_) / h_;
    const Eigen::Vector3d clamped = u.cwiseMax(0.0).cwiseMin(cells.cast<f64>());
    const Eigen::Vector3d away = (u - clamped) * h_;
    Eigen::Vector3i at;
    for (int axis = 0; axis < 3; ++axis) {
        at(axis) = std::min(static_cast<i32>(std::floor(clamped(axis) / brick)), bricks_(axis) - 1);
    }
    const i32 row = index_[static_cast<usize>(at.x() + (bricks_.x() * (at.y() + (bricks_.y() * at.z()))))];
    Sample result;
    if (row >= 0) {
        const f64 *values = samples_.data() + (static_cast<usize>(row) * brick_samples);
        result = trilinear(clamped - (at.cast<f64>() * brick), Eigen::Vector3i::Constant(brick), h_,
                           [&](i32 x, i32 y, i32 z) { return values[sampleAt(x, y, z)]; });
    } else {
        const Eigen::Vector3i corners = bricks_ + Eigen::Vector3i::Ones();
        result = trilinear(clamped / brick, bricks_, h_ * brick, [&](i32 x, i32 y, i32 z) {
            return coarse_[static_cast<usize>(x + (corners.x() * (y + (corners.y() * z))))];
        });
    }
    const f64 outside = away.norm();
    if (outside > 0) {
        result.distance += outside;
        result.gradient = away / outside;
    }
    return result;
}

Result<Unit, std::string> SparseSdf::validate() const {
    if (bricks_.minCoeff() < 1 || !(h_ > 0) || !(band_ >= 0) || !low_.allFinite()) {
        return Err(std::string("a field has at least one brick per axis, a positive cell and a band"));
    }
    const Eigen::Vector3i corners = bricks_ + Eigen::Vector3i::Ones();
    if (coarse_.size() != static_cast<usize>(corners.prod()) || index_.size() != static_cast<usize>(bricks_.prod())) {
        return Err(std::string("the coarse grid or the brick index does not match the bricks"));
    }
    if (samples_.size() % brick_samples != 0) {
        return Err(std::string("a brick does not hold (brick + 1)^3 samples"));
    }
    std::vector<u8> named(brickCount(), 0);
    for (const i32 row : index_) {
        if (row < -1 || row >= static_cast<i32>(named.size()) || (row >= 0 && named[row]++ != 0)) {
            return Err(std::string("the brick index does not name each brick row once"));
        }
    }
    if (std::find(named.begin(), named.end(), 0) != named.end()) {
        return Err(std::string("a brick row is named by no brick"));
    }
    const auto finite = [](f64 v) { return std::isfinite(v); };
    if (!std::all_of(coarse_.begin(), coarse_.end(), finite) ||
        !std::all_of(samples_.begin(), samples_.end(), finite)) {
        return Err(std::string("a field holds a sample that is not finite"));
    }
    const f64 tolerance = 1e-9 * std::max(h_ * brick * bricks_.maxCoeff(), 1.0);
    const auto rowOf = [&](i32 x, i32 y, i32 z) {
        return index_[static_cast<usize>(x + (bricks_.x() * (y + (bricks_.y() * z))))];
    };
    const auto brickAt = [&](i32 row) { return samples_.data() + (static_cast<usize>(row) * brick_samples); };
    for (i32 z = 0; z < bricks_.z(); ++z) {
        for (i32 y = 0; y < bricks_.y(); ++y) {
            for (i32 x = 0; x < bricks_.x(); ++x) {
                const i32 row = rowOf(x, y, z);
                if (row < 0) {
                    continue;
                }
                const f64 *values = brickAt(row);
                for (int corner = 0; corner < 8; ++corner) {
                    const i32 cx = corner & 1;
                    const i32 cy = (corner >> 1) & 1;
                    const i32 cz = (corner >> 2) & 1;
                    const f64 fine = values[sampleAt(cx * brick, cy * brick, cz * brick)];
                    const f64 grid =
                        coarse_[static_cast<usize>(x + cx + (corners.x() * (y + cy + (corners.y() * (z + cz)))))];
                    if (std::abs(fine - grid) > tolerance) {
                        return Err("brick (" + std::to_string(x) + ", " + std::to_string(y) + ", " + std::to_string(z) +
                                   ") differs from the coarse grid at its corners");
                    }
                }
                for (int axis = 0; axis < 3; ++axis) {
                    Eigen::Vector3i next(x, y, z);
                    ++next(axis);
                    if (next(axis) >= bricks_(axis) || rowOf(next.x(), next.y(), next.z()) < 0) {
                        continue;
                    }
                    const f64 *neighbor = brickAt(rowOf(next.x(), next.y(), next.z()));
                    for (i32 i = 0; i < brick_side; ++i) {
                        for (i32 j = 0; j < brick_side; ++j) {
                            Eigen::Vector3i face;
                            face(axis) = 0;
                            face((axis + 1) % 3) = i;
                            face((axis + 2) % 3) = j;
                            Eigen::Vector3i far = face;
                            far(axis) = brick;
                            if (std::abs(values[sampleAt(far.x(), far.y(), far.z())] -
                                         neighbor[sampleAt(face.x(), face.y(), face.z())]) > tolerance) {
                                return Err("brick (" + std::to_string(x) + ", " + std::to_string(y) + ", " +
                                           std::to_string(z) + ") differs from its neighbor on their shared face");
                            }
                        }
                    }
                }
            }
        }
    }
    return Ok(unit);
}

} // namespace vernon::geometry
