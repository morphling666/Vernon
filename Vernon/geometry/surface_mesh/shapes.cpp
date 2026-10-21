#include "shapes.h"

#include <array>
#include <cmath>

namespace vernon::geometry {
namespace {

/// Faces with a uv per corner.
class UvMeshBuilder {
public:
    PointIndex addPoint(const Eigen::Vector3f &position) {
        positions_.push_back(position);
        return PointIndex(static_cast<u32>(positions_.size() - 1));
    }

    void addFace(const std::vector<PointIndex> &ccw, const std::vector<Eigen::Vector2f> &uvs) {
        face_sizes_.push_back(static_cast<u32>(ccw.size()));
        corner_points_.insert(corner_points_.end(), ccw.begin(), ccw.end());
        uvs_.insert(uvs_.end(), uvs.begin(), uvs.end());
    }

    SurfaceMesh finish() && {
        SurfaceMesh mesh = SurfaceMesh::fromPolygons(std::move(positions_), face_sizes_, corner_points_)
                               .expect("generated shape faces are simple");
        mesh.attributes().writable(attributes::uv0).expect("a fresh mesh has no uv0").get() = std::move(uvs_);
        return mesh;
    }

private:
    std::vector<Eigen::Vector3f> positions_;
    std::vector<u32> face_sizes_;
    std::vector<PointIndex> corner_points_;
    std::vector<Eigen::Vector2f> uvs_;
};

constexpr f32 two_pi = 2.0F * static_cast<f32>(EIGEN_PI);

/// `count + 1` points of a circular arc of `radius` about `center`, from `from` to `to` radians, endpoints exact so
/// that a pole has radius exactly 0.
void appendArc(std::vector<Eigen::Vector2f> &profile, const Eigen::Vector2f &center, f32 radius, f32 from, f32 to,
               u32 count) {
    for (u32 step = 0; step <= count; ++step) {
        const f32 angle = from + ((to - from) * static_cast<f32>(step) / static_cast<f32>(count));
        Eigen::Vector2f point = center + (radius * Eigen::Vector2f(std::cos(angle), std::sin(angle)));
        if (step == 0 || step == count) {
            point.x() = std::abs(point.x()) < radius * 1e-6F ? 0.0F : point.x();
        }
        profile.push_back(point);
    }
}

} // namespace

SurfaceMesh latheMesh(const std::vector<Eigen::Vector2f> &profile, u32 segments, bool closed) {
    UvMeshBuilder builder;
    const usize points = profile.size();
    // A ring's first point index, or the pole's.
    std::vector<PointIndex> first(points);
    for (usize k = 0; k < points; ++k) {
        const Eigen::Vector2f &point = profile[k];
        const u32 ring = point.x() == 0.0F ? 1 : segments;
        for (u32 j = 0; j < ring; ++j) {
            const f32 angle = two_pi * static_cast<f32>(j) / static_cast<f32>(segments);
            const PointIndex vertex =
                builder.addPoint({point.x() * std::cos(angle), point.y(), -point.x() * std::sin(angle)});
            first[k] = j == 0 ? vertex : first[k];
        }
    }
    const usize bands = closed ? points : points - 1;
    std::vector<f32> v(bands + 1, 0.0F);
    for (usize k = 0; k < bands; ++k) {
        v[k + 1] = v[k] + (profile[(k + 1) % points] - profile[k]).norm();
    }
    for (f32 &arc : v) {
        arc /= v.back();
    }
    const auto ringPoint = [&](usize k, u32 j) {
        return profile[k].x() == 0.0F ? first[k] : PointIndex(first[k].value + (j % segments));
    };
    const auto u = [segments](f32 j) { return j / static_cast<f32>(segments); };
    for (usize k = 0; k < bands; ++k) {
        const usize next = (k + 1) % points;
        const bool bottom_pole = profile[k].x() == 0.0F;
        const bool top_pole = profile[next].x() == 0.0F;
        if (bottom_pole && top_pole) {
            continue;
        }
        for (u32 j = 0; j < segments; ++j) {
            const f32 left = static_cast<f32>(j);
            const f32 right = left + 1.0F;
            if (bottom_pole) {
                builder.addFace({ringPoint(k, j), ringPoint(next, j + 1), ringPoint(next, j)},
                                {{u(left + 0.5F), v[k]}, {u(right), v[k + 1]}, {u(left), v[k + 1]}});
            } else if (top_pole) {
                builder.addFace({ringPoint(k, j), ringPoint(k, j + 1), ringPoint(next, j)},
                                {{u(left), v[k]}, {u(right), v[k]}, {u(left + 0.5F), v[k + 1]}});
            } else {
                builder.addFace({ringPoint(k, j), ringPoint(k, j + 1), ringPoint(next, j + 1), ringPoint(next, j)},
                                {{u(left), v[k]}, {u(right), v[k]}, {u(right), v[k + 1]}, {u(left), v[k + 1]}});
            }
        }
    }
    return std::move(builder).finish();
}

SurfaceMesh boxMesh(const Eigen::Vector3f &size) {
    UvMeshBuilder builder;
    const Eigen::Vector3f half = size / 2.0F;
    std::array<PointIndex, 8> corner;
    for (u32 index = 0; index < 8; ++index) {
        // Bit 0 selects +x, bit 1 +y, bit 2 +z.
        const Eigen::Vector3f sign((index & 1U) != 0 ? 1.0F : -1.0F, (index & 2U) != 0 ? 1.0F : -1.0F,
                                   (index & 4U) != 0 ? 1.0F : -1.0F);
        corner[index] = builder.addPoint(sign.cwiseProduct(half));
    }
    const std::vector<Eigen::Vector2f> square{{0.0F, 0.0F}, {1.0F, 0.0F}, {1.0F, 1.0F}, {0.0F, 1.0F}};
    const std::array<std::array<u32, 4>, 6> faces{{
        {0, 2, 3, 1}, // -z
        {4, 5, 7, 6}, // +z
        {0, 4, 6, 2}, // -x
        {1, 3, 7, 5}, // +x
        {0, 1, 5, 4}, // -y
        {2, 6, 7, 3}, // +y
    }};
    for (const std::array<u32, 4> &face : faces) {
        builder.addFace({corner[face[0]], corner[face[1]], corner[face[2]], corner[face[3]]}, square);
    }
    return std::move(builder).finish();
}

SurfaceMesh planeMesh(f32 width, f32 depth, u32 width_cells, u32 depth_cells) {
    UvMeshBuilder builder;
    const auto fraction = [](u32 index, u32 cells) { return static_cast<f32>(index) / static_cast<f32>(cells); };
    // v grows toward -z, so seen from above the uvs wind the way the faces do.
    const auto uv = [&](u32 i, u32 j) {
        return Eigen::Vector2f(fraction(i, width_cells), 1.0F - fraction(j, depth_cells));
    };
    std::vector<PointIndex> grid;
    for (u32 i = 0; i <= width_cells; ++i) {
        for (u32 j = 0; j <= depth_cells; ++j) {
            grid.push_back(builder.addPoint(
                {(fraction(i, width_cells) - 0.5F) * width, 0.0F, (fraction(j, depth_cells) - 0.5F) * depth}));
        }
    }
    const auto point = [&](u32 i, u32 j) { return grid[(i * (depth_cells + 1)) + j]; };
    for (u32 i = 0; i < width_cells; ++i) {
        for (u32 j = 0; j < depth_cells; ++j) {
            builder.addFace({point(i, j), point(i, j + 1), point(i + 1, j + 1), point(i + 1, j)},
                            {uv(i, j), uv(i, j + 1), uv(i + 1, j + 1), uv(i + 1, j)});
        }
    }
    return std::move(builder).finish();
}

SurfaceMesh sphereMesh(f32 radius, u32 segments, u32 rings) {
    std::vector<Eigen::Vector2f> profile;
    appendArc(profile, Eigen::Vector2f::Zero(), radius, -two_pi / 4.0F, two_pi / 4.0F, rings);
    return latheMesh(profile, segments);
}

SurfaceMesh cylinderMesh(f32 length, f32 radius, u32 segments) {
    const f32 half = length / 2.0F;
    return latheMesh({{0.0F, -half}, {radius, -half}, {radius, half}, {0.0F, half}}, segments);
}

SurfaceMesh coneMesh(f32 radius, f32 height, u32 segments) {
    return latheMesh({{0.0F, 0.0F}, {radius, 0.0F}, {0.0F, height}}, segments);
}

SurfaceMesh capsuleMesh(f32 length, f32 radius, u32 segments, u32 hemisphere_rings) {
    const f32 half = length / 2.0F;
    std::vector<Eigen::Vector2f> profile;
    appendArc(profile, {0.0F, -half}, radius, -two_pi / 4.0F, 0.0F, hemisphere_rings);
    appendArc(profile, {0.0F, half}, radius, 0.0F, two_pi / 4.0F, hemisphere_rings);
    return latheMesh(profile, segments);
}

SurfaceMesh torusMesh(f32 inner_radius, f32 outer_radius, u32 segments, u32 tube_segments) {
    const f32 tube = (outer_radius - inner_radius) / 2.0F;
    std::vector<Eigen::Vector2f> profile;
    appendArc(profile, {(outer_radius + inner_radius) / 2.0F, 0.0F}, tube, -two_pi / 2.0F, two_pi / 2.0F,
              tube_segments);
    // The arc's last point repeats its first; the closed profile joins them instead.
    profile.pop_back();
    return latheMesh(profile, segments, true);
}

SurfaceMesh arrowMesh(f32 shaft_length, f32 shaft_radius, f32 head_length, f32 head_radius, u32 segments) {
    return latheMesh({{0.0F, 0.0F},
                      {shaft_radius, 0.0F},
                      {shaft_radius, shaft_length},
                      {head_radius, shaft_length},
                      {0.0F, shaft_length + head_length}},
                     segments);
}

SurfaceMesh doubleArrowMesh(f32 shaft_length, f32 shaft_radius, f32 head_length, f32 head_radius, u32 segments) {
    const f32 half = shaft_length / 2.0F;
    return latheMesh({{0.0F, -half - head_length},
                      {head_radius, -half},
                      {shaft_radius, -half},
                      {shaft_radius, half},
                      {head_radius, half},
                      {0.0F, half + head_length}},
                     segments);
}

} // namespace vernon::geometry
