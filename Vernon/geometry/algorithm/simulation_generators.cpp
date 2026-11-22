#include "geometry/algorithm/simulation_generators.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace vernon::geometry {
namespace {

std::pair<Eigen::Vector3d, Eigen::Vector3d> extremes(const std::vector<Eigen::Vector3d> &points) {
    Eigen::Vector3d low = points.front();
    Eigen::Vector3d high = points.front();
    for (const Eigen::Vector3d &p : points) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    return {low, high};
}

} // namespace

u32 flattestAxis(const std::vector<Eigen::Vector3d> &points) {
    const auto [low, high] = extremes(points);
    const Eigen::Vector3d spread = high - low;
    u32 normal = 0;
    for (u32 a = 1; a < 3; ++a) {
        if (spread[a] < spread[normal]) {
            normal = a;
        }
    }
    return normal;
}

std::vector<Eigen::Vector2d> planarUvs(const std::vector<Eigen::Vector3d> &points, u32 normal_axis) {
    const auto [low, high] = extremes(points);
    const u32 u = normal_axis == 0 ? 1 : 0;
    const u32 v = normal_axis == 2 ? 1 : 2;
    const Eigen::Vector3d extent = (high - low).cwiseMax(1e-12);
    std::vector<Eigen::Vector2d> uvs;
    uvs.reserve(points.size());
    for (const Eigen::Vector3d &p : points) {
        uvs.emplace_back((p[u] - low[u]) / extent[u], (p[v] - low[v]) / extent[v]);
    }
    return uvs;
}

std::vector<f64> evenSpacing(f64 length, u32 count) {
    std::vector<f64> values(count + 1);
    const f64 step = length / static_cast<f64>(count);
    for (u32 i = 0; i < count; ++i) {
        values[i] = static_cast<f64>(i) * step;
    }
    values[count] = length;
    return values;
}

void orientTets(const std::vector<Eigen::Vector3d> &positions, std::vector<std::array<u32, 4>> &tets) {
    for (std::array<u32, 4> &tet : tets) {
        const Eigen::Vector3d &x0 = positions[tet[0]];
        const f64 volume = (positions[tet[1]] - x0).dot((positions[tet[2]] - x0).cross(positions[tet[3]] - x0));
        if (volume < 0.0) {
            std::swap(tet[2], tet[3]);
        }
    }
}

Result<Unit, std::string> UvSurface::validate() const {
    if (uvs.size() != positions.size()) {
        return Err(std::string("a surface has a uv per point"));
    }
    for (usize p = 0; p < positions.size(); ++p) {
        if (!positions[p].allFinite() || !uvs[p].allFinite()) {
            return Err("surface point " + std::to_string(p) + " is not finite");
        }
    }
    for (const std::array<u32, 3> &t : triangles) {
        if (t[0] >= positions.size() || t[1] >= positions.size() || t[2] >= positions.size()) {
            return Err(std::string("a surface triangle names a point that does not exist"));
        }
    }
    return Ok(unit);
}

UvSurface twoSided(const UvSurface &sheet) {
    UvSurface both = sheet;
    const u32 n = static_cast<u32>(sheet.positions.size());
    both.positions.insert(both.positions.end(), sheet.positions.begin(), sheet.positions.end());
    both.uvs.insert(both.uvs.end(), sheet.uvs.begin(), sheet.uvs.end());
    for (const std::array<u32, 3> &t : sheet.triangles) {
        both.triangles.push_back({t[0] + n, t[2] + n, t[1] + n});
    }
    return both;
}

UvSurface boundarySurface(const TetMesh &mesh) {
    const std::vector<Eigen::Vector3d> &p = mesh.positions();
    const std::vector<std::array<u32, 4>> &tets = mesh.tets();
    std::vector<std::array<u32, 3>> faces;
    for (u32 c = 0; c < 4; ++c) {
        for (usize t = 0; t < tets.size(); ++t) {
            if (mesh.neighbors()[t][c] < 0) {
                const std::array<u32, 3> &local = TetMesh::face_corners[c];
                faces.push_back({tets[t][local[0]], tets[t][local[1]], tets[t][local[2]]});
            }
        }
    }
    std::vector<std::pair<u32, u32>> corners;
    for (const std::array<u32, 3> &f : faces) {
        const Eigen::Vector3d normal = (p[f[1]] - p[f[0]]).cross(p[f[2]] - p[f[0]]);
        Eigen::Index axis = 0;
        normal.cwiseAbs().maxCoeff(&axis);
        const u32 side = (2 * static_cast<u32>(axis)) + (normal[axis] > 0.0 ? 1U : 0U);
        for (u32 v : f) {
            corners.emplace_back(v, side);
        }
    }
    std::vector<std::pair<u32, u32>> vertices = corners;
    std::sort(vertices.begin(), vertices.end());
    vertices.erase(std::unique(vertices.begin(), vertices.end()), vertices.end());
    UvSurface surface;
    surface.triangles.resize(faces.size());
    for (usize c = 0; c < corners.size(); ++c) {
        surface.triangles[c / 3][c % 3] =
            static_cast<u32>(std::lower_bound(vertices.begin(), vertices.end(), corners[c]) - vertices.begin());
    }
    surface.uvs.resize(vertices.size());
    for (u32 side = 0; side < 6; ++side) {
        std::vector<usize> members;
        std::vector<Eigen::Vector3d> points;
        for (usize v = 0; v < vertices.size(); ++v) {
            if (vertices[v].second == side) {
                members.push_back(v);
                points.push_back(p[vertices[v].first]);
            }
        }
        if (members.empty()) {
            continue;
        }
        const std::vector<Eigen::Vector2d> projected = planarUvs(points, side / 2);
        for (usize m = 0; m < members.size(); ++m) {
            surface.uvs[members[m]] = projected[m];
        }
    }
    for (const auto &[point, side] : vertices) {
        surface.positions.push_back(p[point]);
    }
    return surface;
}

Result<UvSurface, std::string> tubeSurface(const Polyline &line, f64 radius) {
    if (!(radius > 0.0) || !std::isfinite(radius)) {
        return Err(std::string("a tube's radius is finite and positive"));
    }
    const std::vector<Eigen::Vector3d> &rest = line.positions();
    const std::vector<u32> &offsets = line.offsets();
    std::array<f64, tube_sides> angles{};
    for (u32 s = 0; s < tube_sides; ++s) {
        angles[s] = (2.0 * EIGEN_PI * static_cast<f64>(s)) / static_cast<f64>(tube_sides);
    }
    UvSurface surface;
    for (usize strand = 0; strand + 1 < offsets.size(); ++strand) {
        const u32 first = offsets[strand];
        const u32 m = offsets[strand + 1] - first;
        const u32 count = static_cast<u32>(surface.positions.size());
        std::vector<Eigen::Vector3d> tangents(m);
        for (u32 k = 0; k < m; ++k) {
            const Eigen::Vector3d axis = rest[first + (k + 1 == m ? k : k + 1)] - rest[first + (k == 0 ? 0 : k - 1)];
            tangents[k] = axis / axis.norm();
        }
        Eigen::Index least = 0;
        tangents[0].cwiseAbs().minCoeff(&least);
        std::vector<Eigen::Vector3d> normals(m);
        normals[0] = tangents[0].cross(Eigen::Vector3d::Unit(least));
        normals[0] /= normals[0].norm();
        for (u32 k = 1; k < m; ++k) {
            const Eigen::Vector3d n = normals[k - 1] - (tangents[k] * normals[k - 1].dot(tangents[k]));
            normals[k] = n / n.norm();
        }
        std::vector<f64> along(m, 0.0);
        for (u32 k = 1; k < m; ++k) {
            along[k] = along[k - 1] + (rest[first + k] - rest[first + k - 1]).norm();
        }
        const f64 total = std::max(along[m - 1], 1e-12);
        for (u32 k = 0; k < m; ++k) {
            const Eigen::Vector3d binormal = tangents[k].cross(normals[k]);
            for (u32 s = 0; s < tube_sides; ++s) {
                const Eigen::Vector3d ring =
                    radius * ((std::cos(angles[s]) * normals[k]) + (std::sin(angles[s]) * binormal));
                surface.positions.push_back(rest[first + k] + ring);
                surface.uvs.emplace_back(angles[s] / (2.0 * EIGEN_PI), along[k] / total);
            }
        }
        std::vector<std::array<u32, 3>> second;
        for (u32 r = 0; r + 1 < m; ++r) {
            for (u32 s = 0; s < tube_sides; ++s) {
                const u32 a = count + (r * tube_sides) + s;
                const u32 b = count + (r * tube_sides) + ((s + 1) % tube_sides);
                surface.triangles.push_back({a, b, b + tube_sides});
                second.push_back({a, b + tube_sides, a + tube_sides});
            }
        }
        surface.triangles.insert(surface.triangles.end(), second.begin(), second.end());
    }
    return Ok(std::move(surface));
}

Result<SurfaceMesh, std::string> surfaceMesh(const UvSurface &surface) {
    if (auto valid = surface.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    std::vector<Eigen::Vector3f> positions(surface.positions.size());
    std::transform(surface.positions.begin(), surface.positions.end(), positions.begin(),
                   [](const Eigen::Vector3d &p) { return p.cast<f32>(); });
    std::vector<PointIndex> corners;
    corners.reserve(surface.triangles.size() * 3);
    std::vector<Eigen::Vector2f> uvs;
    uvs.reserve(surface.triangles.size() * 3);
    for (const std::array<u32, 3> &t : surface.triangles) {
        for (const u32 point : t) {
            corners.emplace_back(point);
            uvs.push_back(surface.uvs[point].cast<f32>());
        }
    }
    auto mesh =
        SurfaceMesh::fromPolygons(std::move(positions), std::vector<u32>(surface.triangles.size(), 3U), corners);
    if (!mesh) {
        return mesh;
    }
    auto uv = mesh.unwrap().attributes().writable(attributes::uv0);
    if (!uv) {
        return Err(std::move(uv).unwrap_err());
    }
    uv.unwrap().get() = std::move(uvs);
    return mesh;
}

UvSurface pointSurface(const SurfaceMesh &mesh) {
    UvSurface surface;
    surface.positions.resize(mesh.pointCount());
    std::transform(mesh.positions().begin(), mesh.positions().end(), surface.positions.begin(),
                   [](const Eigen::Vector3f &p) { return p.cast<f64>(); });
    surface.uvs.assign(mesh.pointCount(), Eigen::Vector2d::Zero());
    if (const auto uvs = mesh.attributes().get(attributes::uv0)) {
        std::vector<bool> taken(mesh.pointCount(), false);
        for (const CornerIndex corner : mesh.corners()) {
            const u32 point = mesh.cornerPoint(corner).value;
            if (!taken[point]) {
                taken[point] = true;
                surface.uvs[point] = uvs->get()[corner.value].cast<f64>();
            }
        }
    }
    std::vector<std::array<CornerIndex, 3>> triangles;
    for (const FaceIndex face : mesh.faces()) {
        triangles.clear();
        mesh.appendFaceTriangles(face, triangles);
        for (const std::array<CornerIndex, 3> &t : triangles) {
            surface.triangles.push_back(
                {mesh.cornerPoint(t[0]).value, mesh.cornerPoint(t[1]).value, mesh.cornerPoint(t[2]).value});
        }
    }
    return surface;
}

Result<UvSurface, std::string> gridSheet(const SheetGrid &grid) {
    if (grid.cells[0] == 0 || grid.cells[1] == 0 || grid.strips == 0) {
        return Err(std::string("a sheet grid has at least one cell each way and one strip"));
    }
    if (grid.cells[0] % grid.strips != 0) {
        return Err(std::string("a strip grid's first cell count splits evenly into its strips"));
    }
    if (grid.axes[0] > 2 || grid.axes[1] > 2 || grid.axes[0] == grid.axes[1]) {
        return Err(std::string("a sheet grid spans two different world axes"));
    }
    if (!(grid.size.array() > 0.0).all() || !(grid.gap >= 0.0)) {
        return Err(std::string("a sheet grid's size is positive and its gap is not negative"));
    }
    const u32 nx = grid.cells[0] / grid.strips;
    const u32 ny = grid.cells[1];
    const f64 width = (grid.size[0] - (grid.gap * static_cast<f64>(grid.strips - 1))) / static_cast<f64>(grid.strips);
    if (!(width > 0.0)) {
        return Err(std::string("a strip grid's gaps leave its strips no width"));
    }
    const std::vector<f64> xs = evenSpacing(grid.strips > 1 ? width : grid.size[0], nx);
    const std::vector<f64> ys = evenSpacing(grid.size[1], ny);
    UvSurface sheet;
    for (u32 s = 0; s < grid.strips; ++s) {
        const u32 first = static_cast<u32>(sheet.positions.size());
        const f64 shift = static_cast<f64>(s) * (width + grid.gap);
        std::vector<Eigen::Vector3d> strip;
        strip.reserve(xs.size() * ys.size());
        for (f64 y : ys) {
            for (f64 x : xs) {
                Eigen::Vector3d placed = Eigen::Vector3d::Zero();
                placed[grid.axes[0]] = x + shift;
                placed[grid.axes[1]] = y;
                strip.push_back(grid.origin + placed);
            }
        }
        const std::vector<Eigen::Vector2d> uvs = planarUvs(strip, flattestAxis(strip));
        sheet.positions.insert(sheet.positions.end(), strip.begin(), strip.end());
        sheet.uvs.insert(sheet.uvs.end(), uvs.begin(), uvs.end());
        std::vector<std::array<u32, 3>> second;
        for (u32 j = 0; j < ny; ++j) {
            for (u32 i = 0; i < nx; ++i) {
                const u32 a = first + (j * (nx + 1)) + i;
                const u32 b = a + 1;
                const u32 c = a + nx + 1;
                const u32 d = c + 1;
                if ((i + j) % 2 == 0) {
                    sheet.triangles.push_back({a, b, d});
                    second.push_back({a, d, c});
                } else {
                    sheet.triangles.push_back({a, b, c});
                    second.push_back({b, d, c});
                }
            }
        }
        sheet.triangles.insert(sheet.triangles.end(), second.begin(), second.end());
    }
    return Ok(std::move(sheet));
}

Result<TetMesh, std::string> boxTets(const Eigen::Vector3d &size, const std::array<u32, 3> &cells,
                                     const Eigen::Vector3d &origin) {
    if (cells[0] == 0 || cells[1] == 0 || cells[2] == 0 || !(size.array() > 0.0).all()) {
        return Err(std::string("a tet box has a positive size and at least one cell each way"));
    }
    const std::vector<f64> xs = evenSpacing(size[0], cells[0]);
    const std::vector<f64> ys = evenSpacing(size[1], cells[1]);
    const std::vector<f64> zs = evenSpacing(size[2], cells[2]);
    std::vector<Eigen::Vector3d> positions;
    positions.reserve(xs.size() * ys.size() * zs.size());
    for (f64 z : zs) {
        for (f64 y : ys) {
            for (f64 x : xs) {
                positions.push_back(Eigen::Vector3d(x, y, z) + origin);
            }
        }
    }
    const u32 nx = cells[0];
    const u32 ny = cells[1];
    const auto index = [&](u32 i, u32 j, u32 k) { return (((k * (ny + 1)) + j) * (nx + 1)) + i; };
    // Each Kuhn tet walks from corner 0 to corner 7 of its cube adding one axis bit at a time.
    constexpr std::array<std::array<u32, 3>, 6> paths = {
        {{1, 2, 4}, {1, 4, 2}, {2, 1, 4}, {2, 4, 1}, {4, 1, 2}, {4, 2, 1}}};
    std::vector<std::array<u32, 4>> tets;
    tets.reserve(paths.size() * nx * ny * cells[2]);
    for (const std::array<u32, 3> &path : paths) {
        for (u32 k = 0; k < cells[2]; ++k) {
            for (u32 j = 0; j < ny; ++j) {
                for (u32 i = 0; i < nx; ++i) {
                    std::array<u32, 4> tet{};
                    u32 corner = 0;
                    for (u32 step = 0; step < 4; ++step) {
                        if (step > 0) {
                            corner |= path[step - 1];
                        }
                        tet[step] = index(i + (corner & 1U), j + ((corner >> 1U) & 1U), k + ((corner >> 2U) & 1U));
                    }
                    tets.push_back(tet);
                }
            }
        }
    }
    orientTets(positions, tets);
    return TetMesh::create(std::move(positions), std::move(tets));
}

Result<Polyline, std::string> linePolyline(const Eigen::Vector3d &from, const Eigen::Vector3d &to, u32 segments) {
    if (segments == 0) {
        return Err(std::string("a line has at least one segment"));
    }
    const std::vector<f64> ts = evenSpacing(1.0, segments);
    std::vector<Eigen::Vector3d> positions;
    positions.reserve(ts.size());
    for (f64 t : ts) {
        positions.push_back(((1.0 - t) * from) + (t * to));
    }
    return Polyline::create(std::move(positions), {0, segments + 1});
}

} // namespace vernon::geometry
