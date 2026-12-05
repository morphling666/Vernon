#include "geometry/algorithm/tetrahedralize.h"

#include "geometry/algorithm/simulation_generators.h"
#include "utils/parallel.h"

#include <algorithm>
#include <cmath>

namespace vernon::geometry {

std::vector<f64> windingNumbers(const std::vector<Eigen::Vector3d> &queries, const std::vector<Eigen::Vector3d> &points,
                                const std::vector<std::array<u32, 3>> &triangles) {
    std::vector<f64> result(queries.size(), 0.0);
    constexpr usize chunk = 256;
    const usize chunks = (queries.size() + chunk - 1) / chunk;
    utils::parallelIndexFor(0, static_cast<int>(chunks), [&](int c) {
        const usize end = std::min(queries.size(), (static_cast<usize>(c) + 1) * chunk);
        for (usize q = static_cast<usize>(c) * chunk; q < end; ++q) {
            f64 sum = 0.0;
            for (const std::array<u32, 3> &t : triangles) {
                const Eigen::Vector3d a = points[t[0]] - queries[q];
                const Eigen::Vector3d b = points[t[1]] - queries[q];
                const Eigen::Vector3d c3 = points[t[2]] - queries[q];
                const f64 la = a.norm();
                const f64 lb = b.norm();
                const f64 lc = c3.norm();
                const f64 numerator = a.dot(b.cross(c3));
                const f64 denominator = (la * lb * lc) + (a.dot(b) * lc) + (b.dot(c3) * la) + (c3.dot(a) * lb);
                sum += std::atan2(numerator, denominator);
            }
            result[q] = sum / (2.0 * EIGEN_PI);
        }
    });
    return result;
}

TetSoup bccLattice(const Eigen::Vector3d &low, const Eigen::Vector3d &high, f64 cell) {
    std::array<i64, 3> count{};
    std::array<i64, 3> nodes{};
    for (usize a = 0; a < 3; ++a) {
        count[a] = static_cast<i64>(std::ceil((high[a] - low[a]) / cell)) + 2;
        nodes[a] = count[a] + 1;
    }
    const Eigen::Vector3d origin = low - Eigen::Vector3d::Constant(cell);
    TetSoup soup;
    const i64 grid_points = nodes[0] * nodes[1] * nodes[2];
    soup.positions.reserve(static_cast<usize>(grid_points + (count[0] * count[1] * count[2])));
    for (i64 k = 0; k < nodes[2]; ++k) {
        for (i64 j = 0; j < nodes[1]; ++j) {
            for (i64 i = 0; i < nodes[0]; ++i) {
                soup.positions.push_back(
                    origin + (Eigen::Vector3d(static_cast<f64>(i), static_cast<f64>(j), static_cast<f64>(k)) * cell));
            }
        }
    }
    for (i64 k = 0; k < count[2]; ++k) {
        for (i64 j = 0; j < count[1]; ++j) {
            for (i64 i = 0; i < count[0]; ++i) {
                soup.positions.push_back(
                    origin + ((Eigen::Vector3d(static_cast<f64>(i), static_cast<f64>(j), static_cast<f64>(k)) +
                               Eigen::Vector3d::Constant(0.5)) *
                              cell));
            }
        }
    }
    const auto node = [&](const std::array<i64, 3> &ijk) {
        return static_cast<u32>((((ijk[2] * nodes[1]) + ijk[1]) * nodes[0]) + ijk[0]);
    };
    const auto center = [&](const std::array<i64, 3> &ijk) {
        return static_cast<u32>(grid_points + (((ijk[2] * count[1]) + ijk[1]) * count[0]) + ijk[0]);
    };
    const auto shifted = [](std::array<i64, 3> ijk, usize axis) {
        ++ijk[axis];
        return ijk;
    };
    for (usize axis = 0; axis < 3; ++axis) {
        const usize u = (axis + 1) % 3;
        const usize v = (axis + 2) % 3;
        std::vector<std::array<i64, 3>> near;
        for (i64 k = 0; k < count[2]; ++k) {
            for (i64 j = 0; j < count[1]; ++j) {
                for (i64 i = 0; i < count[0]; ++i) {
                    const std::array<i64, 3> ijk{i, j, k};
                    if (ijk[axis] + 1 < count[axis]) {
                        near.push_back(ijk);
                    }
                }
            }
        }
        for (usize edge = 0; edge < 4; ++edge) {
            for (const std::array<i64, 3> &n : near) {
                const std::array<i64, 3> face = shifted(n, axis);
                const std::array<std::array<i64, 3>, 4> ring = {face, shifted(face, u), shifted(shifted(face, u), v),
                                                                shifted(face, v)};
                soup.tets.push_back({center(n), center(face), node(ring[edge]), node(ring[(edge + 1) % 4])});
            }
        }
    }
    orientTets(soup.positions, soup.tets);
    return soup;
}

Result<TetMesh, std::string> tetrahedralize(const std::vector<Eigen::Vector3d> &points,
                                            const std::vector<std::array<u32, 3>> &triangles, f64 cell,
                                            const std::vector<Eigen::Vector3d> &anchors) {
    if (points.empty() || triangles.empty()) {
        return Err(std::string("a tetrahedralized surface has points and triangles"));
    }
    if (!(cell > 0.0) || !std::isfinite(cell)) {
        return Err(std::string("a tetrahedralization's cell is finite and positive"));
    }
    for (const std::array<u32, 3> &t : triangles) {
        if (t[0] >= points.size() || t[1] >= points.size() || t[2] >= points.size()) {
            return Err(std::string("a tetrahedralized surface's triangle names a point that does not exist"));
        }
    }
    Eigen::Vector3d low = points.front();
    Eigen::Vector3d high = low;
    for (const Eigen::Vector3d &p : points) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    TetSoup lattice = bccLattice(low, high, cell);
    const usize lattice_points = lattice.positions.size();
    std::vector<Eigen::Vector3d> queries = lattice.positions;
    queries.reserve(lattice_points + lattice.tets.size());
    for (const std::array<u32, 4> &t : lattice.tets) {
        queries.push_back(
            (lattice.positions[t[0]] + lattice.positions[t[1]] + lattice.positions[t[2]] + lattice.positions[t[3]]) /
            4.0);
    }
    const std::vector<f64> winding = windingNumbers(queries, points, triangles);
    std::vector<bool> kept(lattice.tets.size(), false);
    for (usize t = 0; t < lattice.tets.size(); ++t) {
        kept[t] = winding[lattice_points + t] > 0.5;
        for (u32 corner : lattice.tets[t]) {
            kept[t] = kept[t] || winding[corner] > 0.5;
        }
    }
    if (!anchors.empty()) {
        auto whole = TetMesh::create(lattice.positions, lattice.tets);
        if (!whole) {
            return Err("the BCC lattice is not a tet mesh: " + std::move(whole).unwrap_err());
        }
        for (const Eigen::Vector3d &anchor : anchors) {
            kept[whole.unwrap().enclosing(anchor).tet] = true;
        }
    }
    std::vector<bool> used(lattice_points, false);
    for (usize t = 0; t < lattice.tets.size(); ++t) {
        if (kept[t]) {
            for (u32 corner : lattice.tets[t]) {
                used[corner] = true;
            }
        }
    }
    std::vector<u32> renumber(lattice_points, 0);
    std::vector<Eigen::Vector3d> positions;
    for (usize p = 0; p < lattice_points; ++p) {
        if (used[p]) {
            renumber[p] = static_cast<u32>(positions.size());
            positions.push_back(lattice.positions[p]);
        }
    }
    std::vector<std::array<u32, 4>> tets;
    for (usize t = 0; t < lattice.tets.size(); ++t) {
        if (kept[t]) {
            const std::array<u32, 4> &tet = lattice.tets[t];
            tets.push_back({renumber[tet[0]], renumber[tet[1]], renumber[tet[2]], renumber[tet[3]]});
        }
    }
    if (tets.empty()) {
        return Err(std::string("a tetrahedralized surface encloses no lattice tet"));
    }
    return TetMesh::create(std::move(positions), std::move(tets));
}

} // namespace vernon::geometry
