#include "heat_geodesic.h"

#include "geometry/ddg/operator.h"

#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>

namespace vernon::geometry {

namespace {

/// Points joined through faces; a point without faces is a component of its own.
std::vector<u32> faceComponents(const SurfaceMesh &mesh) {
    std::vector<u32> parent(mesh.pointCount());
    std::iota(parent.begin(), parent.end(), 0U);
    auto find = [&parent](u32 point) {
        while (parent[point] != point) {
            parent[point] = parent[parent[point]];
            point = parent[point];
        }
        return point;
    };
    for (const FaceIndex face : mesh.faces()) {
        const PointIndex first = mesh.cornerPoint(mesh.faceFirst(face));
        for (const PointIndex point : mesh.facePoints(face)) {
            parent[find(point.value)] = find(first.value);
        }
    }
    std::vector<u32> component(mesh.pointCount());
    for (u32 point = 0; point < component.size(); ++point) {
        component[point] = find(point);
    }
    return component;
}

/// Rows and columns of `matrix` whose `index` is not negative, renumbered to that index.
Eigen::SparseMatrix<f64> submatrix(const Eigen::SparseMatrix<f64> &matrix, const std::vector<Eigen::Index> &index,
                                   Eigen::Index size) {
    std::vector<Eigen::Triplet<f64>> entries;
    for (Eigen::Index column = 0; column < matrix.outerSize(); ++column) {
        for (Eigen::SparseMatrix<f64>::InnerIterator entry(matrix, column); entry; ++entry) {
            const Eigen::Index row = index[entry.row()];
            const Eigen::Index col = index[entry.col()];
            if (row >= 0 && col >= 0) {
                entries.emplace_back(row, col, entry.value());
            }
        }
    }
    Eigen::SparseMatrix<f64> result(size, size);
    result.setFromTriplets(entries.begin(), entries.end());
    return result;
}

f64 cotangent(const Eigen::Vector3d &a, const Eigen::Vector3d &b) { return a.dot(b) / a.cross(b).norm(); }

} // namespace

std::vector<AttributeKey> HeatGeodesicDistance::reads() const { return {attributes::position.key()}; }

std::vector<AttributeKey> HeatGeodesicDistance::writes() const { return {{attribute_, AttributeDomain::Point}}; }

Result<Unit, std::string> HeatGeodesicDistance::run(SurfaceMesh &mesh) const {
    if (sources_.empty()) {
        return Err(std::string("HeatGeodesicDistance needs at least one source point"));
    }
    std::vector<u8> on_face(mesh.pointCount(), 0);
    for (const PointIndex point : mesh.cornerPoints()) {
        on_face[point.value] = 1;
    }
    for (const PointIndex source : sources_) {
        if (!source.valid() || source.value >= mesh.pointCount() || on_face[source.value] == 0) {
            return Err("source point " + std::to_string(source.value) + " is not a point of a face");
        }
    }
    for (FaceIndex face : mesh.faces()) {
        if (mesh.faceSize(face) != 3) {
            return Err("HeatGeodesicDistance needs a triangle mesh; face " + std::to_string(face.value) + " has " +
                       std::to_string(mesh.faceSize(face)) + " corners");
        }
    }

    auto built = DifferentialOperator::build(mesh);
    if (!built) {
        return Err(std::move(built).unwrap_err());
    }
    const DifferentialOperator &ddg = built.unwrap();
    const usize vertices = mesh.pointCount();
    std::vector<Eigen::Vector3d> positions(vertices);
    for (usize vertex = 0; vertex < vertices; ++vertex) {
        positions[vertex] = mesh.positions()[vertex].cast<f64>();
    }
    std::vector<u32> sources;
    for (const PointIndex source : sources_) {
        sources.push_back(source.value);
    }

    // Both systems are singular outside the components that hold a source (the Poisson one also inside them, up to
    // a constant), so they are solved only there, with one source per component pinned to 0 in the Poisson system.
    const std::vector<u32> component = faceComponents(mesh);
    std::vector<i64> pinned(vertices, -1);
    for (u32 source : sources) {
        if (pinned[component[source]] < 0) {
            pinned[component[source]] = source;
        }
    }
    std::vector<Eigen::Index> heat_index(vertices, -1);
    std::vector<Eigen::Index> distance_index(vertices, -1);
    std::vector<u32> active;
    std::vector<u32> unpinned;
    for (u32 vertex = 0; vertex < vertices; ++vertex) {
        const i64 pin = pinned[component[vertex]];
        if (pin < 0) {
            continue;
        }
        heat_index[vertex] = static_cast<Eigen::Index>(active.size());
        active.push_back(vertex);
        if (pin != static_cast<i64>(vertex)) {
            distance_index[vertex] = static_cast<Eigen::Index>(unpinned.size());
            unpinned.push_back(vertex);
        }
    }

    const Eigen::SparseMatrix<f64> laplacian = ddg.d0().transpose() * ddg.h1() * ddg.d0();
    f64 edge_length = 0.0;
    for (const EdgeIndex edge : mesh.edges()) {
        const auto &ends = mesh.edgePoints(edge);
        edge_length += (positions[ends[1].value] - positions[ends[0].value]).norm();
    }
    edge_length /= static_cast<f64>(mesh.edgeCount());

    const auto active_count = static_cast<Eigen::Index>(active.size());
    Eigen::VectorXd delta = Eigen::VectorXd::Zero(active_count);
    for (u32 source : sources) {
        delta[heat_index[source]] = 1.0;
    }
    const Eigen::SimplicialLDLT<Eigen::SparseMatrix<f64>> heat_solver(
        submatrix(ddg.h0() + (edge_length * edge_length * laplacian), heat_index, active_count));
    if (heat_solver.info() != Eigen::Success) {
        return Err(std::string("heat flow matrix is not positive definite"));
    }
    const Eigen::VectorXd active_heat = heat_solver.solve(delta);
    Eigen::VectorXd heat = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(vertices));
    for (Eigen::Index i = 0; i < active_count; ++i) {
        heat[active[i]] = active_heat[i];
    }

    // Integrated divergence of the normalized negative heat gradient: per corner i of a face with edges e1, e2 leaving
    // it, (cot(angle opposite e1) e1 + cot(angle opposite e2) e2) . X / 2.
    Eigen::VectorXd divergence = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(vertices));
    for (const FaceIndex face : mesh.faces()) {
        const CornerIndex first = mesh.faceFirst(face);
        const CornerIndex second = mesh.cornerNext(first);
        const std::array<u32, 3> v{mesh.cornerPoint(first).value, mesh.cornerPoint(second).value,
                                   mesh.cornerPoint(mesh.cornerNext(second)).value};
        const std::array<Eigen::Vector3d, 3> p{positions[v[0]], positions[v[1]], positions[v[2]]};
        const Eigen::Vector3d doubled_normal = (p[1] - p[0]).cross(p[2] - p[0]);
        const Eigen::Vector3d normal = doubled_normal.normalized();
        Eigen::Vector3d gradient = Eigen::Vector3d::Zero();
        for (usize i = 0; i < 3; ++i) {
            gradient += heat[v[i]] * normal.cross(p[(i + 2) % 3] - p[(i + 1) % 3]);
        }
        gradient /= doubled_normal.norm();
        const f64 length = gradient.norm();
        if (length == 0.0) {
            continue;
        }
        const Eigen::Vector3d field = -gradient / length;
        for (usize i = 0; i < 3; ++i) {
            const Eigen::Vector3d &at = p[i];
            const Eigen::Vector3d &next = p[(i + 1) % 3];
            const Eigen::Vector3d &prev = p[(i + 2) % 3];
            const f64 cot_at_prev = cotangent(at - prev, next - prev);
            const f64 cot_at_next = cotangent(at - next, prev - next);
            divergence[v[i]] += 0.5 * ((cot_at_prev * (next - at).dot(field)) + (cot_at_next * (prev - at).dot(field)));
        }
    }

    // The Laplacian here is positive semidefinite, the negative of the paper's, hence the sign of the right side.
    Eigen::VectorXd phi = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(vertices));
    const auto unpinned_count = static_cast<Eigen::Index>(unpinned.size());
    if (unpinned_count > 0) {
        Eigen::VectorXd rhs(unpinned_count);
        for (Eigen::Index i = 0; i < unpinned_count; ++i) {
            rhs[i] = -divergence[unpinned[i]];
        }
        const Eigen::SimplicialLDLT<Eigen::SparseMatrix<f64>> poisson_solver(
            submatrix(laplacian, distance_index, unpinned_count));
        if (poisson_solver.info() != Eigen::Success) {
            return Err(std::string("distance Poisson matrix is not positive definite"));
        }
        const Eigen::VectorXd solved = poisson_solver.solve(rhs);
        for (Eigen::Index i = 0; i < unpinned_count; ++i) {
            phi[unpinned[i]] = solved[i];
        }
    }

    std::vector<f64> offset(vertices, std::numeric_limits<f64>::infinity());
    for (u32 source : sources) {
        offset[component[source]] = std::min(offset[component[source]], phi[source]);
    }
    auto written = mesh.attributes().writable<f32>(writes().front());
    if (!written) {
        return Err(std::move(written).unwrap_err());
    }
    std::vector<f32> &distance = written.unwrap().get();
    for (u32 vertex = 0; vertex < vertices; ++vertex) {
        const f64 shift = offset[component[vertex]];
        distance[vertex] =
            std::isinf(shift) ? std::numeric_limits<f32>::infinity() : static_cast<f32>(phi[vertex] - shift);
    }
    return Ok(unit);
}

} // namespace vernon::geometry
