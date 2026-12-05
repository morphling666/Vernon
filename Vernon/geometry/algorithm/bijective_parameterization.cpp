#include "bijective_parameterization.h"

#include "utils/option.hpp"

#include <CDT.h>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/SparseCholesky>
#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <map>
#include <numeric>
#include <set>

namespace vernon::geometry {

namespace {

using Vector6d = Eigen::Matrix<f64, 6, 1>;
using Matrix6d = Eigen::Matrix<f64, 6, 6>;
using Triangle = std::array<u32, 3>;

constexpr f64 infinity = std::numeric_limits<f64>::infinity();
constexpr f64 armijo_slope = 0.2;
constexpr f64 step_safety = 0.95;
constexpr f64 convergence_rate = 1e-5;
/// Progressive references are used while the mesh energy still drops by at least this rate per iteration.
constexpr f64 progressive_rate = 1e-2;
/// Distortion bound of the progressive references (Liu et al. 2018).
constexpr f64 progressive_bound = 250.0;
constexpr f64 frame_scale = 1.05;
constexpr f64 barrier_scale = 1e-8;

std::string text(u64 value) { return std::to_string(value); }

/// Boundary loops in half-edge order (ccw around the chart, so cw around holes), the outer loop first.
struct ChartTopology {
    std::vector<std::vector<u32>> loops;
};

Result<ChartTopology, std::string> analyzeChart(const ParameterizationChart &chart) {
    const usize vertices = chart.positions.size();
    if (chart.triangles.empty()) {
        return Err(std::string("the chart has no triangles"));
    }
    std::set<std::pair<u32, u32>> half_edges;
    std::vector<u32> parent(vertices);
    std::iota(parent.begin(), parent.end(), 0U);
    auto find = [&parent](u32 vertex) {
        while (parent[vertex] != vertex) {
            parent[vertex] = parent[parent[vertex]];
            vertex = parent[vertex];
        }
        return vertex;
    };
    std::vector<bool> used(vertices, false);
    for (usize t = 0; t < chart.triangles.size(); ++t) {
        const Triangle &triangle = chart.triangles[t];
        for (usize c = 0; c < 3; ++c) {
            const u32 from = triangle[c];
            const u32 to = triangle[(c + 1) % 3];
            if (from >= vertices || to >= vertices || from == to) {
                return Err("triangle " + text(t) + " has invalid or repeated vertices");
            }
            if (!half_edges.emplace(from, to).second) {
                return Err(
                    "edge " + text(from) + "-" + text(to) +
                    " is used twice in the same direction: the chart is non-manifold or inconsistently oriented");
            }
            used[from] = true;
            parent[find(from)] = find(to);
        }
    }
    for (u32 vertex = 0; vertex < vertices; ++vertex) {
        if (!used[vertex]) {
            return Err("vertex " + text(vertex) + " belongs to no triangle");
        }
        if (find(vertex) != find(0)) {
            return Err(std::string("the chart is not connected"));
        }
    }

    std::map<u32, u32> boundary_next;
    for (const auto &[from, to] : half_edges) {
        if (half_edges.count({to, from}) != 0) {
            continue;
        }
        if (!boundary_next.emplace(from, to).second) {
            return Err("boundary vertex " + text(from) + " joins two boundary loops (a bowtie vertex)");
        }
    }
    if (boundary_next.empty()) {
        return Err(std::string("the chart is closed; it must be cut open before parameterization"));
    }

    ChartTopology topology;
    std::set<u32> visited;
    for (const auto &[start, unused] : boundary_next) {
        if (visited.count(start) != 0) {
            continue;
        }
        std::vector<u32> loop;
        for (u32 vertex = start; visited.insert(vertex).second; vertex = boundary_next.at(vertex)) {
            loop.push_back(vertex);
        }
        topology.loops.push_back(std::move(loop));
    }

    const usize edges = (half_edges.size() + boundary_next.size()) / 2;
    const auto euler = static_cast<i64>(vertices) - static_cast<i64>(edges) + static_cast<i64>(chart.triangles.size());
    if (euler != 2 - static_cast<i64>(topology.loops.size())) {
        return Err("the chart is not a disk with holes: Euler characteristic " + std::to_string(euler) + " with " +
                   text(topology.loops.size()) + " boundary loops");
    }

    auto perimeter = [&chart](const std::vector<u32> &loop) {
        f64 length = 0.0;
        for (usize i = 0; i < loop.size(); ++i) {
            length += (chart.positions[loop[(i + 1) % loop.size()]] - chart.positions[loop[i]]).norm();
        }
        return length;
    };
    auto outer = std::max_element(topology.loops.begin(), topology.loops.end(),
                                  [&](const auto &a, const auto &b) { return perimeter(a) < perimeter(b); });
    std::iter_swap(topology.loops.begin(), outer);
    return Ok(std::move(topology));
}

/// Uniform-weight Tutte embedding with the outer loop on a circle of the given radius by arc length; each hole is
/// filled by one virtual vertex joined to its loop, so the embedding of the filled disk is valid (Floater 1997).
Result<std::vector<Eigen::Vector2d>, std::string> tutteEmbedding(const ParameterizationChart &chart,
                                                                 const ChartTopology &topology, f64 radius) {
    const usize vertices = chart.positions.size();
    const usize total = vertices + topology.loops.size() - 1;
    std::vector<std::set<u32>> neighbors(total);
    for (const Triangle &triangle : chart.triangles) {
        for (usize c = 0; c < 3; ++c) {
            neighbors[triangle[c]].insert(triangle[(c + 1) % 3]);
            neighbors[triangle[(c + 1) % 3]].insert(triangle[c]);
        }
    }
    for (usize hole = 1; hole < topology.loops.size(); ++hole) {
        const auto center = static_cast<u32>(vertices + hole - 1);
        for (u32 vertex : topology.loops[hole]) {
            neighbors[center].insert(vertex);
            neighbors[vertex].insert(center);
        }
    }

    std::vector<Eigen::Vector2d> uv(total, Eigen::Vector2d::Zero());
    std::vector<bool> fixed(total, false);
    const std::vector<u32> &outer = topology.loops.front();
    f64 perimeter = 0.0;
    std::vector<f64> arc(outer.size(), 0.0);
    for (usize i = 0; i < outer.size(); ++i) {
        arc[i] = perimeter;
        perimeter += (chart.positions[outer[(i + 1) % outer.size()]] - chart.positions[outer[i]]).norm();
    }
    for (usize i = 0; i < outer.size(); ++i) {
        const f64 angle = 2.0 * EIGEN_PI * arc[i] / perimeter;
        uv[outer[i]] = radius * Eigen::Vector2d(std::cos(angle), std::sin(angle));
        fixed[outer[i]] = true;
    }

    std::vector<Eigen::Index> unknown(total, -1);
    Eigen::Index unknowns = 0;
    for (usize vertex = 0; vertex < total; ++vertex) {
        if (!fixed[vertex]) {
            unknown[vertex] = unknowns++;
        }
    }
    if (unknowns > 0) {
        std::vector<Eigen::Triplet<f64>> entries;
        Eigen::MatrixXd rhs = Eigen::MatrixXd::Zero(unknowns, 2);
        for (usize vertex = 0; vertex < total; ++vertex) {
            if (fixed[vertex]) {
                continue;
            }
            const Eigen::Index row = unknown[vertex];
            entries.emplace_back(row, row, static_cast<f64>(neighbors[vertex].size()));
            for (u32 neighbor : neighbors[vertex]) {
                if (fixed[neighbor]) {
                    rhs.row(row) += uv[neighbor].transpose();
                } else {
                    entries.emplace_back(row, unknown[neighbor], -1.0);
                }
            }
        }
        Eigen::SparseMatrix<f64> laplacian(unknowns, unknowns);
        laplacian.setFromTriplets(entries.begin(), entries.end());
        Eigen::SimplicialLDLT<Eigen::SparseMatrix<f64>> solver(laplacian);
        if (solver.info() != Eigen::Success) {
            return Err(std::string("the Tutte system is singular"));
        }
        const Eigen::MatrixXd solved = solver.solve(rhs);
        for (usize vertex = 0; vertex < total; ++vertex) {
            if (!fixed[vertex]) {
                uv[vertex] = solved.row(unknown[vertex]).transpose();
            }
        }
    }
    uv.resize(vertices);
    return Ok(std::move(uv));
}

/// P with J = [uv1 - uv0, uv2 - uv0] * P for a reference triangle (0, 0), (x1, 0), (x2, y2).
Eigen::Matrix2d referenceInverse(f64 x1, f64 x2, f64 y2) {
    Eigen::Matrix2d reference;
    reference << 1.0 / x1, -x2 / (x1 * y2), 0.0, 1.0 / y2;
    return reference;
}

Option<Eigen::Matrix2d> surfaceReference(const Eigen::Vector3d &a, const Eigen::Vector3d &b, const Eigen::Vector3d &c) {
    const Eigen::Vector3d e1 = b - a;
    const Eigen::Vector3d e2 = c - a;
    const f64 x1 = e1.norm();
    if (x1 == 0.0) {
        return none;
    }
    const f64 y2 = e1.cross(e2).norm() / x1;
    if (!(y2 > 0.0)) {
        return none;
    }
    return referenceInverse(x1, e1.dot(e2) / x1, y2);
}

Eigen::Matrix2d edgeMatrix(const std::vector<Eigen::Vector2d> &uv, const Triangle &triangle) {
    Eigen::Matrix2d edges;
    edges.col(0) = uv[triangle[1]] - uv[triangle[0]];
    edges.col(1) = uv[triangle[2]] - uv[triangle[0]];
    return edges;
}

/// sigma0^2 + sigma1^2 + sigma0^-2 + sigma1^-2 = |J|^2 (1 + det(J)^-2); infinite once the triangle flips.
f64 symmetricDirichlet(const Eigen::Matrix2d &jacobian) {
    const f64 det = jacobian.determinant();
    if (!(det > 0.0)) {
        return infinity;
    }
    return jacobian.squaredNorm() * (1.0 + (1.0 / (det * det)));
}

struct Terms {
    Vector6d gradient;
    Matrix6d hessian;
};

/// Gradient and composite majorization proxy Hessian (Shtengel et al. 2017, positive semidefinite by construction)
/// of weight * symmetricDirichlet over (u0, u1, u2, v0, v1, v2), through the signed singular values
/// sigma0 = |alpha| / 2 + |beta| / 2 and sigma1 = |alpha| / 2 - |beta| / 2 of the conformal and anticonformal parts.
Terms symmetricDirichletTerms(const Eigen::Matrix2d &reference, const Eigen::Matrix2d &edges, f64 weight) {
    const Eigen::Matrix2d j = edges * reference;
    const Eigen::Vector3d along_first(-(reference(0, 0) + reference(1, 0)), reference(0, 0), reference(1, 0));
    const Eigen::Vector3d along_second(-(reference(0, 1) + reference(1, 1)), reference(0, 1), reference(1, 1));
    Vector6d dj00;
    Vector6d dj01;
    Vector6d dj10;
    Vector6d dj11;
    dj00 << along_first, Eigen::Vector3d::Zero();
    dj01 << along_second, Eigen::Vector3d::Zero();
    dj10 << Eigen::Vector3d::Zero(), along_first;
    dj11 << Eigen::Vector3d::Zero(), along_second;
    Eigen::Matrix<f64, 2, 6> d_alpha;
    Eigen::Matrix<f64, 2, 6> d_beta;
    d_alpha << (dj00 + dj11).transpose(), (dj10 - dj01).transpose();
    d_beta << (dj00 - dj11).transpose(), (dj10 + dj01).transpose();
    const Eigen::Vector2d alpha(j(0, 0) + j(1, 1), j(1, 0) - j(0, 1));
    const Eigen::Vector2d beta(j(0, 0) - j(1, 1), j(1, 0) + j(0, 1));
    const f64 alpha_norm = 0.5 * alpha.norm();
    const f64 beta_norm = 0.5 * beta.norm() < 1e-30 ? 1e-10 : 0.5 * beta.norm();
    const Vector6d alpha_pull = d_alpha.transpose() * alpha;
    const Vector6d beta_pull = d_beta.transpose() * beta;
    const Vector6d grad_alpha = (0.25 / alpha_norm) * alpha_pull;
    const Vector6d grad_beta = (0.25 / beta_norm) * beta_pull;

    auto slope = [](f64 sigma) { return (2.0 * sigma) - (2.0 / (sigma * sigma * sigma)); };
    auto curvature = [](f64 sigma) { return 2.0 + (6.0 / (sigma * sigma * sigma * sigma)); };
    const f64 sigma0 = alpha_norm + beta_norm;
    const f64 sigma1 = alpha_norm - beta_norm;
    const Vector6d grad0 = grad_alpha + grad_beta;
    const Vector6d grad1 = grad_alpha - grad_beta;

    Terms terms;
    terms.gradient = weight * ((slope(sigma0) * grad0) + (slope(sigma1) * grad1));
    terms.hessian =
        weight * ((curvature(sigma0) * grad0 * grad0.transpose()) + (curvature(sigma1) * grad1 * grad1.transpose()));
    const f64 alpha_weight = weight * (slope(sigma0) + slope(sigma1));
    if (alpha_weight >= 0.0) {
        terms.hessian += alpha_weight * (((0.25 / alpha_norm) * d_alpha.transpose() * d_alpha) -
                                         (alpha_pull * alpha_pull.transpose() / (16.0 * std::pow(alpha_norm, 3))));
    }
    const f64 beta_weight = weight * (slope(sigma0) - slope(sigma1));
    terms.hessian += beta_weight * (((0.25 / beta_norm) * d_beta.transpose() * d_beta) -
                                    (beta_pull * beta_pull.transpose() / (16.0 * std::pow(beta_norm, 3))));
    return terms;
}

/// Positive roots of a t^2 + b t + c in increasing order.
std::vector<f64> positiveRoots(f64 a, f64 b, f64 c) {
    std::vector<f64> roots;
    if (a == 0.0) {
        if (b != 0.0) {
            roots.push_back(-c / b);
        }
    } else {
        const f64 discriminant = (b * b) - (4.0 * a * c);
        if (discriminant < 0.0) {
            return {};
        }
        const f64 q = -0.5 * (b + std::copysign(std::sqrt(discriminant), b));
        roots.push_back(q / a);
        if (q != 0.0) {
            roots.push_back(c / q);
        }
    }
    roots.erase(std::remove_if(roots.begin(), roots.end(), [](f64 t) { return !(t > 0.0); }), roots.end());
    std::sort(roots.begin(), roots.end());
    return roots;
}

f64 cross(const Eigen::Vector2d &a, const Eigen::Vector2d &b) { return (a.x() * b.y()) - (a.y() * b.x()); }

/// Optimization state of one chart in units where the surface area is 1. Variables are the uv of the chart vertices
/// followed by the shell's frame vertices; vertex k has its u at row k and its v at row k + vertex count.
class ShellOptimizer {
public:
    Result<Unit, std::string> setup(const ParameterizationChart &chart, const ChartTopology &topology,
                                    std::vector<Eigen::Vector2d> uv);
    void optimize(u32 max_iterations);
    std::vector<Eigen::Vector2d> chartUvs() const {
        return {uv_.begin(), uv_.begin() + static_cast<std::ptrdiff_t>(chart_vertices_)};
    }

private:
    f64 meshEnergy(const std::vector<Eigen::Vector2d> &uv, const std::vector<Eigen::Matrix2d> &references) const;
    f64 totalEnergy(const std::vector<Eigen::Vector2d> &uv, const std::vector<Eigen::Matrix2d> &references) const;
    f64 barrierEnergy(const std::vector<Eigen::Vector2d> &uv) const;
    void addBarrierTerms(Eigen::VectorXd &gradient, std::vector<Eigen::Triplet<f64>> &entries) const;
    std::vector<Eigen::Matrix2d> progressiveReferences() const;
    f64 maxStep(const std::vector<Eigen::Vector2d> &direction) const;
    u32 frameVertex(usize i) const { return static_cast<u32>(chart_vertices_ + (i % frame_count_)); }

    usize chart_vertices_{0};
    usize frame_count_{0};
    std::vector<Eigen::Vector2d> uv_;
    std::vector<Triangle> mesh_triangles_;
    std::vector<f64> mesh_weights_;
    std::vector<Eigen::Matrix2d> mesh_references_;
    std::vector<Triangle> shell_triangles_;
    std::vector<Eigen::Matrix2d> shell_references_;
    f64 shell_weight_{0.0};
    f64 barrier_distance_{0.0};
};

Result<Unit, std::string> ShellOptimizer::setup(const ParameterizationChart &chart, const ChartTopology &topology,
                                                std::vector<Eigen::Vector2d> uv) {
    chart_vertices_ = uv.size();
    uv_ = std::move(uv);
    mesh_triangles_ = chart.triangles;
    for (usize t = 0; t < chart.triangles.size(); ++t) {
        const Triangle &triangle = chart.triangles[t];
        const Eigen::Vector3d &a = chart.positions[triangle[0]];
        const Eigen::Vector3d &b = chart.positions[triangle[1]];
        const Eigen::Vector3d &c = chart.positions[triangle[2]];
        auto reference = surfaceReference(a, b, c);
        if (!reference) {
            return Err("triangle " + text(t) + " has zero area");
        }
        mesh_references_.push_back(reference.unwrap());
        mesh_weights_.push_back(0.5 * (b - a).cross(c - a).norm());
    }

    // The frame is a circle slightly larger than the Tutte circle; its points and the chart's boundary loops are
    // the shell's only vertices. Steiner points are not added: CDT refinement would split the constrained edges.
    usize boundary_vertices = 0;
    f64 radius = 0.0;
    for (const auto &loop : topology.loops) {
        boundary_vertices += loop.size();
    }
    for (u32 vertex : topology.loops.front()) {
        radius = std::max(radius, uv_[vertex].norm());
    }
    frame_count_ = std::clamp<usize>(boundary_vertices / 10, 11, 200);
    for (usize i = 0; i < frame_count_; ++i) {
        const f64 angle = 2.0 * EIGEN_PI * static_cast<f64>(i) / static_cast<f64>(frame_count_);
        uv_.emplace_back(frame_scale * radius * Eigen::Vector2d(std::cos(angle), std::sin(angle)));
    }
    barrier_distance_ = (uv_[frameVertex(1)] - uv_[frameVertex(0)]).norm() / 4.0;

    std::vector<u32> shell_vertex;
    std::vector<CDT::V2d<f64>> points;
    std::vector<CDT::Edge> constraints;
    auto addLoop = [&](const std::vector<u32> &loop) {
        const auto first = static_cast<CDT::VertInd>(points.size());
        for (usize i = 0; i < loop.size(); ++i) {
            shell_vertex.push_back(loop[i]);
            points.push_back(CDT::V2d<f64>(uv_[loop[i]].x(), uv_[loop[i]].y()));
            constraints.emplace_back(first + static_cast<CDT::VertInd>(i),
                                     first + static_cast<CDT::VertInd>((i + 1) % loop.size()));
        }
    };
    for (const auto &loop : topology.loops) {
        addLoop(loop);
    }
    std::vector<u32> frame(frame_count_);
    for (usize i = 0; i < frame_count_; ++i) {
        frame[i] = frameVertex(i);
    }
    addLoop(frame);

    // Even-odd depth from the outside: the ring between frame and outer loop is kept, the chart is erased and the
    // chart's holes are kept, so the shell also keeps the chart from folding into its own holes.
    CDT::Triangulation<f64> cdt;
    try {
        cdt.insertVertices(points);
        cdt.insertEdges(constraints);
        cdt.eraseOuterTrianglesAndHoles();
    } catch (const std::exception &error) {
        return Err(std::string("shell triangulation failed: ") + error.what());
    }
    if (cdt.vertices.size() != points.size()) {
        return Err(std::string("shell triangulation changed the boundary vertices"));
    }

    f64 min_edge = infinity;
    for (const auto &loop : topology.loops) {
        for (usize i = 0; i < loop.size(); ++i) {
            min_edge = std::min(min_edge, (uv_[loop[(i + 1) % loop.size()]] - uv_[loop[i]]).squaredNorm());
        }
    }
    // Shell triangles with near-zero area would make J explode; they get an equilateral reference instead.
    const f64 tiny_area = min_edge / 4.0;
    const f64 side = std::sqrt(2.0 * tiny_area / std::sqrt(3.0));
    const Eigen::Matrix2d equilateral = referenceInverse(side, side / 2.0, side * std::sqrt(3.0) / 2.0);
    for (const CDT::Triangle &cdt_triangle : cdt.triangles) {
        const Triangle triangle{shell_vertex[cdt_triangle.vertices[0]], shell_vertex[cdt_triangle.vertices[1]],
                                shell_vertex[cdt_triangle.vertices[2]]};
        const Eigen::Matrix2d edges = edgeMatrix(uv_, triangle);
        const f64 area = 0.5 * edges.determinant();
        if (!(area > 0.0)) {
            return Err(std::string("shell triangulation produced a degenerate or clockwise triangle"));
        }
        shell_triangles_.push_back(triangle);
        shell_references_.push_back(area <= tiny_area ? equilateral : Eigen::Matrix2d(edges.inverse()));
    }
    if (shell_triangles_.empty()) {
        return Err(std::string("shell triangulation is empty"));
    }
    shell_weight_ = meshEnergy(uv_, mesh_references_) / static_cast<f64>(shell_triangles_.size()) / 1000.0;
    return Ok(unit);
}

f64 ShellOptimizer::meshEnergy(const std::vector<Eigen::Vector2d> &uv,
                               const std::vector<Eigen::Matrix2d> &references) const {
    f64 energy = 0.0;
    for (usize t = 0; t < mesh_triangles_.size(); ++t) {
        energy += mesh_weights_[t] * symmetricDirichlet(edgeMatrix(uv, mesh_triangles_[t]) * references[t]);
    }
    return energy;
}

f64 ShellOptimizer::totalEnergy(const std::vector<Eigen::Vector2d> &uv,
                                const std::vector<Eigen::Matrix2d> &references) const {
    f64 energy = meshEnergy(uv, references);
    for (usize t = 0; t < shell_triangles_.size(); ++t) {
        energy += shell_weight_ * symmetricDirichlet(edgeMatrix(uv, shell_triangles_[t]) * shell_references_[t]);
    }
    return energy + barrierEnergy(uv);
}

// The barrier keeps each frame vertex p away from every frame edge (s, e) through
// dis = |p - s| + |p - e| - |s - e|, active below the barrier distance with energy coef (distance / dis - 1)^2.
f64 ShellOptimizer::barrierEnergy(const std::vector<Eigen::Vector2d> &uv) const {
    f64 energy = 0.0;
    for (usize edge = 0; edge < frame_count_; ++edge) {
        const Eigen::Vector2d &s = uv[frameVertex(edge)];
        const Eigen::Vector2d &e = uv[frameVertex(edge + 1)];
        for (usize other = 0; other < frame_count_; ++other) {
            if (other == edge || other == (edge + 1) % frame_count_) {
                continue;
            }
            const Eigen::Vector2d &p = uv[frameVertex(other)];
            const f64 dis = (p - s).norm() + (p - e).norm() - (s - e).norm();
            if (!(dis > 0.0)) {
                return infinity;
            }
            if (dis < barrier_distance_) {
                energy += barrier_scale * std::pow((barrier_distance_ / dis) - 1.0, 2);
            }
        }
    }
    return energy;
}

void ShellOptimizer::addBarrierTerms(Eigen::VectorXd &gradient, std::vector<Eigen::Triplet<f64>> &entries) const {
    const auto vertices = static_cast<Eigen::Index>(uv_.size());
    const f64 delta = barrier_distance_;
    for (usize edge = 0; edge < frame_count_; ++edge) {
        const std::array<u32, 2> segment{frameVertex(edge), frameVertex(edge + 1)};
        const Eigen::Vector2d &s = uv_[segment[0]];
        const Eigen::Vector2d &e = uv_[segment[1]];
        for (usize other = 0; other < frame_count_; ++other) {
            if (other == edge || other == (edge + 1) % frame_count_) {
                continue;
            }
            const u32 point = frameVertex(other);
            const Eigen::Vector2d &p = uv_[point];
            const f64 to_s = (p - s).norm();
            const f64 to_e = (p - e).norm();
            const f64 length = (s - e).norm();
            const f64 dis = to_s + to_e - length;
            if (dis >= delta) {
                continue;
            }
            // Variables (p, s, e), 2 each.
            Vector6d grad_dis;
            grad_dis << ((p - s) / to_s) + ((p - e) / to_e), ((s - p) / to_s) - ((s - e) / length),
                ((e - p) / to_e) - ((e - s) / length);
            const f64 first = 2.0 * barrier_scale * delta * (dis - delta) / std::pow(dis, 3);
            const f64 second = 2.0 * barrier_scale * delta * ((3.0 * delta) - (2.0 * dis)) / std::pow(dis, 4);
            // Only the -|s - e| part of dis has a Hessian that becomes positive semidefinite under the negative
            // first derivative; the Hessians of |p - s| and |p - e| would not, so they are left out of the proxy.
            const Eigen::Vector2d along = (s - e) / length;
            const Eigen::Matrix2d norm_hessian = (Eigen::Matrix2d::Identity() - (along * along.transpose())) / length;
            Matrix6d hessian = second * grad_dis * grad_dis.transpose();
            hessian.block<2, 2>(2, 2) -= first * norm_hessian;
            hessian.block<2, 2>(4, 4) -= first * norm_hessian;
            hessian.block<2, 2>(2, 4) += first * norm_hessian;
            hessian.block<2, 2>(4, 2) += first * norm_hessian;

            const std::array<u32, 3> owners{point, segment[0], segment[1]};
            std::array<Eigen::Index, 6> rows{};
            for (usize k = 0; k < 3; ++k) {
                rows[2 * k] = owners[k];
                rows[(2 * k) + 1] = owners[k] + vertices;
            }
            for (usize a = 0; a < 6; ++a) {
                gradient[rows[a]] += first * grad_dis[static_cast<Eigen::Index>(a)];
                for (usize b = 0; b < 6; ++b) {
                    entries.emplace_back(rows[a], rows[b],
                                         hessian(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(b)));
                }
            }
        }
    }
}

// Liu et al. 2018: with the singular value decomposition J = U S V^T, the reference P V S^(t - 1) V^T maps the current
// uv triangle to singular values S^t. The largest t keeping every triangle's distortion at or below the bound is
// shared by all triangles.
std::vector<Eigen::Matrix2d> ShellOptimizer::progressiveReferences() const {
    std::vector<Eigen::Vector2d> sigmas(mesh_triangles_.size());
    std::vector<Eigen::Matrix2d> bases(mesh_triangles_.size());
    f64 exponent = 1.0;
    for (usize t = 0; t < mesh_triangles_.size(); ++t) {
        const Eigen::Matrix2d j = edgeMatrix(uv_, mesh_triangles_[t]) * mesh_references_[t];
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2d> eigen(j.transpose() * j);
        sigmas[t] = eigen.eigenvalues().cwiseSqrt();
        bases[t] = eigen.eigenvectors();
        auto excess = [&sigma = sigmas[t]](f64 s) {
            return std::pow(sigma[0], 2 * s) + std::pow(sigma[0], -2 * s) + std::pow(sigma[1], 2 * s) +
                   std::pow(sigma[1], -2 * s) - progressive_bound;
        };
        if (excess(1.0) <= 0.0) {
            continue;
        }
        // excess is convex and increasing for s > 0 with excess(0) < 0, so Newton from s = 1 decreases monotonically
        // onto the root.
        f64 s = 1.0;
        for (u32 iteration = 0; iteration < 50; ++iteration) {
            f64 derivative = 0.0;
            for (Eigen::Index i = 0; i < 2; ++i) {
                derivative +=
                    2.0 * std::log(sigmas[t][i]) * (std::pow(sigmas[t][i], 2 * s) - std::pow(sigmas[t][i], -2 * s));
            }
            const f64 next = s - (excess(s) / derivative);
            if (!(std::abs(next - s) > 1e-12)) {
                s = next;
                break;
            }
            s = next;
        }
        exponent = std::min(exponent, s);
    }
    if (exponent >= 0.999) {
        return mesh_references_;
    }
    std::vector<Eigen::Matrix2d> references(mesh_triangles_.size());
    for (usize t = 0; t < mesh_triangles_.size(); ++t) {
        const Eigen::Vector2d scale = sigmas[t].array().pow(exponent - 1.0).matrix();
        references[t] = mesh_references_[t] * bases[t] * scale.asDiagonal() * bases[t].transpose();
    }
    return references;
}

// The first time any mesh or shell triangle degenerates along the direction, and the first time a frame vertex
// crosses a frame edge; the line search starts below both so the iterate stays bijective.
f64 ShellOptimizer::maxStep(const std::vector<Eigen::Vector2d> &direction) const {
    f64 step = infinity;
    auto triangleStep = [&](const Triangle &triangle) {
        const Eigen::Matrix2d q = edgeMatrix(uv_, triangle);
        const Eigen::Matrix2d d = edgeMatrix(direction, triangle);
        const std::vector<f64> roots = positiveRoots(
            d.determinant(), (q(0, 0) * d(1, 1)) + (d(0, 0) * q(1, 1)) - (q(0, 1) * d(1, 0)) - (d(0, 1) * q(1, 0)),
            q.determinant());
        if (!roots.empty()) {
            step = std::min(step, roots.front());
        }
    };
    for (const Triangle &triangle : mesh_triangles_) {
        triangleStep(triangle);
    }
    for (const Triangle &triangle : shell_triangles_) {
        triangleStep(triangle);
    }
    for (usize edge = 0; edge < frame_count_; ++edge) {
        const u32 s = frameVertex(edge);
        const u32 e = frameVertex(edge + 1);
        for (usize other = 0; other < frame_count_; ++other) {
            if (other == edge || other == (edge + 1) % frame_count_) {
                continue;
            }
            const u32 p = frameVertex(other);
            const Eigen::Vector2d along = uv_[e] - uv_[s];
            const Eigen::Vector2d offset = uv_[p] - uv_[s];
            const Eigen::Vector2d along_rate = direction[e] - direction[s];
            const Eigen::Vector2d offset_rate = direction[p] - direction[s];
            for (f64 t : positiveRoots(cross(along_rate, offset_rate),
                                       cross(along, offset_rate) + cross(along_rate, offset), cross(along, offset))) {
                const Eigen::Vector2d at_along = along + (t * along_rate);
                const f64 projection = at_along.dot(offset + (t * offset_rate)) / at_along.squaredNorm();
                if (projection >= 0.0 && projection <= 1.0) {
                    step = std::min(step, t);
                    break;
                }
            }
        }
    }
    return step;
}

void ShellOptimizer::optimize(u32 max_iterations) {
    const usize vertices = uv_.size();
    const auto rows = static_cast<Eigen::Index>(2 * vertices);
    f64 previous = meshEnergy(uv_, mesh_references_);
    bool first_phase = true;
    bool progressive = true;
    Eigen::SimplicialLDLT<Eigen::SparseMatrix<f64>> solver;
    for (u32 iteration = 0; iteration < max_iterations; ++iteration) {
        const std::vector<Eigen::Matrix2d> references = progressive ? progressiveReferences() : mesh_references_;

        Eigen::VectorXd gradient = Eigen::VectorXd::Zero(rows);
        std::vector<Eigen::Triplet<f64>> entries;
        auto addTriangle = [&](const Triangle &triangle, const Eigen::Matrix2d &reference, f64 weight) {
            const Terms terms = symmetricDirichletTerms(reference, edgeMatrix(uv_, triangle), weight);
            std::array<Eigen::Index, 6> index{};
            for (usize c = 0; c < 3; ++c) {
                index[c] = triangle[c];
                index[c + 3] = static_cast<Eigen::Index>(triangle[c] + vertices);
            }
            for (usize a = 0; a < 6; ++a) {
                gradient[index[a]] += terms.gradient[static_cast<Eigen::Index>(a)];
                for (usize b = 0; b < 6; ++b) {
                    entries.emplace_back(index[a], index[b],
                                         terms.hessian(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(b)));
                }
            }
        };
        for (usize t = 0; t < mesh_triangles_.size(); ++t) {
            addTriangle(mesh_triangles_[t], references[t], mesh_weights_[t]);
        }
        for (usize t = 0; t < shell_triangles_.size(); ++t) {
            addTriangle(shell_triangles_[t], shell_references_[t], shell_weight_);
        }
        addBarrierTerms(gradient, entries);
        // The energy is invariant under translation; anchoring vertex 0 makes the proxy Hessian definite.
        entries.emplace_back(0, 0, 1.0);
        entries.emplace_back(static_cast<Eigen::Index>(vertices), static_cast<Eigen::Index>(vertices), 1.0);
        Eigen::SparseMatrix<f64> hessian(rows, rows);
        hessian.setFromTriplets(entries.begin(), entries.end());
        solver.compute(hessian);
        if (solver.info() != Eigen::Success) {
            return;
        }
        const Eigen::VectorXd step_vector = solver.solve(-gradient);
        std::vector<Eigen::Vector2d> direction(vertices);
        for (usize v = 0; v < vertices; ++v) {
            direction[v] = {step_vector[static_cast<Eigen::Index>(v)],
                            step_vector[static_cast<Eigen::Index>(v + vertices)]};
        }
        const f64 slope = gradient.dot(step_vector);
        if (!(slope < 0.0)) {
            return;
        }

        const f64 energy = totalEnergy(uv_, references);
        f64 step = std::min(1.0, step_safety * maxStep(direction));
        std::vector<Eigen::Vector2d> candidate(vertices);
        while (true) {
            for (usize v = 0; v < vertices; ++v) {
                candidate[v] = uv_[v] + (step * direction[v]);
            }
            if (totalEnergy(candidate, references) <= energy + (armijo_slope * step * slope)) {
                break;
            }
            step *= 0.5;
            if (step < 1e-20) {
                return;
            }
        }
        uv_.swap(candidate);

        const f64 current = meshEnergy(uv_, mesh_references_);
        const f64 rate = std::abs(previous - current) / previous;
        previous = current;
        if (rate < convergence_rate) {
            return;
        }
        // Su et al. 2020: a stiff shell while the mesh energy drops fast, then a soft one so it barely constrains
        // the boundary.
        first_phase = first_phase && rate > 1e-3;
        shell_weight_ = (first_phase ? current / 1000.0 : 4.0 / 1e5) / static_cast<f64>(shell_triangles_.size());
        progressive = rate >= progressive_rate;
    }
}

} // namespace

Result<std::vector<Eigen::Vector2d>, std::string>
parameterizeBijective(const ParameterizationChart &chart, const BijectiveParameterizationOptions &options) {
    auto topology = analyzeChart(chart);
    if (!topology) {
        return Err(std::move(topology).unwrap_err());
    }
    f64 area = 0.0;
    for (const Triangle &triangle : chart.triangles) {
        area += 0.5 * (chart.positions[triangle[1]] - chart.positions[triangle[0]])
                          .cross(chart.positions[triangle[2]] - chart.positions[triangle[0]])
                          .norm();
    }
    if (!(area > 0.0) || !std::isfinite(area)) {
        return Err(std::string("the chart has no surface area"));
    }
    // Work at unit surface area so the shell and barrier constants are scale-free.
    const f64 scale = 1.0 / std::sqrt(area);
    ParameterizationChart unit_chart{chart.positions, chart.triangles};
    for (Eigen::Vector3d &position : unit_chart.positions) {
        position *= scale;
    }

    auto tutte = tutteEmbedding(unit_chart, topology.unwrap(), std::sqrt(1.0 / EIGEN_PI));
    if (!tutte) {
        return Err(std::move(tutte).unwrap_err());
    }
    std::vector<Eigen::Vector2d> uv = std::move(tutte).unwrap();
    if (options.max_iterations > 0) {
        ShellOptimizer optimizer;
        auto ready = optimizer.setup(unit_chart, topology.unwrap(), std::move(uv));
        if (!ready) {
            return Err(std::move(ready).unwrap_err());
        }
        optimizer.optimize(options.max_iterations);
        uv = optimizer.chartUvs();
    }
    for (Eigen::Vector2d &coordinate : uv) {
        coordinate /= scale;
    }
    return Ok(std::move(uv));
}

f64 symmetricDirichletDistortion(const ParameterizationChart &chart, const std::vector<Eigen::Vector2d> &uvs) {
    f64 energy = 0.0;
    f64 area = 0.0;
    for (const Triangle &triangle : chart.triangles) {
        const Eigen::Vector3d &a = chart.positions[triangle[0]];
        const Eigen::Vector3d &b = chart.positions[triangle[1]];
        const Eigen::Vector3d &c = chart.positions[triangle[2]];
        auto reference = surfaceReference(a, b, c);
        if (!reference) {
            return infinity;
        }
        const f64 weight = 0.5 * (b - a).cross(c - a).norm();
        energy += weight * symmetricDirichlet(edgeMatrix(uvs, triangle) * reference.unwrap());
        area += weight;
    }
    return energy / area;
}

} // namespace vernon::geometry
