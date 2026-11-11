#ifndef VERNON_GEOMETRY_CONVEX_COLLISION
#define VERNON_GEOMETRY_CONVEX_COLLISION

#include "geometry/collision/collision_result.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace vernon::geometry {

/// \brief Distance and penetration between convex sets, each given by
///   SupportPoint<double, DIM> support(const Eigen::Vector<double, DIM> &dir) const;
///   Option<Feature> feature(const std::array<u32, DIM> &vertices, usize count) const;
/// where `feature` names the smallest feature holding the given support vertices. GJK with the signed-volume distance
/// subalgorithm finds the distance; EPA finds the penetration once the sets overlap. See
/// specs/geometry/design.md, "Convex collision".
namespace convex_detail {

template <int DIM> using Vec = Eigen::Vector<double, DIM>;

inline constexpr int k_gjk_iterations = 64;
inline constexpr int k_epa_iterations = 128;
// relative to the size of the Minkowski difference
inline constexpr double k_overlap_tolerance = 1e-9;
inline constexpr double k_progress_tolerance = 1e-12;
inline constexpr double k_flat_tolerance = 1e-12;
inline constexpr double k_weight_epsilon = 1e-9;
// how far past the penetration depth A moves to clear B, relative to the size of the Minkowski difference
inline constexpr double k_clearance = 1e-3;

/// \brief a point of the Minkowski difference A - B with the support points of A and B it is
template <int DIM> struct MinkowskiPoint {
    Vec<DIM> w;
    Vec<DIM> a;
    Vec<DIM> b;
    Option<u32> vertex_a;
    Option<u32> vertex_b;
};

/// \brief the point nearest the origin of the hull of `count` points, as weights over the points it lies between
template <int DIM> struct Barycentric {
    std::array<int, DIM + 1> index{};
    std::array<double, DIM + 1> weight{};
    int size{0};
    Vec<DIM> point{Vec<DIM>::Zero()};
};

template <int DIM> using Points = std::array<Vec<DIM>, DIM + 1>;

inline double cross2(const Vec<2> &u, const Vec<2> &v) { return (u.x() * v.y()) - (u.y() * v.x()); }

template <int DIM> Barycentric<DIM> vertexOf(const Points<DIM> &w, int i) {
    Barycentric<DIM> result;
    result.size = 1;
    result.index[0] = i;
    result.weight[0] = 1;
    result.point = w[i];
    return result;
}

template <int DIM> const Barycentric<DIM> &nearer(const Barycentric<DIM> &x, const Barycentric<DIM> &y) {
    return y.point.squaredNorm() < x.point.squaredNorm() ? y : x;
}

template <int DIM> Barycentric<DIM> segment(const Points<DIM> &w, int i, int j) {
    const Vec<DIM> t = w[j] - w[i];
    const double tt = t.squaredNorm();
    const double u = tt > 0 ? -w[i].dot(t) / tt : 0;
    if (u <= 0) {
        return vertexOf<DIM>(w, i);
    }
    if (u >= 1) {
        return vertexOf<DIM>(w, j);
    }
    Barycentric<DIM> result;
    result.size = 2;
    result.index[0] = i;
    result.index[1] = j;
    result.weight[0] = 1 - u;
    result.weight[1] = u;
    result.point = w[i] + (u * t);
    return result;
}

/// \brief Signed areas of the sub-triangles that replace one vertex by the origin's projection give its weights. A
/// vertex with no positive weight faces the origin across the opposite edge, so only those edges can hold the nearest
/// point.
template <int DIM> Barycentric<DIM> triangle(const Points<DIM> &w, int i, int j, int k) {
    const Vec<DIM> e1 = w[j] - w[i];
    const Vec<DIM> e2 = w[k] - w[i];
    std::array<double, 3> lambda{};
    Vec<DIM> point = Vec<DIM>::Zero();
    bool flat = false;
    if constexpr (DIM == 2) {
        const double area = cross2(e1, e2);
        flat = area * area <= k_flat_tolerance * e1.squaredNorm() * e2.squaredNorm();
        if (!flat) {
            lambda = {cross2(w[j], w[k]) / area, cross2(w[k], w[i]) / area, cross2(w[i], w[j]) / area};
        }
    } else {
        const Vec<DIM> n = e1.cross(e2);
        const double nn = n.squaredNorm();
        flat = nn <= k_flat_tolerance * e1.squaredNorm() * e2.squaredNorm();
        if (!flat) {
            point = n * (w[i].dot(n) / nn);
            lambda = {(w[j] - point).cross(w[k] - point).dot(n) / nn, (w[k] - point).cross(w[i] - point).dot(n) / nn,
                      (w[i] - point).cross(w[j] - point).dot(n) / nn};
        }
    }
    if (flat) {
        return nearer<DIM>(nearer<DIM>(segment<DIM>(w, i, j), segment<DIM>(w, j, k)), segment<DIM>(w, k, i));
    }
    if (lambda[0] > 0 && lambda[1] > 0 && lambda[2] > 0) {
        Barycentric<DIM> result;
        result.size = 3;
        result.index = {i, j, k};
        result.weight = {lambda[0], lambda[1], lambda[2]};
        result.point = point;
        return result;
    }
    const std::array<std::array<int, 2>, 3> opposite{{{j, k}, {k, i}, {i, j}}};
    Option<Barycentric<DIM>> best;
    for (int m = 0; m < 3; ++m) {
        if (lambda[m] <= 0) {
            const Barycentric<DIM> candidate = segment<DIM>(w, opposite[m][0], opposite[m][1]);
            best = best ? nearer<DIM>(*best, candidate) : candidate;
        }
    }
    return *best;
}

inline double volume(const Vec<3> &a, const Vec<3> &b, const Vec<3> &c, const Vec<3> &d) {
    return (b - a).dot((c - a).cross(d - a));
}

/// \brief As `triangle`, one dimension up: signed volumes give the weights and only the faces opposite a vertex
/// without positive weight can hold the nearest point.
inline Barycentric<3> tetrahedron(const Points<3> &w) {
    const Vec<3> zero = Vec<3>::Zero();
    const double det = volume(w[0], w[1], w[2], w[3]);
    const double scale = (w[1] - w[0]).norm() * (w[2] - w[0]).norm() * (w[3] - w[0]).norm();
    const std::array<std::array<int, 3>, 4> opposite{{{1, 2, 3}, {0, 2, 3}, {0, 1, 3}, {0, 1, 2}}};
    if (std::abs(det) <= std::sqrt(k_flat_tolerance) * scale) {
        Barycentric<3> best = triangle<3>(w, 0, 1, 2);
        for (int m = 0; m < 3; ++m) {
            best = nearer<3>(best, triangle<3>(w, opposite[m][0], opposite[m][1], opposite[m][2]));
        }
        return best;
    }
    const std::array<double, 4> lambda{volume(zero, w[1], w[2], w[3]) / det, volume(w[0], zero, w[2], w[3]) / det,
                                       volume(w[0], w[1], zero, w[3]) / det, volume(w[0], w[1], w[2], zero) / det};
    if (lambda[0] > 0 && lambda[1] > 0 && lambda[2] > 0 && lambda[3] > 0) {
        Barycentric<3> result;
        result.size = 4;
        result.index = {0, 1, 2, 3};
        result.weight = lambda;
        return result;
    }
    Option<Barycentric<3>> best;
    for (int m = 0; m < 4; ++m) {
        if (lambda[m] <= 0) {
            const Barycentric<3> candidate = triangle<3>(w, opposite[m][0], opposite[m][1], opposite[m][2]);
            best = best ? nearer<3>(*best, candidate) : candidate;
        }
    }
    return *best;
}

template <int DIM> Barycentric<DIM> nearestOnHull(const Points<DIM> &w, int count) {
    switch (count) {
    case 1:
        return vertexOf<DIM>(w, 0);
    case 2:
        return segment<DIM>(w, 0, 1);
    case 3:
        return triangle<DIM>(w, 0, 1, 2);
    default:
        if constexpr (DIM == 3) {
            return tetrahedron(w);
        } else {
            return vertexOf<DIM>(w, 0);
        }
    }
}

template <int DIM, typename A, typename B> MinkowskiPoint<DIM> support(const A &a, const B &b, const Vec<DIM> &dir) {
    const Vec<DIM> toward = dir.normalized();
    const SupportPoint<double, DIM> on_a = a.support(toward);
    const SupportPoint<double, DIM> on_b = b.support(-toward);
    MinkowskiPoint<DIM> point;
    point.a = on_a.pos;
    point.b = on_b.pos;
    point.w = point.a - point.b;
    point.vertex_a = on_a.vertex;
    point.vertex_b = on_b.vertex;
    return point;
}

/// \brief up to DIM + 1 Minkowski points with the weights of the point they describe
template <int DIM> struct GjkSimplex {
    std::array<MinkowskiPoint<DIM>, DIM + 1> points;
    std::array<double, DIM + 1> weight{};
    int size{0};

    Vec<DIM> point() const {
        Vec<DIM> sum = Vec<DIM>::Zero();
        for (int i = 0; i < size; ++i) {
            sum += weight[i] * points[i].w;
        }
        return sum;
    }
};

template <int DIM> struct GjkResult {
    GjkSimplex<DIM> simplex;
    bool overlap{false};
    // the largest Minkowski point seen, which tolerances scale with
    double scale{0};
};

/// \brief GJK (Gilbert, Johnson, Keerthi 1988) with the signed-volume subalgorithm (Montanari, Petrinic, Barbieri
/// 2017). The simplex keeps only the points the nearest point lies between.
template <int DIM, typename A, typename B> GjkResult<DIM> gjk(const A &a, const B &b) {
    GjkResult<DIM> result;
    GjkSimplex<DIM> &simplex = result.simplex;
    simplex.points[0] = support<DIM>(a, b, Vec<DIM>::UnitX());
    simplex.weight[0] = 1;
    simplex.size = 1;
    Vec<DIM> v = simplex.points[0].w;
    result.scale = v.norm();
    for (int iteration = 0; iteration < k_gjk_iterations; ++iteration) {
        const double vv = v.squaredNorm();
        const double overlap = k_overlap_tolerance * std::max(result.scale, 1e-30);
        if (vv <= overlap * overlap) {
            result.overlap = true;
            break;
        }
        const MinkowskiPoint<DIM> next = support<DIM>(a, b, -v);
        result.scale = std::max(result.scale, next.w.norm());
        // no point of A - B lies nearer the origin than v along v: v is the nearest point
        if (vv - v.dot(next.w) <= k_progress_tolerance * vv) {
            break;
        }
        bool repeated = false;
        for (int i = 0; i < simplex.size; ++i) {
            repeated |= (simplex.points[i].w - next.w).squaredNorm() <= k_progress_tolerance * vv;
        }
        if (repeated) {
            break;
        }
        GjkSimplex<DIM> grown = simplex;
        grown.points[grown.size++] = next;
        Points<DIM> w;
        for (int i = 0; i < grown.size; ++i) {
            w[i] = grown.points[i].w;
        }
        const Barycentric<DIM> nearest = nearestOnHull<DIM>(w, grown.size);
        // rounding can stall the descent; the previous simplex is then the better answer
        if (nearest.point.squaredNorm() >= vv) {
            break;
        }
        GjkSimplex<DIM> reduced;
        reduced.size = nearest.size;
        for (int i = 0; i < nearest.size; ++i) {
            reduced.points[i] = grown.points[nearest.index[i]];
            reduced.weight[i] = nearest.weight[i];
        }
        simplex = reduced;
        v = nearest.point;
        if (simplex.size == DIM + 1) {
            result.overlap = true;
            break;
        }
    }
    return result;
}

/// \brief the nearest point found on A - B: its normal points from the origin toward A - B when apart and from A - B
/// toward the origin when overlapping, the direction A moves either way
template <int DIM> struct Nearest {
    std::array<MinkowskiPoint<DIM>, DIM> points;
    std::array<double, DIM> weight{};
    int size{0};
    Vec<DIM> normal{Vec<DIM>::UnitX()};
    double distance{0};
};

template <int DIM> Nearest<DIM> apart(const GjkSimplex<DIM> &simplex) {
    Nearest<DIM> nearest;
    nearest.size = simplex.size;
    for (int i = 0; i < simplex.size; ++i) {
        nearest.points[i] = simplex.points[i];
        nearest.weight[i] = simplex.weight[i];
    }
    const Vec<DIM> v = simplex.point();
    nearest.distance = v.norm();
    nearest.normal = v / nearest.distance;
    return nearest;
}

template <int DIM> struct Inflated {
    bool full{false};
    Vec<DIM> normal{Vec<DIM>::UnitX()};
};

/// \brief Grows an overlapping simplex to DIM + 1 affinely independent points, which the origin then lies in, for
/// EPA to start from. Fails when A - B is flat; `normal` is then the direction across it.
template <int DIM, typename A, typename B>
Inflated<DIM> inflate(const A &a, const B &b, GjkSimplex<DIM> &simplex, double tolerance) {
    Inflated<DIM> result;
    while (simplex.size < DIM + 1) {
        const Vec<DIM> origin = simplex.points[0].w;
        std::vector<Vec<DIM>> directions;
        if (simplex.size == 1) {
            for (int i = 0; i < DIM; ++i) {
                directions.push_back(Vec<DIM>::Unit(i));
            }
        } else if (simplex.size == 2) {
            const Vec<DIM> edge = simplex.points[1].w - origin;
            if constexpr (DIM == 2) {
                directions.emplace_back(-edge.y(), edge.x());
            } else {
                for (int i = 0; i < DIM; ++i) {
                    const Vec<DIM> across = edge.cross(Vec<DIM>::Unit(i));
                    if (across.squaredNorm() > k_flat_tolerance * edge.squaredNorm()) {
                        directions.push_back(across);
                    }
                }
            }
        } else if constexpr (DIM == 3) {
            directions.push_back((simplex.points[1].w - origin).cross(simplex.points[2].w - origin));
        }
        const auto offHull = [&](const Vec<DIM> &point) {
            const Vec<DIM> offset = point - origin;
            if (simplex.size == 1) {
                return offset.norm();
            }
            if (simplex.size == 2) {
                const Vec<DIM> edge = simplex.points[1].w - origin;
                if constexpr (DIM == 2) {
                    return std::abs(cross2(edge, offset)) / edge.norm();
                } else {
                    return edge.cross(offset).norm() / edge.norm();
                }
            }
            return std::abs(directions.front().normalized().dot(offset));
        };
        bool grown = false;
        for (const Vec<DIM> &direction : directions) {
            result.normal = direction.normalized();
            for (const double sign : {1.0, -1.0}) {
                const MinkowskiPoint<DIM> point = support<DIM>(a, b, sign * direction);
                if (!grown && offHull(point.w) > tolerance) {
                    simplex.points[simplex.size++] = point;
                    grown = true;
                }
            }
            if (grown) {
                break;
            }
        }
        if (!grown) {
            return result;
        }
    }
    result.full = true;
    return result;
}

/// \brief how far and which way A moves to clear B
template <int DIM> struct Penetration {
    Vec<DIM> normal;
    double depth;
};

/// \brief A boundary facet of the EPA polytope: DIM vertices ordered so that `normal` points out of the polytope.
template <int DIM> struct Facet {
    std::array<int, DIM> vertex;
    Vec<DIM> normal;
    // the distance of the facet's plane from the origin; infinite for a degenerate facet, which is never expanded
    double distance;
    bool alive;
};

template <int DIM> Facet<DIM> makeFacet(const std::vector<MinkowskiPoint<DIM>> &points, std::array<int, DIM> vertex) {
    Vec<DIM> normal;
    const Vec<DIM> &p0 = points[vertex[0]].w;
    if constexpr (DIM == 2) {
        const Vec<DIM> edge = points[vertex[1]].w - p0;
        normal = Vec<DIM>(edge.y(), -edge.x());
    } else {
        normal = (points[vertex[1]].w - p0).cross(points[vertex[2]].w - p0);
    }
    const double length = normal.norm();
    if (!(length > 0)) {
        return {vertex, Vec<DIM>::Zero(), std::numeric_limits<double>::infinity(), true};
    }
    normal /= length;
    return {vertex, normal, normal.dot(p0), true};
}

/// \brief EPA (van den Bergen 2001): expands the facet nearest the origin by the support point along its normal until
/// the support gets no farther. Every facet the new point sees is removed and the hole's rim (the ridges shared by
/// one removed facet only) is joined to the point, so the polytope stays convex. Only the facet's plane is trusted:
/// where A - B has a flat face the facet is one triangle of it, which need not hold the origin's projection.
template <int DIM, typename A, typename B>
Penetration<DIM> epa(const A &a, const B &b, const GjkSimplex<DIM> &simplex, double scale) {
    std::vector<MinkowskiPoint<DIM>> points(simplex.points.begin(), simplex.points.end());
    std::vector<Facet<DIM>> facets;
    if constexpr (DIM == 2) {
        if (cross2(points[1].w - points[0].w, points[2].w - points[0].w) < 0) {
            std::swap(points[1], points[2]);
        }
        facets = {makeFacet<DIM>(points, {0, 1}), makeFacet<DIM>(points, {1, 2}), makeFacet<DIM>(points, {2, 0})};
    } else {
        if (volume(points[0].w, points[1].w, points[2].w, points[3].w) > 0) {
            std::swap(points[1], points[2]);
        }
        facets = {makeFacet<DIM>(points, {0, 1, 2}), makeFacet<DIM>(points, {0, 3, 1}),
                  makeFacet<DIM>(points, {0, 2, 3}), makeFacet<DIM>(points, {1, 3, 2})};
    }
    const double tolerance = k_overlap_tolerance * std::max(scale, 1e-30);
    usize best = 0;
    // The support along a facet's normal is the exact depth along it, so the least one explored bounds the
    // penetration from above as the facets' distances bound it from below. Rounding can leave a stale facet nearer
    // than the true polytope late in the expansion; the least explored depth never trusts one.
    Penetration<DIM> shallowest{Vec<DIM>::UnitX(), std::numeric_limits<double>::infinity()};
    for (int iteration = 0; iteration < k_epa_iterations; ++iteration) {
        usize nearest_index = facets.size();
        for (usize i = 0; i < facets.size(); ++i) {
            if (facets[i].alive && std::isfinite(facets[i].distance) &&
                (nearest_index == facets.size() || facets[i].distance < facets[nearest_index].distance)) {
                nearest_index = i;
            }
        }
        if (nearest_index == facets.size()) {
            break;
        }
        best = nearest_index;
        const Facet<DIM> nearest = facets[best];
        const MinkowskiPoint<DIM> point = support<DIM>(a, b, nearest.normal);
        const double reach = point.w.dot(nearest.normal);
        if (reach < shallowest.depth) {
            shallowest = {-nearest.normal, reach};
        }
        if (reach - nearest.distance <= tolerance) {
            break;
        }
        const int added = static_cast<int>(points.size());
        points.push_back(point);
        // each ridge is its facet's vertices without one slot; the facet joining it to the new point puts the new
        // point in that slot, which keeps the outward order
        std::vector<std::pair<std::array<int, DIM - 1>, std::array<int, DIM>>> rim;
        for (Facet<DIM> &facet : facets) {
            if (!facet.alive || !(facet.normal.dot(point.w - points[facet.vertex[0]].w) > tolerance)) {
                continue;
            }
            facet.alive = false;
            for (int slot = 0; slot < DIM; ++slot) {
                std::array<int, DIM - 1> ridge;
                for (int i = 0, r = 0; i < DIM; ++i) {
                    if (i != slot) {
                        ridge[r++] = facet.vertex[i];
                    }
                }
                std::sort(ridge.begin(), ridge.end());
                const auto shared =
                    std::find_if(rim.begin(), rim.end(), [&ridge](const auto &entry) { return entry.first == ridge; });
                if (shared != rim.end()) {
                    rim.erase(shared);
                } else {
                    std::array<int, DIM> joined = facet.vertex;
                    joined[slot] = added;
                    rim.emplace_back(ridge, joined);
                }
            }
        }
        bool convex = true;
        for (const auto &entry : rim) {
            facets.push_back(makeFacet<DIM>(points, entry.second));
            convex &= facets.back().distance >= -tolerance;
        }
        // rounding left the origin outside a new facet: the polytope is no longer trusted
        if (!convex) {
            break;
        }
    }
    if (!std::isfinite(shallowest.depth)) {
        return {-facets[best].normal, facets[best].distance};
    }
    return shallowest;
}

/// \brief a shape moved by `offset`
template <int DIM, typename Shape> struct Translated {
    SupportPoint<double, DIM> support(const Vec<DIM> &dir) const {
        SupportPoint<double, DIM> point = shape.support(dir);
        point.pos += offset;
        return point;
    }
    Option<Feature> feature(const std::array<u32, DIM> &vertices, usize count) const {
        return shape.feature(vertices, count);
    }
    const Shape &shape;
    Vec<DIM> offset;
};

/// \brief the shape's feature holding the support vertices that carry weight; none when one has no vertex
template <int DIM, typename Shape, typename Side>
Option<Feature> featureOf(const Shape &shape, const Nearest<DIM> &nearest, Side side) {
    std::array<u32, DIM> vertices{};
    usize count = 0;
    for (int i = 0; i < nearest.size; ++i) {
        if (nearest.weight[i] <= k_weight_epsilon) {
            continue;
        }
        const Option<u32> &vertex = side(nearest.points[i]);
        if (!vertex) {
            return none;
        }
        if (std::find(vertices.begin(), vertices.begin() + count, *vertex) == vertices.begin() + count) {
            vertices[count++] = *vertex;
        }
    }
    return count > 0 ? shape.feature(vertices, count) : Option<Feature>(none);
}

} // namespace convex_detail

/// \brief A against B, each grown by its margin: a sphere is a point grown by its radius and a capsule a segment, so
/// GJK and EPA run on polytopes only. See `CollisionResult` for the conventions.
template <int DIM, typename A, typename B>
CollisionResult<double, DIM> convexCollision(const A &a, const B &b, double margin_a = 0, double margin_b = 0) {
    static_assert(DIM == 2 || DIM == 3, "convex collision works in 2D and 3D");
    using namespace convex_detail;
    GjkResult<DIM> found = gjk<DIM>(a, b);
    Nearest<DIM> nearest;
    if (!found.overlap) {
        nearest = apart<DIM>(found.simplex);
    } else {
        const double tolerance = k_overlap_tolerance * std::max(found.scale, 1e-30);
        const GjkSimplex<DIM> touching = found.simplex;
        const Inflated<DIM> inflated = inflate<DIM>(a, b, found.simplex, tolerance);
        if (inflated.full) {
            // Moved along the normal past the depth, A clears B with the origin's projection still on the same face
            // of A - B, so GJK on the cleared pair finds the deepest points and the features they lie on.
            const Penetration<DIM> penetration = epa<DIM>(a, b, found.simplex, found.scale);
            const Vec<DIM> shift = penetration.normal * (penetration.depth + (k_clearance * found.scale));
            const Translated<DIM, A> cleared{a, shift};
            nearest = apart<DIM>(gjk<DIM>(cleared, b).simplex);
            const Vec<DIM> &applied = cleared.offset;
            for (int i = 0; i < nearest.size; ++i) {
                nearest.points[i].a -= applied;
                nearest.points[i].w -= applied;
            }
            nearest.normal = penetration.normal;
            nearest.distance = -penetration.depth;
        } else {
            // A - B is flat, so the sets only touch, where the GJK simplex met the origin
            nearest.size = std::min(touching.size, DIM);
            for (int i = 0; i < nearest.size; ++i) {
                nearest.points[i] = touching.points[i];
                nearest.weight[i] = touching.weight[i];
            }
            nearest.normal = inflated.normal;
            nearest.distance = 0;
        }
    }
    Vec<DIM> on_a = Vec<DIM>::Zero();
    Vec<DIM> on_b = Vec<DIM>::Zero();
    for (int i = 0; i < nearest.size; ++i) {
        on_a += nearest.weight[i] * nearest.points[i].a;
        on_b += nearest.weight[i] * nearest.points[i].b;
    }
    const Vec<DIM> &normal = nearest.normal;
    CollisionResult<double, DIM> result;
    result.normal = normal;
    result.distance = nearest.distance - margin_a - margin_b;
    result.witness_a = on_a - (margin_a * normal);
    result.witness_b = on_b + (margin_b * normal);
    result.feature_a =
        featureOf<DIM>(a, nearest, [](const MinkowskiPoint<DIM> &p) -> const Option<u32> & { return p.vertex_a; });
    result.feature_b =
        featureOf<DIM>(b, nearest, [](const MinkowskiPoint<DIM> &p) -> const Option<u32> & { return p.vertex_b; });
    return result;
}

} // namespace vernon::geometry

#endif
