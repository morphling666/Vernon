#include "physics/deformable_derivation.h"

#include "geometry/common/closest_point.hpp"
#include "physics/physics_system.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <utility>

namespace vernon::physics {
namespace {

template <usize N> void appendCorners(const std::vector<std::array<u32, N>> &elements, std::vector<u32> &out) {
    for (const std::array<u32, N> &e : elements) {
        out.insert(out.end(), e.begin(), e.end());
    }
}

VertexAdjacency vertexAdjacency(const std::vector<u32> &corners, u32 per_element, u32 particles) {
    VertexAdjacency adjacency;
    adjacency.offsets.assign(particles + 1, 0);
    for (u32 v : corners) {
        ++adjacency.offsets[v + 1];
    }
    std::partial_sum(adjacency.offsets.begin(), adjacency.offsets.end(), adjacency.offsets.begin());
    std::vector<u32> fill(adjacency.offsets.begin(), adjacency.offsets.end() - 1);
    adjacency.entries.resize(corners.size());
    for (u32 flat = 0; flat < corners.size(); ++flat) {
        adjacency.entries[fill[corners[flat]]++] = {flat / per_element, flat % per_element};
    }
    return adjacency;
}

/// A greedy coloring of the graph joining every two vertices of one element, largest degree first and stably by index
/// among equal degrees (Welsh and Powell 1967), each vertex taking the least color no neighbor has.
std::vector<u32> colorVertices(const DeformableDerivation &d) {
    const u64 n = d.particles;
    std::vector<u64> edges;
    for (usize kind = 0; kind < element_kinds; ++kind) {
        const u32 per = element_corners[kind];
        const std::vector<u32> corners = d.corners(static_cast<ElementKind>(kind));
        for (usize e = 0; e < corners.size(); e += per) {
            for (u32 a = 0; a < per; ++a) {
                for (u32 b = 0; b < per; ++b) {
                    if (a != b) {
                        edges.push_back((corners[e + a] * n) + corners[e + b]);
                    }
                }
            }
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    std::vector<u32> offsets(n + 1, 0);
    for (u64 edge : edges) {
        ++offsets[(edge / n) + 1];
    }
    std::partial_sum(offsets.begin(), offsets.end(), offsets.begin());
    std::vector<u32> order(n);
    std::iota(order.begin(), order.end(), 0U);
    std::stable_sort(order.begin(), order.end(),
                     [&](u32 a, u32 b) { return offsets[a + 1] - offsets[a] > offsets[b + 1] - offsets[b]; });
    constexpr u32 uncolored = ~0U;
    std::vector<u32> colors(n, uncolored);
    std::vector<bool> used;
    for (u32 vertex : order) {
        const u32 degree = offsets[vertex + 1] - offsets[vertex];
        used.assign(degree + 1, false);
        for (u32 e = offsets[vertex]; e < offsets[vertex + 1]; ++e) {
            const u32 taken = colors[edges[e] % n];
            if (taken <= degree) {
                used[taken] = true;
            }
        }
        colors[vertex] = static_cast<u32>(std::find(used.begin(), used.end(), false) - used.begin());
    }
    return colors;
}

template <usize N> std::array<u32, N> sorted(std::array<u32, N> corners) {
    std::sort(corners.begin(), corners.end());
    return corners;
}

/// The surface faces and edges of `DeformableSurface`.
void surfacePrimitives(DeformableDerivation &d) {
    DeformableSurface &s = d.surface;
    s.faces = d.triangles;
    static constexpr std::array<std::array<u32, 3>, 4> sides = {{{1, 2, 3}, {0, 3, 2}, {0, 1, 3}, {0, 2, 1}}};
    std::vector<std::pair<std::array<u32, 3>, std::array<u32, 3>>> keyed;
    for (const std::array<u32, 3> &side : sides) {
        for (const std::array<u32, 4> &tet : d.tets) {
            const std::array<u32, 3> face{tet[side[0]], tet[side[1]], tet[side[2]]};
            keyed.emplace_back(sorted(face), face);
        }
    }
    std::stable_sort(keyed.begin(), keyed.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
    for (usize i = 0; i < keyed.size();) {
        usize j = i + 1;
        while (j < keyed.size() && keyed[j].first == keyed[i].first) {
            ++j;
        }
        if (j - i == 1) {
            s.faces.push_back(keyed[i].second);
        }
        i = j;
    }
    for (const std::array<u32, 3> &f : s.faces) {
        for (usize k = 0; k < 3; ++k) {
            s.edges.push_back(sorted(std::array<u32, 2>{f[k], f[(k + 1) % 3]}));
        }
    }
    for (const std::array<u32, 2> &segment : d.segments) {
        s.edges.push_back(sorted(segment));
    }
    std::sort(s.edges.begin(), s.edges.end());
    s.edges.erase(std::unique(s.edges.begin(), s.edges.end()), s.edges.end());
    std::vector<u32> face_corners;
    appendCorners(s.faces, face_corners);
    std::vector<u32> edge_corners;
    appendCorners(s.edges, edge_corners);
    s.adjacency[0] = vertexAdjacency(face_corners, 3, d.particles);
    s.adjacency[1] = vertexAdjacency(edge_corners, 2, d.particles);
}

/// The self-contact tables of the surface at the rest `positions`, None when an edge joins more than two faces.
Option<SelfContactTables> selfContactTables(const DeformableDerivation &d,
                                            const std::vector<Eigen::Vector3d> &positions) {
    const DeformableSurface &s = d.surface;
    const usize f = s.faces.size();
    if (f == 0) {
        return none;
    }
    SelfContactTables t;
    t.faces.assign(f, {});
    t.edge_thirds.assign(s.edges.size(), {-1, -1});
    std::vector<u32> joined(s.edges.size(), 0);
    std::vector<bool> vertex_listed(d.particles, false);
    // Flat corners 3 face + k in ascending order, so each edge's and vertex's first one is its lowest face's.
    for (usize face = 0; face < f; ++face) {
        std::array<i32, SelfContactTables::face_fields> &row = t.faces[face];
        row[0] = face < d.triangles.size() ? 1 : 0;
        for (usize k = 0; k < 3; ++k) {
            const std::array<u32, 3> &corners = s.faces[face];
            const std::array<u32, 2> key = sorted(std::array<u32, 2>{corners[k], corners[(k + 1) % 3]});
            const usize edge =
                static_cast<usize>(std::lower_bound(s.edges.begin(), s.edges.end(), key) - s.edges.begin());
            if (joined[edge] == 2) {
                return none;
            }
            row[1 + k] = static_cast<i32>(edge);
            row[4 + k] = joined[edge] == 0 ? 1 : 0;
            t.edge_thirds[edge][joined[edge]] = static_cast<i32>(corners[(k + 2) % 3]);
            ++joined[edge];
            row[7 + k] = vertex_listed[corners[k]] ? 0 : 1;
            vertex_listed[corners[k]] = true;
        }
    }
    std::vector<std::pair<u32, u32>> pairs;
    for (const std::array<u32, 2> &e : s.edges) {
        pairs.emplace_back(e[0], e[1]);
        pairs.emplace_back(e[1], e[0]);
    }
    std::sort(pairs.begin(), pairs.end());
    t.neighbor_offsets.assign(d.particles + 1, 0);
    for (const auto &[from, to] : pairs) {
        ++t.neighbor_offsets[from + 1];
        t.neighbors.push_back(to);
    }
    std::partial_sum(t.neighbor_offsets.begin(), t.neighbor_offsets.end(), t.neighbor_offsets.begin());
    std::vector<f64> boxes;
    std::vector<i32> leaves;
    for (usize face = 0; face < f; ++face) {
        Eigen::Vector3d low = positions[s.faces[face][0]];
        Eigen::Vector3d high = low;
        for (const u32 v : s.faces[face]) {
            low = low.cwiseMin(positions[v]);
            high = high.cwiseMax(positions[v]);
        }
        boxes.insert(boxes.end(), {low.x(), low.y(), low.z(), high.x(), high.y(), high.z()});
        leaves.push_back(static_cast<i32>(face));
    }
    std::vector<f64> bounds;
    std::vector<i32> links;
    buildStaticTree(boxes, leaves, bounds, links);
    const usize nodes = links.size() / 2;
    t.tree_links.resize(nodes);
    t.tree_heights.assign(nodes, 0);
    for (usize node = nodes; node-- > 0;) {
        t.tree_links[node] = {links[2 * node], links[(2 * node) + 1]};
        if (links[(2 * node) + 1] < 0) {
            const usize right = static_cast<usize>(links[2 * (node + 1)]);
            t.tree_heights[node] = 1 + std::max(t.tree_heights[node + 1], t.tree_heights[right]);
        }
    }
    return t;
}

Result<DeformableDerivation, std::string> finish(DeformableDerivation d,
                                                 const std::vector<Eigen::Vector3d> &positions) {
    for (usize kind = 0; kind < element_kinds; ++kind) {
        d.adjacency[kind] =
            vertexAdjacency(d.corners(static_cast<ElementKind>(kind)), element_corners[kind], d.particles);
    }
    surfacePrimitives(d);
    d.surface.self_contact = selfContactTables(d, positions);
    d.colors = colorVertices(d);
    const u32 color_count = d.colors.empty() ? 0 : *std::max_element(d.colors.begin(), d.colors.end()) + 1;
    d.color_offsets.assign(color_count + 1, 0);
    for (u32 c : d.colors) {
        ++d.color_offsets[c + 1];
    }
    std::partial_sum(d.color_offsets.begin(), d.color_offsets.end(), d.color_offsets.begin());
    d.color_vertices.resize(d.particles);
    std::vector<u32> fill(d.color_offsets.begin(), d.color_offsets.end() - 1);
    for (u32 v = 0; v < d.particles; ++v) {
        d.color_vertices[fill[d.colors[v]]++] = v;
    }
    if (auto valid = d.validate(); !valid) {
        return Err("a derived deformable is invalid: " + std::move(valid).unwrap_err());
    }
    return Ok(std::move(d));
}

/// The (x0, x1, x2, x3) hinge per edge two triangles share, in ascending (low, high) order of the edge's vertices,
/// with its two faces.
Result<Unit, std::string> interiorHinges(const std::vector<std::array<u32, 3>> &triangles, DeformableDerivation &d) {
    const usize corners = triangles.size() * 3;
    const auto start = [&](usize c) { return triangles[c / 3][c % 3]; };
    const auto end = [&](usize c) { return triangles[c / 3][(c % 3 + 1) % 3]; };
    const auto opposite = [&](usize c) { return triangles[c / 3][(c % 3 + 2) % 3]; };
    const auto key = [&](usize c) {
        return std::pair<u32, u32>{std::min(start(c), end(c)), std::max(start(c), end(c))};
    };
    std::vector<usize> order(corners);
    std::iota(order.begin(), order.end(), usize{0});
    std::stable_sort(order.begin(), order.end(), [&](usize a, usize b) { return key(a) < key(b); });
    for (usize i = 0; i < corners;) {
        usize j = i + 1;
        while (j < corners && key(order[j]) == key(order[i])) {
            ++j;
        }
        if (j - i > 2) {
            return Err(std::string("a cloth edge is shared by more than two triangles"));
        }
        if (j - i == 2) {
            const usize a = order[i];
            const usize b = order[i + 1];
            if (start(a) == start(b)) {
                return Err(std::string("two cloth triangles sharing an edge wind it the same way"));
            }
            const bool forward = start(a) < end(a);
            const usize face0 = forward ? a : b;
            const usize face1 = forward ? b : a;
            d.hinges.push_back({start(face0), end(face0), opposite(face0), opposite(face1)});
            d.hinge_faces.push_back({static_cast<u32>(face0 / 3), static_cast<u32>(face1 / 3)});
        }
        i = j;
    }
    return Ok(unit);
}

/// Per vertex the neighbors (a, b, c, d) lying nearest its +u, +v, -u and -v directions in its tangent plane, or the
/// vertex itself where no neighbor lies within 67.5 degrees of that way, so the four directions' cones tile the plane;
/// equally near neighbors give the highest index. The directions are the uv's u projected into the plane of the
/// vertex's area-weighted normal and that normal crossed with it, so cross(p_a - p_c, p_b - p_d) is the normal at rest.
std::vector<Eigen::Vector4i> normalRings(const std::vector<Eigen::Vector3d> &p, const std::vector<Eigen::Vector2d> &uv,
                                         const std::vector<std::array<u32, 3>> &triangles) {
    const usize n = p.size();
    std::vector<Eigen::Vector3d> normals(n, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> along_u(n, Eigen::Vector3d::Zero());
    std::vector<Eigen::Vector3d> face_normals;
    std::vector<Eigen::Vector3d> face_u;
    for (const std::array<u32, 3> &t : triangles) {
        const Eigen::Vector3d e1 = p[t[1]] - p[t[0]];
        const Eigen::Vector3d e2 = p[t[2]] - p[t[0]];
        face_normals.push_back(e1.cross(e2));
        const Eigen::Vector2d du1 = uv[t[1]] - uv[t[0]];
        const Eigen::Vector2d du2 = uv[t[2]] - uv[t[0]];
        const f64 det = (du1.x() * du2.y()) - (du2.x() * du1.y());
        const f64 safe = std::abs(det) > 1e-20 ? det : std::numeric_limits<f64>::infinity();
        face_u.push_back(((e1 * du2.y()) - (e2 * du1.y())) / safe);
    }
    for (usize k = 0; k < 3; ++k) {
        for (usize t = 0; t < triangles.size(); ++t) {
            normals[triangles[t][k]] += face_normals[t];
            along_u[triangles[t][k]] += face_u[t];
        }
    }
    std::vector<Eigen::Vector3d> along_v(n);
    for (usize v = 0; v < n; ++v) {
        normals[v] /= std::max(normals[v].norm(), 1e-300);
        along_u[v] -= normals[v] * along_u[v].dot(normals[v]);
        if (along_u[v].norm() < 1e-12) {
            Eigen::Index least = 0;
            normals[v].cwiseAbs().minCoeff(&least);
            along_u[v] = normals[v].cross(Eigen::Vector3d::Unit(least));
        }
        along_u[v] /= along_u[v].norm();
        along_v[v] = normals[v].cross(along_u[v]);
    }
    std::vector<std::pair<u32, u32>> edges;
    for (const std::array<u32, 3> &t : triangles) {
        for (usize k = 0; k < 3; ++k) {
            edges.emplace_back(t[k], t[(k + 1) % 3]);
            edges.emplace_back(t[(k + 1) % 3], t[k]);
        }
    }
    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    const f64 cone = std::cos(67.5 * (EIGEN_PI / 180.0));
    std::vector<Eigen::Vector4i> rings(n);
    std::vector<Eigen::Vector4d> best(n, Eigen::Vector4d::Constant(-std::numeric_limits<f64>::infinity()));
    for (usize v = 0; v < n; ++v) {
        rings[v].setConstant(static_cast<i32>(v));
    }
    for (const auto &[source, target] : edges) {
        const Eigen::Vector3d d = p[target] - p[source];
        const f64 du = d.dot(along_u[source]);
        const f64 dv = d.dot(along_v[source]);
        const f64 reach = std::max(std::hypot(du, dv), 1e-300);
        const Eigen::Vector4d scores(du / reach, dv / reach, -du / reach, -dv / reach);
        for (Eigen::Index k = 0; k < 4; ++k) {
            if (scores[k] > cone && scores[k] >= best[source][k]) {
                best[source][k] = scores[k];
                rings[source][k] = static_cast<i32>(target);
            }
        }
    }
    return rings;
}

/// The particle within `tolerance` of each point, the nearest and lowest of equally near ones, found over the
/// particles sorted by x.
std::vector<Option<u32>> coincident(const std::vector<Eigen::Vector3d> &particles,
                                    const std::vector<Eigen::Vector3d> &points) {
    Eigen::Vector3d low = particles.front();
    Eigen::Vector3d high = low;
    for (const Eigen::Vector3d &p : particles) {
        low = low.cwiseMin(p);
        high = high.cwiseMax(p);
    }
    const f64 tolerance = 1e-6 * std::max((high - low).norm(), 1e-12);
    std::vector<u32> order(particles.size());
    std::iota(order.begin(), order.end(), 0U);
    std::sort(order.begin(), order.end(), [&](u32 a, u32 b) {
        return particles[a].x() < particles[b].x() || (particles[a].x() == particles[b].x() && a < b);
    });
    std::vector<Option<u32>> found(points.size());
    for (usize i = 0; i < points.size(); ++i) {
        const f64 x = points[i].x();
        auto it = std::lower_bound(order.begin(), order.end(), x - tolerance,
                                   [&](u32 particle, f64 bound) { return particles[particle].x() < bound; });
        f64 best = tolerance;
        for (; it != order.end() && particles[*it].x() <= x + tolerance; ++it) {
            const f64 distance = (particles[*it] - points[i]).norm();
            if (distance < best || (distance == best && found[i] && *it < *found[i])) {
                best = distance;
                found[i] = *it;
            }
        }
    }
    return found;
}

/// An embedding over `particles` with each render point that coincides with a particle following it alone and every
/// other one placed by `place(point, row)`, which sets the point's corners, weights, offset and axis.
template <typename Place>
Result<geometry::MeshEmbedding, std::string> embed(const std::vector<Eigen::Vector3d> &particles,
                                                   const geometry::UvSurface &render, Place place) {
    if (particles.empty()) {
        return Err(std::string("an embedding needs particles"));
    }
    if (auto valid = render.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    geometry::MeshEmbedding embedding;
    embedding.particles = static_cast<u32>(particles.size());
    const usize n = render.positions.size();
    embedding.corners.resize(n);
    embedding.weights.assign(n, Eigen::Vector4f(1.0F, 0.0F, 0.0F, 0.0F));
    embedding.offsets.assign(n, Eigen::Vector3f::Zero());
    embedding.axes.assign(n, Eigen::Vector3f::Zero());
    const std::vector<Option<u32>> at = coincident(particles, render.positions);
    for (usize i = 0; i < n; ++i) {
        if (at[i]) {
            embedding.corners[i].setConstant(static_cast<i32>(*at[i]));
        } else {
            place(render.positions[i], embedding, i);
        }
    }
    embedding.rings = normalRings(render.positions, render.uvs, render.triangles);
    if (auto valid = embedding.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(embedding));
}

/// `point`'s barycentric weights in the triangle (a, b, c), clamped onto it.
Eigen::Vector3d triangleWeights(const Eigen::Vector3d &point, const Eigen::Vector3d &a, const Eigen::Vector3d &b,
                                const Eigen::Vector3d &c) {
    const Eigen::Vector3d closest = geometry::closestPointOnTriangle(point, a, b, c);
    const Eigen::Vector3d e1 = b - a;
    const Eigen::Vector3d e2 = c - a;
    const Eigen::Vector3d d = closest - a;
    const f64 d11 = e1.dot(e1);
    const f64 d12 = e1.dot(e2);
    const f64 d22 = e2.dot(e2);
    const f64 denominator = (d11 * d22) - (d12 * d12);
    const f64 v = ((d22 * e1.dot(d)) - (d12 * e2.dot(d))) / denominator;
    const f64 w = ((d11 * e2.dot(d)) - (d12 * e1.dot(d))) / denominator;
    // `closest` lies on the triangle, so a negative weight is rounding at an edge or corner.
    const Eigen::Vector3d weights = Eigen::Vector3d(1.0 - v - w, v, w).cwiseMax(0.0);
    return weights / weights.sum();
}

/// `adjacency` lists every corner of the `per`-cornered elements `flat` once, at its own vertex, as a CSR over `n`.
Result<Unit, std::string> checkAdjacency(const std::string &name, const std::vector<u32> &flat, u32 per,
                                         const VertexAdjacency &adjacency, u32 n) {
    if (adjacency.offsets.size() != n + 1 || adjacency.offsets.front() != 0 ||
        adjacency.offsets.back() != flat.size() ||
        !std::is_sorted(adjacency.offsets.begin(), adjacency.offsets.end()) ||
        adjacency.entries.size() != flat.size()) {
        return Err(name + " adjacency is not a CSR listing every corner over the particles");
    }
    std::vector<bool> seen(flat.size(), false);
    for (u32 v = 0; v < n; ++v) {
        for (u32 i = adjacency.offsets[v]; i < adjacency.offsets[v + 1]; ++i) {
            const usize corner = (static_cast<usize>(adjacency.entries[i][0]) * per) + adjacency.entries[i][1];
            if (adjacency.entries[i][1] >= per || corner >= flat.size() || flat[corner] != v) {
                return Err("a " + name + " adjacency entry names a corner at another vertex");
            }
            if (seen[corner]) {
                return Err(name + " adjacency repeats a corner");
            }
            seen[corner] = true;
        }
    }
    return Ok(unit);
}

} // namespace

Result<Unit, std::string> DeformableSurface::validate(const DeformableDerivation &d) const {
    const u32 n = d.particles;
    if (faces.size() < d.triangles.size() || !std::equal(d.triangles.begin(), d.triangles.end(), faces.begin())) {
        return Err(std::string("the surface faces do not start with the cloth triangles"));
    }
    if (!std::is_sorted(edges.begin(), edges.end()) || std::adjacent_find(edges.begin(), edges.end()) != edges.end()) {
        return Err(std::string("the surface edges are not ascending and distinct"));
    }
    for (const std::array<u32, 2> &e : edges) {
        if (e[0] >= e[1] || e[1] >= n) {
            return Err(std::string("a surface edge's ends are not ascending particles"));
        }
    }
    const auto has_edge = [&](u32 a, u32 b) {
        return std::binary_search(edges.begin(), edges.end(), sorted(std::array<u32, 2>{a, b}));
    };
    for (const std::array<u32, 3> &f : faces) {
        for (usize k = 0; k < 3; ++k) {
            if (f[k] >= n || !has_edge(f[k], f[(k + 1) % 3])) {
                return Err(std::string("a surface face names a particle or an edge the surface lacks"));
            }
        }
    }
    for (const std::array<u32, 2> &s : d.segments) {
        if (!has_edge(s[0], s[1])) {
            return Err(std::string("a rod segment is not a surface edge"));
        }
    }
    std::vector<u32> face_corners;
    appendCorners(faces, face_corners);
    std::vector<u32> edge_corners;
    appendCorners(edges, edge_corners);
    if (auto valid = checkAdjacency("surface face", face_corners, 3, adjacency[0], n); !valid) {
        return valid;
    }
    if (auto valid = checkAdjacency("surface edge", edge_corners, 2, adjacency[1], n); !valid) {
        return valid;
    }
    if (!self_contact) {
        return Ok(unit);
    }
    const SelfContactTables &t = *self_contact;
    const usize nodes = faces.empty() ? 0 : (2 * faces.size()) - 1;
    if (t.faces.size() != faces.size() || t.edge_thirds.size() != edges.size() || t.tree_links.size() != nodes ||
        t.tree_heights.size() != nodes) {
        return Err(std::string("the self-contact tables do not match the surface"));
    }
    std::vector<u32> listed_edges(edges.size(), 0);
    std::vector<u32> listed_vertices(n, 0);
    for (usize f = 0; f < faces.size(); ++f) {
        for (usize k = 0; k < 3; ++k) {
            const i32 edge = t.faces[f][1 + k];
            if (edge < 0 || static_cast<usize>(edge) >= edges.size() ||
                edges[static_cast<usize>(edge)] != sorted(std::array<u32, 2>{faces[f][k], faces[f][(k + 1) % 3]})) {
                return Err("surface face " + std::to_string(f) + "'s edge " + std::to_string(k) +
                           " is not the row of its corners");
            }
            listed_edges[static_cast<usize>(edge)] += static_cast<u32>(t.faces[f][4 + k]);
            listed_vertices[faces[f][k]] += static_cast<u32>(t.faces[f][7 + k]);
        }
    }
    for (usize e = 0; e < edges.size(); ++e) {
        if (listed_edges[e] != (t.edge_thirds[e][0] >= 0 ? 1U : 0U)) {
            return Err("surface edge " + std::to_string(e) + " is not listed by exactly one face");
        }
    }
    for (u32 v = 0; v < n; ++v) {
        const bool on_face = adjacency[0].offsets[v + 1] > adjacency[0].offsets[v];
        if (listed_vertices[v] != (on_face ? 1U : 0U)) {
            return Err("surface vertex " + std::to_string(v) + " is not listed by exactly one face");
        }
    }
    if (t.neighbor_offsets.size() != n + 1 || t.neighbor_offsets.back() != t.neighbors.size() ||
        t.neighbors.size() != 2 * edges.size()) {
        return Err(std::string("the surface neighbors are not a CSR of the edges' ends"));
    }
    std::vector<bool> seen(faces.size(), false);
    for (usize node = 0; node < nodes; ++node) {
        const auto [escape, face] = t.tree_links[node];
        if (face >= 0) {
            if (static_cast<usize>(face) >= faces.size() || seen[static_cast<usize>(face)] ||
                escape != static_cast<i32>(node + 1) || t.tree_heights[node] != 0) {
                return Err("surface tree node " + std::to_string(node) + " is no leaf of a new face");
            }
            seen[static_cast<usize>(face)] = true;
            continue;
        }
        if (node + 1 >= nodes) {
            return Err("surface tree node " + std::to_string(node) + " has no children");
        }
        const usize right = static_cast<usize>(t.tree_links[node + 1][0]);
        if (right >= nodes || t.tree_links[right][0] != escape ||
            t.tree_heights[node] != 1 + std::max(t.tree_heights[node + 1], t.tree_heights[right])) {
            return Err("surface tree node " + std::to_string(node) + " does not hold its two children");
        }
    }
    return Ok(unit);
}

std::vector<u32> DeformableDerivation::corners(ElementKind kind) const {
    std::vector<u32> out;
    switch (kind) {
    case ElementKind::Springs:
        appendCorners(springs, out);
        break;
    case ElementKind::Triangles:
        appendCorners(triangles, out);
        break;
    case ElementKind::Hinges:
        appendCorners(hinges, out);
        break;
    case ElementKind::Tets:
        appendCorners(tets, out);
        break;
    case ElementKind::Rods:
        appendCorners(rods, out);
        break;
    }
    return out;
}

Result<Unit, std::string> DeformableDerivation::validate() const {
    static constexpr std::array<const char *, element_kinds> names = {"springs", "triangles", "hinges", "tets", "rods"};
    const u32 n = particles;
    if (n == 0) {
        return Err(std::string("a deformable has particles"));
    }
    if (hinge_faces.size() != hinges.size()) {
        return Err(std::string("the hinges' faces do not match the hinges"));
    }
    for (const std::array<u32, 2> &faces : hinge_faces) {
        if (faces[0] >= triangles.size() || faces[1] >= triangles.size()) {
            return Err(std::string("a hinge names a triangle that does not exist"));
        }
    }
    for (const std::array<u32, 2> &s : segments) {
        if (s[0] >= n || s[1] >= n) {
            return Err(std::string("rod segments name particles outside the pool"));
        }
    }
    if (colors.size() != n || color_vertices.size() != n) {
        return Err(std::string("the coloring does not span the particles"));
    }
    for (usize kind = 0; kind < element_kinds; ++kind) {
        const u32 per = element_corners[kind];
        const std::vector<u32> flat = corners(static_cast<ElementKind>(kind));
        for (usize e = 0; e < flat.size(); e += per) {
            for (u32 a = 0; a < per; ++a) {
                if (flat[e + a] >= n) {
                    return Err(std::string(names[kind]) + " name particles outside the pool");
                }
                for (u32 b = 0; b < a; ++b) {
                    if (colors[flat[e + a]] == colors[flat[e + b]]) {
                        return Err(std::string("two vertices of one of the ") + names[kind] + " share a color");
                    }
                }
            }
        }
        if (auto valid = checkAdjacency(names[kind], flat, per, adjacency[kind], n); !valid) {
            return valid;
        }
    }
    if (auto valid = surface.validate(*this); !valid) {
        return valid;
    }
    if (color_offsets.empty() || color_offsets.front() != 0 || color_offsets.back() != n) {
        return Err(std::string("the color ranges do not cover the particles"));
    }
    for (usize c = 0; c + 1 < color_offsets.size(); ++c) {
        if (color_offsets[c + 1] <= color_offsets[c]) {
            return Err("color " + std::to_string(c) + " has no vertex");
        }
        for (u32 i = color_offsets[c]; i < color_offsets[c + 1]; ++i) {
            if (color_vertices[i] >= n || colors[color_vertices[i]] != c) {
                return Err("color " + std::to_string(c) + "'s range holds a vertex of another color");
            }
            if (i > color_offsets[c] && color_vertices[i] <= color_vertices[i - 1]) {
                return Err("color " + std::to_string(c) + "'s vertices are not ascending");
            }
        }
    }
    return Ok(unit);
}

Result<DeformableDerivation, std::string> deriveCloth(const std::vector<Eigen::Vector3d> &positions,
                                                      const std::vector<std::array<u32, 3>> &triangles) {
    if (positions.empty() || triangles.empty()) {
        return Err(std::string("a cloth has points and triangles"));
    }
    for (const std::array<u32, 3> &t : triangles) {
        if (t[0] >= positions.size() || t[1] >= positions.size() || t[2] >= positions.size()) {
            return Err(std::string("a cloth triangle names a point that does not exist"));
        }
        const Eigen::Vector3d e1 = positions[t[1]] - positions[t[0]];
        const f64 length = e1.norm();
        if (!(length > 0.0) || !(e1.cross(positions[t[2]] - positions[t[0]]).norm() > 1e-12 * length * length)) {
            return Err(std::string("a cloth triangle is degenerate at rest"));
        }
    }
    DeformableDerivation d;
    d.particles = static_cast<u32>(positions.size());
    d.triangles = triangles;
    if (auto hinged = interiorHinges(triangles, d); !hinged) {
        return Err(std::move(hinged).unwrap_err());
    }
    return finish(std::move(d), positions);
}

Result<DeformableDerivation, std::string> deriveSolid(const geometry::TetMesh &mesh) {
    const std::vector<Eigen::Vector3d> &p = mesh.positions();
    for (const std::array<u32, 4> &t : mesh.tets()) {
        Eigen::Matrix3d columns;
        columns << p[t[1]] - p[t[0]], p[t[2]] - p[t[0]], p[t[3]] - p[t[0]];
        const f64 scale = columns.colwise().norm().maxCoeff();
        if (!(std::abs(columns.determinant()) / 6.0 > 1e-12 * scale * scale * scale)) {
            return Err(std::string("a tet is degenerate at rest"));
        }
    }
    DeformableDerivation d;
    d.particles = static_cast<u32>(mesh.pointCount());
    d.tets = mesh.tets();
    return finish(std::move(d), p);
}

Result<DeformableDerivation, std::string> deriveRod(const geometry::Polyline &line) {
    DeformableDerivation d;
    d.particles = static_cast<u32>(line.pointCount());
    const std::vector<u32> &offsets = line.offsets();
    for (usize s = 0; s + 1 < offsets.size(); ++s) {
        for (u32 a = offsets[s]; a + 1 < offsets[s + 1]; ++a) {
            d.springs.push_back({a, a + 1});
            d.segments.push_back({a, a + 1});
        }
        for (u32 a = offsets[s] + 1; a + 1 < offsets[s + 1]; ++a) {
            d.rods.push_back({a - 1, a, a + 1});
        }
    }
    return finish(std::move(d), line.positions());
}

std::vector<u32> pointsInBoxes(const std::vector<Eigen::Vector3d> &points,
                               const std::vector<geometry::AxisAlignedBound3d> &boxes) {
    std::vector<u32> held;
    for (u32 i = 0; i < points.size(); ++i) {
        const Eigen::Vector3d widen = Eigen::Vector3d::Constant(1e-6 * std::max(1.0, points[i].cwiseAbs().maxCoeff()));
        for (const geometry::AxisAlignedBound3d &box : boxes) {
            const Eigen::Vector3d low = box.minVertex() - widen;
            const Eigen::Vector3d high = box.maxVertex() + widen;
            if ((points[i].array() >= low.array()).all() && (points[i].array() <= high.array()).all()) {
                held.push_back(i);
                break;
            }
        }
    }
    return held;
}

Result<geometry::MeshEmbedding, std::string> embedOnSheet(const std::vector<Eigen::Vector3d> &particles,
                                                          const std::vector<std::array<u32, 3>> &triangles,
                                                          const geometry::UvSurface &render) {
    for (const std::array<u32, 3> &t : triangles) {
        if (t[0] >= particles.size() || t[1] >= particles.size() || t[2] >= particles.size()) {
            return Err(std::string("a sheet triangle names a particle that does not exist"));
        }
    }
    if (triangles.empty()) {
        return Err(std::string("a sheet embedding needs the sheet's triangles"));
    }
    return embed(particles, render, [&](const Eigen::Vector3d &point, geometry::MeshEmbedding &e, usize i) {
        f64 best = std::numeric_limits<f64>::infinity();
        for (const std::array<u32, 3> &t : triangles) {
            const Eigen::Vector3d &a = particles[t[0]];
            const Eigen::Vector3d closest =
                geometry::closestPointOnTriangle(point, a, particles[t[1]], particles[t[2]]);
            const f64 distance = (closest - point).squaredNorm();
            if (distance < best) {
                best = distance;
                const Eigen::Vector3d w = triangleWeights(point, a, particles[t[1]], particles[t[2]]);
                e.corners[i] = Eigen::Vector4i(static_cast<i32>(t[0]), static_cast<i32>(t[1]), static_cast<i32>(t[2]),
                                               static_cast<i32>(t[0]));
                e.weights[i] =
                    Eigen::Vector4f(static_cast<f32>(w[0]), static_cast<f32>(w[1]), static_cast<f32>(w[2]), 0.0F);
                e.offsets[i] = (point - closest).cast<f32>();
            }
        }
    });
}

Result<geometry::MeshEmbedding, std::string> embedInSolid(const geometry::TetMesh &mesh,
                                                          const geometry::UvSurface &render) {
    return embed(mesh.positions(), render, [&](const Eigen::Vector3d &point, geometry::MeshEmbedding &e, usize i) {
        const geometry::TetLocation at = mesh.enclosing(point);
        const std::array<u32, 4> &tet = mesh.tets()[at.tet];
        e.corners[i] = Eigen::Vector4i(static_cast<i32>(tet[0]), static_cast<i32>(tet[1]), static_cast<i32>(tet[2]),
                                       static_cast<i32>(tet[3]));
        e.weights[i] = at.weights.cast<f32>();
    });
}

Result<geometry::MeshEmbedding, std::string> embedOnRod(const geometry::Polyline &line,
                                                        const geometry::UvSurface &render) {
    const std::vector<Eigen::Vector3d> &x = line.positions();
    const std::vector<u32> &offsets = line.offsets();
    // Per point the strand's neighbors its tangent runs between, the point itself at a strand's ends.
    std::vector<std::array<u32, 2>> around(x.size());
    for (usize s = 0; s + 1 < offsets.size(); ++s) {
        for (u32 v = offsets[s]; v < offsets[s + 1]; ++v) {
            around[v] = {v == offsets[s] ? v : v - 1, v + 1 == offsets[s + 1] ? v : v + 1};
        }
    }
    return embed(x, render, [&](const Eigen::Vector3d &point, geometry::MeshEmbedding &e, usize i) {
        const geometry::PolylineLocation near = line.nearest(point);
        u32 best = near.segment;
        f64 best_distance = std::numeric_limits<f64>::infinity();
        for (u32 v : {near.segment, near.segment + 1}) {
            const Eigen::Vector3d axis = x[around[v][1]] - x[around[v][0]];
            const f64 distance = std::abs((point - x[v]).dot(axis / axis.norm()));
            if (distance < best_distance) {
                best_distance = distance;
                best = v;
            }
        }
        e.corners[i] = Eigen::Vector4i(static_cast<i32>(best), static_cast<i32>(around[best][0]),
                                       static_cast<i32>(around[best][1]), static_cast<i32>(best));
        e.offsets[i] = (point - x[best]).cast<f32>();
        e.axes[i] = (x[around[best][1]] - x[around[best][0]]).cast<f32>();
    });
}

Result<Unit, std::string> DerivedDeformableAsset::validate() const {
    if (auto valid = derivation.validate(); !valid) {
        return valid;
    }
    if (rest.size() != derivation.particles) {
        return Err("the rest points are " + std::to_string(rest.size()) + ", not the derivation's " +
                   std::to_string(derivation.particles) + " particles");
    }
    if (std::any_of(rest.begin(), rest.end(), [](const Eigen::Vector3d &point) { return !point.allFinite(); })) {
        return Err(std::string("a rest point is not finite"));
    }
    for (usize r = 0; r < embeddings.size(); ++r) {
        if (embeddings[r].particles != derivation.particles) {
            return Err("embedding " + std::to_string(r) + " is over " + std::to_string(embeddings[r].particles) +
                       " particles, not the derivation's " + std::to_string(derivation.particles));
        }
        if (auto valid = embeddings[r].validate(); !valid) {
            return Err("embedding " + std::to_string(r) + ": " + valid.unwrap_err());
        }
    }
    return Ok(unit);
}

namespace {

template <typename T, usize N> void putRows(BinarySerializer &out, const std::vector<std::array<T, N>> &rows) {
    std::vector<T> flat;
    flat.reserve(rows.size() * N);
    for (const std::array<T, N> &row : rows) {
        flat.insert(flat.end(), row.begin(), row.end());
    }
    out << flat;
}

template <usize N, typename T = u32> std::vector<std::array<T, N>> takeRows(ArtifactDecoder &in) {
    const auto flat = in.take<std::vector<T>>();
    if (flat.size() % N != 0) {
        in.fail("a table's values are not " + std::to_string(N) + " per row");
        return {};
    }
    std::vector<std::array<T, N>> rows(flat.size() / N);
    for (usize r = 0; r < rows.size(); ++r) {
        std::copy_n(flat.begin() + static_cast<std::ptrdiff_t>(N * r), N, rows[r].begin());
    }
    return rows;
}

void putSurface(BinarySerializer &out, const DeformableSurface &s) {
    putRows(out, s.faces);
    putRows(out, s.edges);
    for (const VertexAdjacency &adjacency : s.adjacency) {
        out << adjacency.offsets;
        putRows(out, adjacency.entries);
    }
    out << static_cast<u8>(s.self_contact ? 1 : 0);
    if (s.self_contact) {
        const SelfContactTables &t = *s.self_contact;
        putRows(out, t.faces);
        putRows(out, t.edge_thirds);
        out << t.neighbor_offsets << t.neighbors;
        putRows(out, t.tree_links);
        out << t.tree_heights;
    }
}

void takeSurface(ArtifactDecoder &in, DeformableSurface &s) {
    s.faces = takeRows<3>(in);
    s.edges = takeRows<2>(in);
    for (VertexAdjacency &adjacency : s.adjacency) {
        adjacency.offsets = in.take<std::vector<u32>>();
        adjacency.entries = takeRows<2>(in);
    }
    s.self_contact = none;
    if (in.take<u8>() != 0) {
        SelfContactTables t;
        t.faces = takeRows<SelfContactTables::face_fields, i32>(in);
        t.edge_thirds = takeRows<2, i32>(in);
        t.neighbor_offsets = in.take<std::vector<u32>>();
        t.neighbors = in.take<std::vector<u32>>();
        t.tree_links = takeRows<2, i32>(in);
        t.tree_heights = in.take<std::vector<u32>>();
        s.self_contact = std::move(t);
    }
}

} // namespace

Result<Unit, std::string> encode(BinarySerializer &out, const DerivedDeformableAsset &derived) {
    const DeformableDerivation &d = derived.derivation;
    out << d.particles;
    putRows(out, d.springs);
    putRows(out, d.triangles);
    putRows(out, d.hinges);
    putRows(out, d.hinge_faces);
    putRows(out, d.tets);
    putRows(out, d.rods);
    putRows(out, d.segments);
    for (const VertexAdjacency &adjacency : d.adjacency) {
        out << adjacency.offsets;
        putRows(out, adjacency.entries);
    }
    out << d.colors << d.color_vertices << d.color_offsets;
    putSurface(out, d.surface);
    out << derived.rest;
    putCount(out, derived.embeddings.size());
    for (const geometry::MeshEmbedding &e : derived.embeddings) {
        out << e.corners << e.weights << e.offsets << e.axes << e.rings;
    }
    return Ok(unit);
}

void decode(ArtifactDecoder &in, DerivedDeformableAsset &derived) {
    DeformableDerivation &d = derived.derivation;
    d.particles = in.take<u32>();
    d.springs = takeRows<2>(in);
    d.triangles = takeRows<3>(in);
    d.hinges = takeRows<4>(in);
    d.hinge_faces = takeRows<2>(in);
    d.tets = takeRows<4>(in);
    d.rods = takeRows<3>(in);
    d.segments = takeRows<2>(in);
    for (VertexAdjacency &adjacency : d.adjacency) {
        adjacency.offsets = in.take<std::vector<u32>>();
        adjacency.entries = takeRows<2>(in);
    }
    d.colors = in.take<std::vector<u32>>();
    d.color_vertices = in.take<std::vector<u32>>();
    d.color_offsets = in.take<std::vector<u32>>();
    takeSurface(in, d.surface);
    derived.rest = in.take<std::vector<Eigen::Vector3d>>();
    derived.embeddings.resize(in.count());
    for (geometry::MeshEmbedding &e : derived.embeddings) {
        e.particles = d.particles;
        e.corners = in.take<std::vector<Eigen::Vector4i>>();
        e.weights = in.take<std::vector<Eigen::Vector4f>>();
        e.offsets = in.take<std::vector<Eigen::Vector3f>>();
        e.axes = in.take<std::vector<Eigen::Vector3f>>();
        e.rings = in.take<std::vector<Eigen::Vector4i>>();
    }
}

} // namespace vernon::physics
