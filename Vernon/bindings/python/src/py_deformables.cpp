#include "py_deformables.h"

#include "asset/artifact.h"
#include "geometry/algorithm/simulation_generators.h"
#include "geometry/algorithm/tetrahedralize.h"
#include "physics/deformable_derivation.h"

#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/string.h>

#include <array>
#include <string>
#include <utility>
#include <vector>

namespace nb = nanobind;
using vernon::f32;
using vernon::f64;
using vernon::i32;
using vernon::i64;
using vernon::u32;
using vernon::usize;
namespace geometry = vernon::geometry;
namespace physics = vernon::physics;

namespace {

template <typename T, int Columns>
using In = nb::ndarray<const T, nb::shape<-1, Columns>, nb::c_contig, nb::device::cpu>;
template <typename T> using Column = nb::ndarray<const T, nb::shape<-1>, nb::c_contig, nb::device::cpu>;
template <typename T> using Out = nb::ndarray<nb::numpy, T>;

template <typename T> T checked(vernon::Result<T, std::string> result) {
    if (!result) {
        throw nb::value_error(result.unwrap_err().c_str());
    }
    return std::move(result).unwrap();
}

template <int N, typename V> std::vector<V> rows(const In<f64, N> &array) {
    std::vector<V> out(array.shape(0));
    for (usize i = 0; i < out.size(); ++i) {
        for (int k = 0; k < N; ++k) {
            out[i][k] = array(i, k);
        }
    }
    return out;
}

std::vector<Eigen::Vector3d> points(const In<f64, 3> &array) { return rows<3, Eigen::Vector3d>(array); }
std::vector<Eigen::Vector2d> uvs(const In<f64, 2> &array) { return rows<2, Eigen::Vector2d>(array); }

template <usize N> std::vector<std::array<u32, N>> indices(const In<i64, static_cast<int>(N)> &array) {
    std::vector<std::array<u32, N>> out(array.shape(0));
    for (usize i = 0; i < out.size(); ++i) {
        for (usize k = 0; k < N; ++k) {
            const i64 value = array(i, k);
            if (value < 0) {
                throw nb::value_error("an index is negative");
            }
            out[i][k] = static_cast<u32>(value);
        }
    }
    return out;
}

std::vector<u32> column(const Column<i64> &array) {
    std::vector<u32> out(array.shape(0));
    for (usize i = 0; i < out.size(); ++i) {
        if (array(i) < 0) {
            throw nb::value_error("an index is negative");
        }
        out[i] = static_cast<u32>(array(i));
    }
    return out;
}

template <typename T> Out<T> owned(std::vector<T> data, std::initializer_list<usize> shape) {
    auto *held = new std::vector<T>(std::move(data));
    nb::capsule owner(held, [](void *p) noexcept { delete static_cast<std::vector<T> *>(p); });
    return Out<T>(held->data(), shape, owner);
}

/// Rows of any fixed-size vector or array of `width` values as an (n, width) array of `T`.
template <typename T, typename Row> Out<T> table(const std::vector<Row> &values, usize width) {
    std::vector<T> flat;
    flat.reserve(values.size() * width);
    for (const Row &row : values) {
        for (usize k = 0; k < width; ++k) {
            flat.push_back(static_cast<T>(row[static_cast<Eigen::Index>(k)]));
        }
    }
    return owned(std::move(flat), {values.size(), width});
}

template <typename T, typename V, usize N> Out<T> table(const std::vector<std::array<V, N>> &values) {
    std::vector<T> flat;
    flat.reserve(values.size() * N);
    for (const std::array<V, N> &row : values) {
        flat.insert(flat.end(), row.begin(), row.end());
    }
    return owned(std::move(flat), {values.size(), N});
}

Out<i64> list(const std::vector<u32> &values) {
    return owned(std::vector<i64>(values.begin(), values.end()), {values.size()});
}

nb::dict tetMesh(const geometry::TetMesh &mesh) {
    nb::dict out;
    out["positions"] = table<f64>(mesh.positions(), 3);
    out["tets"] = table<i64>(mesh.tets());
    return out;
}

geometry::TetMesh tetMesh(const In<f64, 3> &positions, const In<i64, 4> &tets) {
    return checked(geometry::TetMesh::create(points(positions), indices<4>(tets)));
}

geometry::Polyline polyline(const In<f64, 3> &positions, const Column<i64> &offsets) {
    return checked(geometry::Polyline::create(points(positions), column(offsets)));
}

nb::dict derivation(const physics::DeformableDerivation &d) {
    static constexpr std::array<const char *, physics::element_kinds> names = {"springs", "triangles", "hinges", "tets",
                                                                               "rods"};
    nb::dict elements;
    elements["springs"] = table<i64>(d.springs);
    elements["triangles"] = table<i64>(d.triangles);
    elements["hinges"] = table<i64>(d.hinges);
    elements["tets"] = table<i64>(d.tets);
    elements["rods"] = table<i64>(d.rods);
    nb::dict adjacency;
    for (usize kind = 0; kind < physics::element_kinds; ++kind) {
        adjacency[names[kind]] = nb::make_tuple(list(d.adjacency[kind].offsets), table<i64>(d.adjacency[kind].entries));
    }
    nb::dict out;
    out["particles"] = d.particles;
    out["elements"] = elements;
    out["hinge_faces"] = table<i64>(d.hinge_faces);
    out["segments"] = table<i64>(d.segments);
    out["adjacency"] = adjacency;
    out["colors"] = list(d.colors);
    out["color_vertices"] = list(d.color_vertices);
    out["color_offsets"] = list(d.color_offsets);
    const physics::DeformableSurface &s = d.surface;
    nb::dict surface;
    surface["faces"] = table<i64>(s.faces);
    surface["edges"] = table<i64>(s.edges);
    surface["adjacency"] =
        nb::make_tuple(nb::make_tuple(list(s.adjacency[0].offsets), table<i64>(s.adjacency[0].entries)),
                       nb::make_tuple(list(s.adjacency[1].offsets), table<i64>(s.adjacency[1].entries)));
    if (s.self_contact) {
        const physics::SelfContactTables &t = *s.self_contact;
        nb::dict tables;
        tables["faces"] = table<i64>(t.faces);
        tables["edge_thirds"] = table<i64>(t.edge_thirds);
        tables["neighbor_offsets"] = list(t.neighbor_offsets);
        tables["neighbors"] = list(t.neighbors);
        tables["tree_links"] = table<i64>(t.tree_links);
        tables["tree_heights"] = list(t.tree_heights);
        surface["self_contact"] = tables;
    } else {
        surface["self_contact"] = nb::none();
    }
    out["surface"] = surface;
    return out;
}

nb::dict surface(const geometry::UvSurface &s) {
    nb::dict out;
    out["positions"] = table<f64>(s.positions, 3);
    out["uvs"] = table<f64>(s.uvs, 2);
    out["triangles"] = table<i64>(s.triangles);
    return out;
}

geometry::UvSurface surface(const In<f64, 3> &positions, const In<f64, 2> &surface_uvs, const In<i64, 3> &triangles) {
    geometry::UvSurface s;
    s.positions = points(positions);
    s.uvs = uvs(surface_uvs);
    s.triangles = indices<3>(triangles);
    if (auto valid = s.validate(); !valid) {
        throw nb::value_error(valid.unwrap_err().c_str());
    }
    return s;
}

nb::dict embedding(const geometry::MeshEmbedding &e) {
    nb::dict out;
    out["corners"] = table<i64>(e.corners, 4);
    out["weights"] = table<f64>(e.weights, 4);
    out["offsets"] = table<f64>(e.offsets, 3);
    out["axes"] = table<f64>(e.axes, 3);
    out["rings"] = table<i64>(e.rings, 4);
    return out;
}

} // namespace

namespace vernon {

void bindDeformables(nb::module_ m) {
    m.def(
        "grid_sheet",
        [](std::array<f64, 2> size, std::array<u32, 2> cells, std::array<f64, 3> origin, std::array<u32, 2> axes,
           u32 strips, f64 gap) {
            geometry::SheetGrid grid;
            grid.size = Eigen::Vector2d(size[0], size[1]);
            grid.cells = cells;
            grid.origin = Eigen::Vector3d(origin[0], origin[1], origin[2]);
            grid.axes = axes;
            grid.strips = strips;
            grid.gap = gap;
            return surface(checked(geometry::gridSheet(grid)));
        },
        nb::arg("size"), nb::arg("cells"), nb::arg("origin"), nb::arg("axes"), nb::arg("strips") = 1,
        nb::arg("gap") = 0.0);
    m.def(
        "box_tets",
        [](std::array<f64, 3> size, std::array<u32, 3> cells, std::array<f64, 3> origin) {
            return tetMesh(checked(geometry::boxTets(Eigen::Vector3d(size[0], size[1], size[2]), cells,
                                                     Eigen::Vector3d(origin[0], origin[1], origin[2]))));
        },
        nb::arg("size"), nb::arg("cells"), nb::arg("origin"));
    m.def(
        "line",
        [](std::array<f64, 3> from, std::array<f64, 3> to, u32 segments) {
            return table<f64>(checked(geometry::linePolyline(Eigen::Vector3d(from[0], from[1], from[2]),
                                                             Eigen::Vector3d(to[0], to[1], to[2]), segments))
                                  .positions(),
                              3);
        },
        nb::arg("start"), nb::arg("end"), nb::arg("segments"));
    m.def(
        "winding_numbers",
        [](const In<f64, 3> &queries, const In<f64, 3> &surface, const In<i64, 3> &triangles) {
            return owned(geometry::windingNumbers(points(queries), points(surface), indices<3>(triangles)),
                         {static_cast<usize>(queries.shape(0))});
        },
        nb::arg("queries"), nb::arg("points"), nb::arg("triangles"), nb::call_guard<nb::gil_scoped_release>());
    m.def(
        "tetrahedralize",
        [](const In<f64, 3> &surface, const In<i64, 3> &triangles, f64 cell, const In<f64, 3> &anchors) {
            return tetMesh(
                checked(geometry::tetrahedralize(points(surface), indices<3>(triangles), cell, points(anchors))));
        },
        nb::arg("points"), nb::arg("triangles"), nb::arg("cell"), nb::arg("anchors"));
    m.def(
        "derive_cloth",
        [](const In<f64, 3> &positions, const In<i64, 3> &triangles) {
            return derivation(checked(physics::deriveCloth(points(positions), indices<3>(triangles))));
        },
        nb::arg("positions"), nb::arg("triangles"));
    m.def(
        "derive_solid",
        [](const In<f64, 3> &positions, const In<i64, 4> &tets) {
            return derivation(checked(physics::deriveSolid(tetMesh(positions, tets))));
        },
        nb::arg("positions"), nb::arg("tets"));
    m.def(
        "derive_rod",
        [](const In<f64, 3> &positions, const Column<i64> &offsets) {
            return derivation(checked(physics::deriveRod(polyline(positions, offsets))));
        },
        nb::arg("positions"), nb::arg("offsets"));
    m.def(
        "points_in_boxes",
        [](const In<f64, 3> &query, const In<f64, 3> &lows, const In<f64, 3> &highs) {
            if (lows.shape(0) != highs.shape(0)) {
                throw nb::value_error("the boxes' lows and highs differ in count");
            }
            const std::vector<Eigen::Vector3d> low = points(lows);
            const std::vector<Eigen::Vector3d> high = points(highs);
            std::vector<geometry::AxisAlignedBound3d> boxes;
            for (usize b = 0; b < low.size(); ++b) {
                boxes.emplace_back(low[b], high[b]);
            }
            return list(physics::pointsInBoxes(points(query), boxes));
        },
        nb::arg("points"), nb::arg("lows"), nb::arg("highs"));
    m.def(
        "two_sided",
        [](const In<f64, 3> &positions, const In<f64, 2> &surface_uvs, const In<i64, 3> &triangles) {
            return surface(geometry::twoSided(surface(positions, surface_uvs, triangles)));
        },
        nb::arg("positions"), nb::arg("uvs"), nb::arg("triangles"));
    m.def(
        "boundary_surface",
        [](const In<f64, 3> &positions, const In<i64, 4> &tets) {
            return surface(geometry::boundarySurface(tetMesh(positions, tets)));
        },
        nb::arg("positions"), nb::arg("tets"));
    m.def(
        "tube_surface",
        [](const In<f64, 3> &positions, const Column<i64> &offsets, f64 radius) {
            return surface(checked(geometry::tubeSurface(polyline(positions, offsets), radius)));
        },
        nb::arg("positions"), nb::arg("offsets"), nb::arg("radius"));
    m.def(
        "embed_on_sheet",
        [](const In<f64, 3> &particles, const In<i64, 3> &triangles, const In<f64, 3> &render_points,
           const In<f64, 2> &render_uvs, const In<i64, 3> &render_triangles) {
            return embedding(checked(physics::embedOnSheet(points(particles), indices<3>(triangles),
                                                           surface(render_points, render_uvs, render_triangles))));
        },
        nb::arg("particles"), nb::arg("triangles"), nb::arg("points"), nb::arg("uvs"), nb::arg("render_triangles"));
    m.def(
        "embed_in_solid",
        [](const In<f64, 3> &positions, const In<i64, 4> &tets, const In<f64, 3> &render_points,
           const In<f64, 2> &render_uvs, const In<i64, 3> &render_triangles) {
            return embedding(checked(
                physics::embedInSolid(tetMesh(positions, tets), surface(render_points, render_uvs, render_triangles))));
        },
        nb::arg("positions"), nb::arg("tets"), nb::arg("points"), nb::arg("uvs"), nb::arg("render_triangles"));
    m.def(
        "embed_on_rod",
        [](const In<f64, 3> &positions, const Column<i64> &offsets, const In<f64, 3> &render_points,
           const In<f64, 2> &render_uvs, const In<i64, 3> &render_triangles) {
            return embedding(checked(physics::embedOnRod(polyline(positions, offsets),
                                                         surface(render_points, render_uvs, render_triangles))));
        },
        nb::arg("positions"), nb::arg("offsets"), nb::arg("points"), nb::arg("uvs"), nb::arg("render_triangles"));
    m.def(
        "read_derived",
        [](const std::string &path) {
            const physics::DerivedDeformableAsset derived =
                checked(vernon::readArtifact<physics::DerivedDeformableAsset>(path));
            nb::list embeddings;
            for (const geometry::MeshEmbedding &e : derived.embeddings) {
                embeddings.append(embedding(e));
            }
            nb::dict out;
            out["derivation"] = derivation(derived.derivation);
            out["rest"] = table<f64>(derived.rest, 3);
            out["embeddings"] = embeddings;
            return out;
        },
        nb::arg("path"));
}

} // namespace vernon
