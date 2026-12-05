#include "py_planar.h"

#include "pcg/layout/planar_area.h"
#include "pcg/layout/road_areas.h"

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/tuple.h>
#include <nanobind/stl/vector.h>

#include <algorithm>
#include <array>
#include <optional>
#include <string>
#include <tuple>
#include <utility>

namespace nb = nanobind;
using vernon::f64;
using vernon::i64;
using vernon::usize;
using vernon::pcg::AreaJoin;
using vernon::pcg::LineCap;
using vernon::pcg::PlanarArea;
using vernon::pcg::PlanarLines;
using vernon::pcg::Point2;
using vernon::pcg::Polyline2;
using vernon::pcg::RoadAreas;
using vernon::pcg::RoadLayer;
using vernon::pcg::RoadPlan;

namespace {

using Points = nb::ndarray<const f64, nb::shape<-1, 2>, nb::c_contig, nb::device::cpu>;
using Array = nb::ndarray<nb::numpy, f64>;
using Mask = nb::ndarray<nb::numpy, bool, nb::ndim<1>>;

Polyline2 polyline(const Points &array) {
    Polyline2 out(array.shape(0));
    for (usize i = 0; i < out.size(); ++i) {
        out[i] = {array(i, 0), array(i, 1)};
    }
    return out;
}

std::vector<Polyline2> polylines(const std::vector<Points> &arrays) {
    std::vector<Polyline2> out;
    out.reserve(arrays.size());
    for (const Points &a : arrays) {
        out.push_back(polyline(a));
    }
    return out;
}

template <typename T> Array owned(std::vector<T> data, std::initializer_list<usize> shape) {
    auto *held = new std::vector<T>(std::move(data));
    nb::capsule owner(held, [](void *p) noexcept { delete static_cast<std::vector<T> *>(p); });
    return Array(held->data(), shape, owner);
}

Array array(const Polyline2 &line) {
    std::vector<f64> flat;
    flat.reserve(line.size() * 2);
    for (const Point2 &p : line) {
        flat.push_back(p[0]);
        flat.push_back(p[1]);
    }
    const usize n = line.size();
    return owned(std::move(flat), {n, 2});
}

std::vector<Array> arrays(const std::vector<Polyline2> &lines) {
    std::vector<Array> out;
    out.reserve(lines.size());
    for (const Polyline2 &line : lines) {
        out.push_back(array(line));
    }
    return out;
}

template <typename Test> Mask mask(usize count, Test &&test) {
    auto *flags = new bool[count];
    for (usize i = 0; i < count; ++i) {
        flags[i] = test(i);
    }
    nb::capsule owner(flags, [](void *p) noexcept { delete[] static_cast<bool *>(p); });
    return Mask(flags, {count}, owner);
}

using State = std::vector<std::vector<i64>>;

State stateOf(const PlanarArea &area) {
    State out;
    for (const auto &path : area.paths()) {
        std::vector<i64> flat;
        flat.reserve(path.size() * 2);
        for (const auto &p : path) {
            flat.push_back(p.x);
            flat.push_back(p.y);
        }
        out.push_back(std::move(flat));
    }
    return out;
}

PlanarArea areaOf(const State &state) {
    Clipper2Lib::Paths64 paths;
    for (const std::vector<i64> &flat : state) {
        Clipper2Lib::Path64 path;
        for (usize k = 0; k + 1 < flat.size(); k += 2) {
            path.emplace_back(flat[k], flat[k + 1]);
        }
        paths.push_back(std::move(path));
    }
    return PlanarArea::ofPaths(std::move(paths));
}

// (points, half_width, reach, sidewalk_left, sidewalk_right, style, marking, span, elevated)
using WayRow = std::tuple<Points, f64, f64, bool, bool, vernon::i32, vernon::i32, bool, bool>;
// (way, index, step, direction x, direction y, reach)
using ArmRow = std::tuple<usize, usize, vernon::i32, f64, f64, f64>;
using JunctionRow = std::tuple<f64, f64, std::vector<ArmRow>>;
using MedianRow = std::tuple<usize, usize, std::vector<PlanarArea>>;

RoadPlan roadPlan(const std::vector<WayRow> &way_rows, const std::vector<JunctionRow> &junction_rows,
                  std::vector<MedianRow> median_rows) {
    std::vector<vernon::pcg::RoadWay> ways;
    ways.reserve(way_rows.size());
    for (const auto &[points, half_width, reach, left, right, style, marking, span, elevated] : way_rows) {
        ways.push_back({polyline(points), half_width, reach, left, right, style, marking, span, elevated});
    }
    std::vector<vernon::pcg::RoadJunction> junctions;
    junctions.reserve(junction_rows.size());
    for (const auto &[x, y, arm_rows] : junction_rows) {
        vernon::pcg::RoadJunction junction{{x, y}, {}};
        for (const auto &[way, index, step, dx, dy, reach] : arm_rows) {
            junction.arms.push_back({way, index, step, {dx, dy}, reach});
        }
        junctions.push_back(std::move(junction));
    }
    std::vector<vernon::pcg::RoadMedian> medians;
    medians.reserve(median_rows.size());
    for (auto &[a, b, strips] : median_rows) {
        medians.push_back({a, b, std::move(strips)});
    }
    auto plan = RoadPlan::of(std::move(ways), std::move(junctions), std::move(medians));
    if (plan.is_err()) {
        throw nb::value_error(plan.unwrap_err().c_str());
    }
    return std::move(plan).unwrap();
}

nb::tuple pyAreas(RoadAreas &&areas) {
    nb::object elevated = nb::none();
    if (areas.elevated.has_value()) {
        elevated = nb::cast(std::move(areas.elevated).unwrap());
    }
    return nb::make_tuple(nb::cast(std::move(areas.ground)), elevated);
}

} // namespace

void vernon::bindPlanar(nb::module_ m) {
    nb::class_<PlanarLines>(m, "Lines", "Polylines in meters, each piece running the way its line was given.")
        .def(
            "__init__",
            [](PlanarLines *self, const std::vector<Points> &lines) {
                new (self) PlanarLines(PlanarLines::of(polylines(lines)));
            },
            nb::arg("lines") = std::vector<Points>{})
        .def("intersection", &PlanarLines::inside, nb::arg("area"), "The pieces inside the area, its boundary too.")
        .def("difference", &PlanarLines::outside, nb::arg("area"), "The pieces outside the area.")
        .def(
            "clipped",
            [](const PlanarLines &lines, f64 x0, f64 y0, f64 x1, f64 y1) { return lines.clipped({x0, y0}, {x1, y1}); },
            nb::arg("x0"), nb::arg("y0"), nb::arg("x1"), nb::arg("y1"), "The pieces inside the box.")
        .def("merged", &PlanarLines::merged, "Pieces joined end to start where exactly two meet.")
        .def_prop_ro("is_empty", &PlanarLines::empty)
        .def_prop_ro("length", &PlanarLines::length)
        .def("lines", [](const PlanarLines &lines) { return arrays(lines.lines()); }, "Each piece's (n, 2) points.");

    nb::class_<PlanarArea>(m, "Area", "Polygons with holes in meters, none overlapping, kept at 0.1 mm.")
        .def(nb::init<>())
        .def_static(
            "from_rings", [](const std::vector<Points> &rings) { return PlanarArea::fromRings(polylines(rings)); },
            nb::arg("rings"), "What the rings enclose, even-odd.")
        .def_static(
            "box", [](f64 x0, f64 y0, f64 x1, f64 y1) { return PlanarArea::box({x0, y0}, {x1, y1}); }, nb::arg("x0"),
            nb::arg("y0"), nb::arg("x1"), nb::arg("y1"))
        .def_static(
            "disc", [](f64 x, f64 y, f64 radius) { return PlanarArea::disc({x, y}, radius); }, nb::arg("x"),
            nb::arg("y"), nb::arg("radius"))
        .def_static(
            "strip",
            [](const Points &line, f64 half_width, bool round_ends) {
                return PlanarArea::strip(polyline(line), half_width, round_ends ? LineCap::Round : LineCap::Flat);
            },
            nb::arg("line"), nb::arg("half_width"), nb::arg("round_ends") = false,
            "The points within half_width of the line, corners round, ends flat unless round_ends.")
        .def_static(
            "left_side", [](const Points &line, f64 reach) { return PlanarArea::leftSide(polyline(line), reach); },
            nb::arg("line"), nb::arg("reach"), "What lies within reach on the line's left, its ends flat.")
        .def_static(
            "union_all", [](const std::vector<const PlanarArea *> &areas) { return PlanarArea::unionAll(areas); },
            nb::arg("areas"))
        .def("union", &PlanarArea::unite, nb::arg("other"))
        .def("intersection", &PlanarArea::intersect, nb::arg("other"))
        .def("difference", &PlanarArea::subtract, nb::arg("other"))
        .def(
            "buffer",
            [](const PlanarArea &area, f64 distance, bool mitre) {
                return area.buffered(distance, mitre ? AreaJoin::Mitre : AreaJoin::Round);
            },
            nb::arg("distance"), nb::arg("mitre") = false, "Grown by distance, shrunk when negative.")
        .def("parts", &PlanarArea::parts, "Each polygon with its holes.")
        .def("holes", &PlanarArea::holes, "Each hole, filled.")
        .def("filled", &PlanarArea::filled, nb::arg("max_area"), "Without the holes of at most max_area.")
        .def("without_parts", &PlanarArea::withoutParts, nb::arg("min_area"), "Without the parts of at most min_area.")
        .def_prop_ro("is_empty", &PlanarArea::empty)
        .def_prop_ro("area", &PlanarArea::area)
        .def_prop_ro("length", &PlanarArea::perimeter, "The length of every ring.")
        .def_prop_ro("bounds", &PlanarArea::bounds, "(x0, y0, x1, y1), zeros when empty.")
        .def(
            "contains", [](const PlanarArea &area, f64 x, f64 y) { return area.contains({x, y}); }, nb::arg("x"),
            nb::arg("y"), "Whether the point is inside, not on the boundary.")
        .def(
            "contains_xy",
            [](const PlanarArea &area, const Points &points) {
                return mask(points.shape(0), [&](usize i) { return area.contains({points(i, 0), points(i, 1)}); });
            },
            nb::arg("points"), "Which of the (n, 2) points are inside.")
        .def(
            "distance", [](const PlanarArea &area, f64 x, f64 y) { return area.distance({x, y}); }, nb::arg("x"),
            nb::arg("y"), "0 inside, else the distance to the boundary.")
        .def(
            "interior_point",
            [](const PlanarArea &area) -> std::optional<Point2> {
                auto point = area.interiorPoint();
                if (!point.has_value()) {
                    return std::nullopt;
                }
                return point.unwrap();
            },
            "A point inside, None when empty.")
        .def(
            "rings", [](const PlanarArea &area) { return arrays(area.rings()); }, "Every ring's points, closed.")
        .def_prop_ro("boundary", &PlanarArea::boundary)
        .def(
            "triangles",
            [](const PlanarArea &area, f64 x0, f64 y0, f64 x1, f64 y1, f64 cell, f64 outline) {
                auto found = area.triangles({x0, y0}, {x1, y1}, cell, outline);
                if (found.is_err()) {
                    throw nb::value_error(found.unwrap_err().c_str());
                }
                std::vector<f64> flat;
                for (const auto &tri : std::move(found).unwrap()) {
                    for (const Point2 &p : tri) {
                        flat.push_back(p[0]);
                        flat.push_back(p[1]);
                    }
                }
                const usize count = flat.size() / 6;
                return owned(std::move(flat), {count, 3, 2});
            },
            nb::arg("x0"), nb::arg("y0"), nb::arg("x1"), nb::arg("y1"), nb::arg("cell"), nb::arg("outline"),
            "(n, 3, 2) counterclockwise triangles covering the area inside the box, none crossing a cell-sized grid "
            "line from its corner, outline edges at most outline long.")
        .def("validate",
             [](const PlanarArea &area) {
                 auto checked = area.validate();
                 if (checked.is_err()) {
                     throw nb::value_error(checked.unwrap_err().c_str());
                 }
             })
        .def("__getstate__", &stateOf)
        .def("__setstate__", [](PlanarArea &self, const State &state) { new (&self) PlanarArea(areaOf(state)); });

    m.def(
        "simplify",
        [](const Points &line, f64 tolerance) { return array(vernon::pcg::simplifyLine(polyline(line), tolerance)); },
        nb::arg("line"), nb::arg("tolerance"), "Douglas-Peucker, both ends kept.");

    nb::class_<RoadLayer>(m, "RoadLayer", "One layer of a road network's surfaces.")
        .def_prop_ro(
            "styles", [](const RoadLayer &layer) { return layer.styles; },
            "(style, area) in the order the styles took their shares of the carriageway.")
        .def_ro("carriageway", &RoadLayer::carriageway)
        .def_ro("sidewalks", &RoadLayer::sidewalks)
        .def_ro("paved_islands", &RoadLayer::paved_islands)
        .def_ro("green_islands", &RoadLayer::green_islands)
        .def_ro("decks", &RoadLayer::decks)
        .def_ro("crossings", &RoadLayer::crossings)
        .def_ro("surface", &RoadLayer::surface)
        .def_ro("ways", &RoadLayer::ways)
        .def_prop_ro(
            "lines",
            [](const RoadLayer &layer) {
                nb::list out;
                for (const vernon::pcg::RoadAreaLine &line : layer.lines) {
                    out.append(nb::make_tuple(line.kind, array(line.points), line.along));
                }
                return out;
            },
            "(kind, (n, 2) points, along) per line.");

    nb::class_<RoadPlan>(m, "RoadPlan", "A road network's ways, junctions and medians, its areas built from them.")
        .def(
            "__init__",
            [](RoadPlan *self, const std::vector<WayRow> &ways, const std::vector<JunctionRow> &junctions,
               std::vector<MedianRow> medians) { new (self) RoadPlan(roadPlan(ways, junctions, std::move(medians))); },
            nb::arg("ways"), nb::arg("junctions"), nb::arg("medians"))
        .def(
            "areas", [](const RoadPlan &plan) { return pyAreas(plan.areas()); },
            "The whole network's (ground, elevated or None) layers.")
        .def(
            "areas_within",
            [](const RoadPlan &plan, const std::vector<Points> &windows) {
                std::vector<std::array<Point2, 2>> boxes;
                for (const Points &ring : windows) {
                    if (ring.shape(0) == 0) {
                        throw nb::value_error("a window has no points");
                    }
                    std::array<Point2, 2> box{Point2{ring(0, 0), ring(0, 1)}, Point2{ring(0, 0), ring(0, 1)}};
                    for (usize i = 0; i < ring.shape(0); ++i) {
                        box[0] = {std::min(box[0][0], ring(i, 0)), std::min(box[0][1], ring(i, 1))};
                        box[1] = {std::max(box[1][0], ring(i, 0)), std::max(box[1][1], ring(i, 1))};
                    }
                    boxes.push_back(box);
                }
                nb::list out;
                for (RoadAreas &areas : plan.areas(boxes)) {
                    out.append(pyAreas(std::move(areas)));
                }
                return out;
            },
            nb::arg("windows"),
            "Per window ring, its (ground, elevated or None) layers as the whole network's inside it, the windows "
            "built on threads.");
}
