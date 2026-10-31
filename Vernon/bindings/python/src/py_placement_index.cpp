#include "py_placement_index.h"

#include "pcg/layout/footprint_index.h"
#include "pcg/layout/region_index.h"

#include <nanobind/nanobind.h>
#include <nanobind/ndarray.h>
#include <nanobind/stl/array.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <array>
#include <optional>
#include <utility>

namespace nb = nanobind;
using vernon::f64;
using vernon::i64;
using vernon::u32;
using vernon::u8;
using vernon::usize;
using vernon::pcg::Footprint;
using vernon::pcg::FootprintIndex;
using vernon::pcg::Point2;
using vernon::pcg::RegionIndex;
using vernon::pcg::RegionShapes;

namespace {

using Box = std::optional<std::array<f64, 2>>;

Footprint footprint(f64 x, f64 y, f64 radius, f64 yaw, const Box &box) {
    Footprint out{{x, y}, radius, yaw, vernon::none};
    if (box) {
        out.box = *box;
    }
    return out;
}

template <typename T> void raiseOnErr(const T &result) {
    if (result.is_err()) {
        throw nb::value_error(result.unwrap_err().c_str());
    }
}

using Points = nb::ndarray<const f64, nb::shape<-1, 2>, nb::c_contig, nb::device::cpu>;
using Values = nb::ndarray<const f64, nb::shape<-1>, nb::c_contig, nb::device::cpu>;
using Indices = nb::ndarray<const u32, nb::shape<-1>, nb::c_contig, nb::device::cpu>;
using Flags = nb::ndarray<const bool, nb::shape<-1>, nb::c_contig, nb::device::cpu>;
using Mask = nb::ndarray<nb::numpy, bool, nb::ndim<1>>;

std::vector<Point2> points(const Points &array) {
    std::vector<Point2> out(array.shape(0));
    for (usize i = 0; i < out.size(); ++i) {
        out[i] = {array(i, 0), array(i, 1)};
    }
    return out;
}

template <typename T, typename A> std::vector<T> values(const A &array) {
    return std::vector<T>(array.data(), array.data() + array.shape(0));
}

template <typename Test> Mask mask(usize count, Test &&test) {
    auto *flags = new bool[count];
    for (usize i = 0; i < count; ++i) {
        flags[i] = test(i);
    }
    nb::capsule owner(flags, [](void *p) noexcept { delete[] static_cast<bool *>(p); });
    return Mask(flags, {count}, owner);
}

} // namespace

void vernon::bindPlacementIndex(nb::module_ m) {
    nb::class_<RegionIndex>(m, "RegionIndex")
        .def_static(
            "build",
            [](const Points &ring_points, const Indices &ring_offsets, const Indices &ring_region,
               const Points &segment_starts, const Points &segment_ends, const Values &segment_buffers,
               const Indices &segment_region, u32 region_count, f64 cell_size) {
                RegionShapes shapes{points(ring_points),         values<u32>(ring_offsets),
                                    values<u32>(ring_region),    points(segment_starts),
                                    points(segment_ends),        values<f64>(segment_buffers),
                                    values<u32>(segment_region), region_count};
                auto built = RegionIndex::build(std::move(shapes), cell_size);
                raiseOnErr(built);
                return std::move(built).unwrap();
            },
            nb::arg("ring_points"), nb::arg("ring_offsets"), nb::arg("ring_region"), nb::arg("segment_starts"),
            nb::arg("segment_ends"), nb::arg("segment_buffers"), nb::arg("segment_region"), nb::arg("region_count"),
            nb::arg("cell_size"),
            "Indexes regions of rings (ring r is ring_points[ring_offsets[r]:ring_offsets[r + 1]], closed) and "
            "buffered segments, each shape's region given.")
        .def(
            "touches",
            [](const RegionIndex &index, const Points &centers, const Values &radii, std::optional<Flags> selected,
               i64 ignore) {
                if (radii.shape(0) != centers.shape(0)) {
                    throw nb::value_error("one radius per center");
                }
                if (selected && selected->shape(0) != index.regionCount()) {
                    throw nb::value_error("one selected flag per region");
                }
                const u8 *keep = selected ? reinterpret_cast<const u8 *>(selected->data()) : nullptr;
                return mask(centers.shape(0), [&](usize i) {
                    return index.touches({centers(i, 0), centers(i, 1)}, radii(i), keep, ignore);
                });
            },
            nb::arg("centers"), nb::arg("radii"), nb::arg("selected").none(), nb::arg("ignore"),
            "Which discs touch a region `selected` keeps (all when None), other than region `ignore` (-1 for none).")
        .def(
            "inside",
            [](const RegionIndex &index, const Points &query, u32 region) {
                return mask(query.shape(0), [&](usize i) { return index.inside({query(i, 0), query(i, 1)}, region); });
            },
            nb::arg("points"), nb::arg("region"), "Which points are inside one of `region`'s rings.")
        .def(
            "edge_distance",
            [](const RegionIndex &index, const Points &query, u32 region) {
                auto *distances = new f64[query.shape(0)];
                for (usize i = 0; i < query.shape(0); ++i) {
                    distances[i] = index.edgeDistance({query(i, 0), query(i, 1)}, region);
                }
                nb::capsule owner(distances, [](void *p) noexcept { delete[] static_cast<f64 *>(p); });
                return nb::ndarray<nb::numpy, f64, nb::ndim<1>>(distances, {query.shape(0)}, owner);
            },
            nb::arg("points"), nb::arg("region"), "Each point's distance to the nearest edge of `region`'s rings.")
        .def("validate", [](const RegionIndex &index) { raiseOnErr(index.validate()); });

    nb::class_<FootprintIndex>(m, "FootprintIndex")
        .def_static(
            "build",
            [](std::optional<Point2> lo, std::optional<Point2> hi, u32 grid_size) {
                if (lo.has_value() != hi.has_value()) {
                    throw nb::value_error("give both bounds or neither");
                }
                vernon::Option<std::array<Point2, 2>> bounds;
                if (lo) {
                    bounds = std::array<Point2, 2>{*lo, *hi};
                }
                auto built = FootprintIndex::build(bounds, grid_size);
                raiseOnErr(built);
                return std::move(built).unwrap();
            },
            nb::arg("lo").none(), nb::arg("hi").none(), nb::arg("grid_size"),
            "An empty index over the bounds split grid_size ways per axis, or over 24 m cells without bounds.")
        .def(
            "insert",
            [](FootprintIndex &index, f64 x, f64 y, f64 radius, f64 yaw, const Box &box) {
                return index.insert(footprint(x, y, radius, yaw, box));
            },
            nb::arg("x"), nb::arg("y"), nb::arg("radius"), nb::arg("yaw"), nb::arg("box").none(),
            "Adds a footprint (a disc, or a box of side lengths along and across yaw) and returns its index.")
        .def(
            "overlapping",
            [](const FootprintIndex &index, f64 x, f64 y, f64 radius, f64 yaw, const Box &box) {
                return index.overlapping(footprint(x, y, radius, yaw, box));
            },
            nb::arg("x"), nb::arg("y"), nb::arg("radius"), nb::arg("yaw"), nb::arg("box").none(),
            "The indices of the footprints this one overlaps, ascending.")
        .def(
            "overlaps",
            [](const FootprintIndex &index, f64 x, f64 y, f64 radius, f64 yaw, const Box &box) {
                return index.overlapsAny(footprint(x, y, radius, yaw, box));
            },
            nb::arg("x"), nb::arg("y"), nb::arg("radius"), nb::arg("yaw"), nb::arg("box").none(),
            "Whether this footprint overlaps any in the index.")
        .def("__len__", &FootprintIndex::size)
        .def("validate", [](const FootprintIndex &index) { raiseOnErr(index.validate()); });
}
