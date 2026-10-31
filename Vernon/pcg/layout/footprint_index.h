#ifndef VERNON_PROCEDUAL_GENERATOR_FOOTPRINT_INDEX_H
#define VERNON_PROCEDUAL_GENERATOR_FOOTPRINT_INDEX_H

#include "pcg/layout/region_index.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon {
namespace pcg {

/// \brief A placed mesh's ground footprint: a disc, or a box (side lengths along and across `yaw`) whose disc
/// `radius` only widens its broad phase.
struct Footprint {
    Point2 center{0.0, 0.0};
    f64 radius = 0.0;
    f64 yaw = 0.0;
    Option<std::array<f64, 2>> box;
};

/// \brief The footprints placed so far, for testing a candidate against them. Footprints are bucketed by their
/// boxes in grid cells: with `bounds`, the bounds split `grid_size` ways per axis and footprints beyond them fall in
/// the edge cells; without, 24 m cells. Overlap is exact: open discs and boxes, so touching ones do not overlap.
class FootprintIndex {
public:
    static Result<FootprintIndex, std::string> build(Option<std::array<Point2, 2>> bounds, u32 grid_size);

    /// \brief adds a footprint and returns its index, the number added before it
    u32 insert(const Footprint &footprint);
    /// \brief the indices of the footprints `footprint` overlaps, ascending
    std::vector<u32> overlapping(const Footprint &footprint) const;
    bool overlapsAny(const Footprint &footprint) const;

    u32 size() const { return static_cast<u32>(shapes_.size()); }
    Result<Unit, std::string> validate() const;

private:
    struct Shape {
        Footprint footprint;
        Point2 forward;
        Point2 side;
        std::array<Point2, 4> corners;
        Point2 lo;
        Point2 hi;
        f64 reach;
    };

    static Shape shapeOf(const Footprint &footprint);
    static bool overlap(const Shape &a, const Shape &b);
    std::array<i64, 4> cellRange(Point2 lo, Point2 hi) const;
    template <typename Visit> bool visitCandidates(const Shape &shape, Visit &&visit) const;

    Option<std::array<Point2, 2>> bounds_;
    u32 grid_size_ = 1;
    Point2 cell_{24.0, 24.0};
    std::vector<Shape> shapes_;
    std::unordered_map<i64, std::vector<u32>> cells_;
};

} // namespace pcg
} // namespace vernon

#endif
