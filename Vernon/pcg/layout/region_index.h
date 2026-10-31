#ifndef VERNON_PROCEDUAL_GENERATOR_REGION_INDEX_H
#define VERNON_PROCEDUAL_GENERATOR_REGION_INDEX_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <array>
#include <string>
#include <vector>

namespace vernon {
namespace pcg {

using Point2 = std::array<f64, 2>;

/// \brief A region map's shapes in a plane. A region is closed rings (each vertex joins the next, the last the first)
/// or polyline segments with a buffer.
struct RegionShapes {
    std::vector<Point2> ring_points;
    /// \brief ring r is ring_points[ring_offsets[r], ring_offsets[r + 1]), so there is one more offset than rings
    std::vector<u32> ring_offsets;
    std::vector<u32> ring_region;
    std::vector<Point2> segment_starts;
    std::vector<Point2> segment_ends;
    std::vector<f64> segment_buffers;
    std::vector<u32> segment_region;
    u32 region_count = 0;
};

/// \brief Which static regions discs touch: a disc touches a ring it is inside (even-odd) or whose edges come within
/// its radius, and a segment within the segment's buffer plus its radius. Shapes are bucketed by their boxes in a
/// uniform grid, so a query reads only the shapes whose boxes its own box meets, and is exact.
class RegionIndex {
public:
    static Result<RegionIndex, std::string> build(RegionShapes shapes, f64 cell_size);

    /// \brief whether the disc touches a region other than `ignore` that `selected` (one flag per region) keeps;
    /// every region when `selected` is null
    bool touches(Point2 center, f64 radius, const u8 *selected, i64 ignore) const;
    /// \brief whether `point` is inside one of `region`'s rings
    bool inside(Point2 point, u32 region) const;
    /// \brief the distance from `point` to the nearest edge of `region`'s rings, infinite without any
    f64 edgeDistance(Point2 point, u32 region) const;

    u32 regionCount() const { return shapes_.region_count; }
    Result<Unit, std::string> validate() const;

private:
    struct Box {
        Point2 lo;
        Point2 hi;
    };

    // Cell items are rings, then segments offset by the ring count.
    u32 ringCount() const { return static_cast<u32>(shapes_.ring_region.size()); }
    std::array<i64, 4> cellRange(const Box &box) const;
    bool touchesRing(u32 ring, Point2 center, f64 radius) const;
    bool insideRing(u32 ring, Point2 point) const;

    RegionShapes shapes_;
    std::vector<Box> boxes_;
    Point2 origin_{0.0, 0.0};
    f64 cell_ = 1.0;
    i64 nx_ = 0;
    i64 ny_ = 0;
    std::vector<u32> cell_start_;
    std::vector<u32> cell_items_;
    std::vector<u32> region_ring_start_;
    std::vector<u32> region_rings_;
};

} // namespace pcg
} // namespace vernon

#endif
