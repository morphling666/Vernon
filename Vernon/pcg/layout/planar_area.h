#ifndef VERNON_PROCEDUAL_GENERATOR_PLANAR_AREA_H
#define VERNON_PROCEDUAL_GENERATOR_PLANAR_AREA_H

#include "pcg/layout/region_index.h"
#include "utils/option.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <clipper2/clipper.h>

#include <array>
#include <string>
#include <vector>

namespace vernon {
namespace pcg {

using Polyline2 = std::vector<Point2>;

enum class AreaJoin : u8 { Round, Mitre };
enum class LineCap : u8 { Flat, Round };

class PlanarLines;

/// \brief A region of the plane in meters: polygons with holes that neither overlap nor cross, held as Clipper2
/// integer paths at 0.1 mm (outer rings counterclockwise, holes clockwise). Every operation returns such a region, so
/// there is nothing to make valid. Round joins and caps follow arcs to `ARC_TOLERANCE_M`.
class PlanarArea {
public:
    static constexpr f64 SCALE = 1e4;
    static constexpr f64 ARC_TOLERANCE_M = 0.005;

    PlanarArea() = default;

    /// \brief the region the rings enclose, even-odd: a ring inside another is a hole in it
    static PlanarArea fromRings(const std::vector<Polyline2> &rings);
    static PlanarArea box(Point2 lo, Point2 hi);
    static PlanarArea disc(Point2 center, f64 radius);
    /// \brief the points within `half_width` of the polyline, its corners round, its ends flat or round; a single
    /// point is a disc
    static PlanarArea strip(const Polyline2 &line, f64 half_width, LineCap cap);
    /// \brief what lies within `reach` of the polyline on its left, its ends flat, its corners round
    static PlanarArea leftSide(const Polyline2 &line, f64 reach);
    static PlanarArea unionAll(const std::vector<const PlanarArea *> &areas);

    PlanarArea unite(const PlanarArea &other) const;
    PlanarArea intersect(const PlanarArea &other) const;
    PlanarArea subtract(const PlanarArea &other) const;
    /// \brief grown by `distance`, shrunk when negative; mitred corners are cut at 5 times the distance
    PlanarArea buffered(f64 distance, AreaJoin join) const;

    /// \brief each polygon with its holes, as an area of its own
    std::vector<PlanarArea> parts() const;
    /// \brief each hole, filled, as an area of its own
    std::vector<PlanarArea> holes() const;
    /// \brief without the holes of at most `max_area`
    PlanarArea filled(f64 max_area) const;
    /// \brief without the parts of at most `min_area`
    PlanarArea withoutParts(f64 min_area) const;

    bool empty() const { return paths_.empty(); }
    f64 area() const;
    /// \brief the length of every ring, holes' too
    f64 perimeter() const;
    /// \brief lo x, lo y, hi x, hi y; zeros when empty
    std::array<f64, 4> bounds() const;
    /// \brief whether `point` is inside, not on the boundary
    bool contains(Point2 point) const;
    /// \brief 0 inside or on the boundary, else the distance to it
    f64 distance(Point2 point) const;
    /// \brief a point inside, midway across the widest span of the largest part's middle row; none when empty
    Option<Point2> interiorPoint() const;
    /// \brief every ring, closed (its first point repeated last)
    std::vector<Polyline2> rings() const;
    PlanarLines boundary() const;

    /// \brief triangles covering the area within the box `lo`-`hi`, none crossing a `cell`-sized grid line from
    /// `lo`, outline edges no longer than `outline`; three corners per triangle, counterclockwise
    Result<std::vector<std::array<Point2, 3>>, std::string> triangles(Point2 lo, Point2 hi, f64 cell,
                                                                      f64 outline) const;

    /// \brief an area of paths as `paths()` gives them, unchecked
    static PlanarArea ofPaths(Clipper2Lib::Paths64 paths) { return PlanarArea(std::move(paths)); }
    const Clipper2Lib::Paths64 &paths() const { return paths_; }
    /// \brief rings close and hold at least three points, outer rings run counterclockwise and the area is what
    /// a union of its rings leaves
    Result<Unit, std::string> validate() const;

private:
    explicit PlanarArea(Clipper2Lib::Paths64 paths) : paths_(std::move(paths)) {}

    Clipper2Lib::Paths64 paths_;
};

/// \brief Polylines in meters, each running the way it was given; clipping keeps each piece's direction.
class PlanarLines {
public:
    PlanarLines() = default;
    static PlanarLines of(const std::vector<Polyline2> &lines);

    /// \brief the pieces inside `area`, its boundary included
    PlanarLines inside(const PlanarArea &area) const;
    /// \brief the pieces outside `area`
    PlanarLines outside(const PlanarArea &area) const;
    /// \brief the pieces inside the box `lo`-`hi`
    PlanarLines clipped(Point2 lo, Point2 hi) const;
    /// \brief pieces joined end to start where exactly two meet, and closed loops kept whole
    PlanarLines merged() const;

    bool empty() const { return paths_.empty(); }
    f64 length() const;
    std::vector<Polyline2> lines() const;

private:
    explicit PlanarLines(Clipper2Lib::Paths64 paths) : paths_(std::move(paths)) {}
    PlanarLines clip(const PlanarArea &area, Clipper2Lib::ClipType type) const;

    Clipper2Lib::Paths64 paths_;
};

/// \brief Douglas-Peucker simplification keeping both ends
Polyline2 simplifyLine(const Polyline2 &line, f64 tolerance);

} // namespace pcg
} // namespace vernon

#endif
