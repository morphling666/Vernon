#ifndef VERNON_GEOMETRY_COMMON_POLYLINE_HPP
#define VERNON_GEOMETRY_COMMON_POLYLINE_HPP

#include "geometry/common/closest_point.hpp"
#include "utils/result.hpp"
#include "utils/types.h"

#include <Eigen/Eigen>

#include <limits>
#include <string>
#include <vector>

namespace vernon::geometry {

/// \brief Where a point lies against a polyline: the segment from point `segment` to point `segment + 1` of one
/// strand, and the parameter of the segment's point nearest it.
struct PolylineLocation {
    u32 segment{};
    f64 along{};
};

/// \brief Strands of points joined in order, as a rod or cable's centerline is cooked: strand s runs over the points
/// [offsets[s], offsets[s + 1]), at least two each, no two consecutive points coincident. A segment is named by its
/// first point.
class Polyline {
public:
    static Result<Polyline, std::string> create(std::vector<Eigen::Vector3d> positions, std::vector<u32> offsets) {
        Polyline line;
        line.positions_ = std::move(positions);
        line.offsets_ = std::move(offsets);
        if (auto valid = line.validate(); !valid) {
            return Err(std::move(valid).unwrap_err());
        }
        return Ok(std::move(line));
    }

    usize pointCount() const { return positions_.size(); }
    usize strandCount() const { return offsets_.empty() ? 0 : offsets_.size() - 1; }
    const std::vector<Eigen::Vector3d> &positions() const { return positions_; }
    const std::vector<u32> &offsets() const { return offsets_; }

    /// \brief the segment nearest `point`, the lowest of equally near ones
    PolylineLocation nearest(const Eigen::Vector3d &point) const {
        PolylineLocation best;
        f64 best_distance = std::numeric_limits<f64>::infinity();
        for (usize s = 0; s + 1 < offsets_.size(); ++s) {
            for (u32 a = offsets_[s]; a + 1 < offsets_[s + 1]; ++a) {
                const f64 along = closestOnSegment(point, positions_[a], positions_[a + 1]);
                const f64 distance =
                    (positions_[a] + (along * (positions_[a + 1] - positions_[a])) - point).squaredNorm();
                if (distance < best_distance) {
                    best_distance = distance;
                    best = PolylineLocation{a, along};
                }
            }
        }
        return best;
    }

    /// \brief the offsets start at 0, rise by at least 2 and end at the point count; consecutive points differ
    Result<Unit, std::string> validate() const {
        if (offsets_.empty() || offsets_.front() != 0 || offsets_.back() != positions_.size()) {
            return Err(std::string("a polyline's strands do not cover its points from 0"));
        }
        for (usize s = 0; s + 1 < offsets_.size(); ++s) {
            if (offsets_[s + 1] < offsets_[s] + 2) {
                return Err("polyline strand " + std::to_string(s) + " has fewer than two points");
            }
            for (u32 a = offsets_[s]; a + 1 < offsets_[s + 1]; ++a) {
                if (positions_[a] == positions_[a + 1]) {
                    return Err("polyline segment " + std::to_string(a) + " has no length");
                }
            }
        }
        return Ok(unit);
    }

private:
    Polyline() = default;

    std::vector<Eigen::Vector3d> positions_;
    std::vector<u32> offsets_;
};

} // namespace vernon::geometry

#endif
