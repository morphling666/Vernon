//
// Created by teh on 1/19/2025.
//

#ifndef VERNON_PIECEWISE_TRAJECTORY_H
#define VERNON_PIECEWISE_TRAJECTORY_H

#pragma once

#include <limits>
#include <memory>
#include <random>
#include <vector>

#include "math/eigen_type.h"
#include "trajectory.h"
#include <Eigen/Core>

namespace vernon {

/// Abstract class that implements the basic logic of maintaining consequent
/// segments of time (delimited by `breaks`) to implement a trajectory that
/// is represented by simpler logic in each segment or "piece".
///
/// @tparam_default_scalar
template <typename T> class PiecewiseTrajectory : public Trajectory<T> {
public:
    /// Minimum delta quantity used for comparing time.
    static constexpr double kEpsilonTime = std::numeric_limits<double>::epsilon();

    //~PiecewiseTrajectory() override;

    int get_number_of_segments() const;

    T start_time(int segment_number) const;

    T end_time(int segment_number) const;

    T start_time() const { return do_start_time(); }

    T end_time() const { return do_end_time(); }

    T duration(int segment_number) const;

    /**
     * Returns true iff `t >= getStartTime() && t <= getEndTime()`.
     */
    // boolean<T> is_time_in_range(const T& t) const;

    int get_segment_index(const T &t) const;

    const std::vector<T> &get_segment_times() const;

    void segment_number_range_check(int segment_number) const;

protected:
    PiecewiseTrajectory() = default;

    /// @p breaks increments must be greater or equal to kEpsilonTime.
    explicit PiecewiseTrajectory(const std::vector<T> &breaks);

    // Trajectory overrides.
    T do_start_time() const;
    T do_end_time() const;

    const std::vector<T> &breaks() const { return breaks_; }
    std::vector<T> &get_mutable_breaks() { return breaks_; }

private:
    int getSegmentIndexRecursive(const T &time, int start, int end) const;

    std::vector<T> breaks_;
};

} // namespace vernon

#endif // VERNON_PIECEWISE_TRAJECTORY_H
