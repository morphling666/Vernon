//
// Created by teh on 1/19/2025.
//

#include "piecewise_trajectory.h"

template <typename T>
PiecewiseTrajectory<T>::PiecewiseTrajectory(const std::vector<T> &breaks) : Trajectory<T>(), breaks_(breaks) {
    for (int i = 1; i < get_number_of_segments() + 1; i++) {
        assert(breaks_[i] - breaks_[i - 1] >= kEpsilonTime);
    }
}

// template <typename T>
// PiecewiseTrajectory<T>::~PiecewiseTrajectory() = default;

template <typename T> int PiecewiseTrajectory<T>::get_number_of_segments() const {
    return static_cast<int>(breaks_.size() > 0 ? breaks_.size() - 1 : 0);
}

template <typename T> T PiecewiseTrajectory<T>::start_time(int segment_number) const {
    segment_number_range_check(segment_number);
    return breaks_[segment_number];
}

template <typename T> T PiecewiseTrajectory<T>::end_time(int segment_number) const {
    segment_number_range_check(segment_number);
    return breaks_[segment_number + 1];
}

template <typename T> T PiecewiseTrajectory<T>::duration(int segment_number) const {
    return end_time(segment_number) - start_time(segment_number);
}

template <typename T> int PiecewiseTrajectory<T>::GetSegmentIndexRecursive(const T &time, int start, int end) const {
    assert(end >= start);
    assert(end < static_cast<int>(breaks_.size()));
    assert(start >= 0);
    assert(time <= breaks_[end] && time >= breaks_[start]);

    int mid = (start + end) / 2;

    // one or two numbers
    if (end - start <= 1)
        return start;

    if (time < breaks_[mid])
        return GetSegmentIndexRecursive(time, start, mid);
    else if (time > breaks_[mid])
        return GetSegmentIndexRecursive(time, mid, end);
    else
        return mid;
}

template <typename T> int PiecewiseTrajectory<T>::get_segment_index(const T &t) const {
    if (breaks_.empty())
        return 0;
    using std::clamp;
    const T time = clamp(t, start_time(), end_time());
    return GetSegmentIndexRecursive(time, 0, static_cast<int>(breaks_.size() - 1));
}

template <typename T> const std::vector<T> &PiecewiseTrajectory<T>::get_segment_times() const { return breaks_; }

template <typename T> void PiecewiseTrajectory<T>::segment_number_range_check(int segment_number) const {
    if (segment_number < 0 || segment_number >= get_number_of_segments()) {
        std::stringstream msg;
        msg << "Segment number " << segment_number << " out of range [" << 0 << ", " << get_number_of_segments() << ")"
            << std::endl;
        throw std::runtime_error(msg.str().c_str());
    }
}

template <typename T> T PiecewiseTrajectory<T>::do_start_time() const { return start_time(0); }

template <typename T> T PiecewiseTrajectory<T>::do_end_time() const { return end_time(get_number_of_segments() - 1); }

template class PiecewiseTrajectory<double>;
