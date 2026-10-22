#include "animation.h"

#include <Eigen/Geometry>
#include <algorithm>

namespace vernon {

namespace {

Eigen::VectorXf unitIfRotation(TransformChannel channel, Eigen::VectorXf value) {
    if (channel == TransformChannel::Rotation) {
        value.normalize();
    }
    return value;
}

Eigen::Quaternionf quaternion(const Eigen::VectorXf &xyzw) {
    return Eigen::Quaternionf(xyzw.w(), xyzw.x(), xyzw.y(), xyzw.z()).normalized();
}

} // namespace

Eigen::VectorXf sample(const KeyFrame &key_frame, float time) {
    const std::vector<float> &times = key_frame.timeStamp;
    const auto next = std::upper_bound(times.begin(), times.end(), time);
    if (next == times.begin()) {
        return unitIfRotation(key_frame.channel, key_frame.transform.front());
    }
    if (next == times.end()) {
        return unitIfRotation(key_frame.channel, key_frame.transform.back());
    }
    // times[key] <= time < times[key + 1], so the span is positive.
    const auto key = static_cast<usize>(next - times.begin()) - 1;
    const float span = times[key + 1] - times[key];
    const float t = (time - times[key]) / span;
    const Eigen::VectorXf &from = key_frame.transform[key];
    const Eigen::VectorXf &to = key_frame.transform[key + 1];

    if (key_frame.interpolation == InterpolationType::Step) {
        return unitIfRotation(key_frame.channel, from);
    }
    if (key_frame.interpolation == InterpolationType::CubicSpline) {
        const float t2 = t * t;
        const float t3 = t2 * t;
        const Eigen::VectorXf value = (2 * t3 - 3 * t2 + 1) * from +
                                      span * (t3 - 2 * t2 + t) * key_frame.out_tangent[key] + (-2 * t3 + 3 * t2) * to +
                                      span * (t3 - t2) * key_frame.in_tangent[key + 1];
        return unitIfRotation(key_frame.channel, value);
    }
    if (key_frame.channel == TransformChannel::Rotation) {
        const Eigen::Quaternionf between = quaternion(from).slerp(t, quaternion(to));
        return Eigen::Vector4f(between.x(), between.y(), between.z(), between.w());
    }
    return from + t * (to - from);
}

} // namespace vernon
