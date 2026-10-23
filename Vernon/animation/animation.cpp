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

float duration(const AnimationClip &clip) {
    float length = 0.0F;
    for (const KeyFrame &key_frame : clip.key_frames) {
        if (!key_frame.timeStamp.empty()) {
            length = std::max(length, key_frame.timeStamp.back());
        }
    }
    return length;
}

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

Eigen::Vector3f removeRootMotion(AnimationClip &clip, i32 skeleton, i32 joint) {
    for (KeyFrame &key_frame : clip.key_frames) {
        const auto bound = key_frame.joint_index.find(skeleton);
        if (key_frame.channel != TransformChannel::Translation || bound == key_frame.joint_index.end() ||
            bound->second != joint || key_frame.timeStamp.size() < 2) {
            continue;
        }
        const float start = key_frame.timeStamp.front();
        const float span = key_frame.timeStamp.back() - start;
        if (!(span > 0.0F)) {
            continue;
        }
        const Eigen::VectorXf rate = (key_frame.transform.back() - key_frame.transform.front()) / span;
        for (usize key = 0; key < key_frame.timeStamp.size(); ++key) {
            key_frame.transform[key] -= rate * (key_frame.timeStamp[key] - start);
        }
        // Tangents are values per second, so the drift's slope comes off each.
        for (Eigen::VectorXf &tangent : key_frame.in_tangent) {
            tangent -= rate;
        }
        for (Eigen::VectorXf &tangent : key_frame.out_tangent) {
            tangent -= rate;
        }
        return rate.head<3>();
    }
    return Eigen::Vector3f::Zero();
}

} // namespace vernon
