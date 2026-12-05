#include "gait.h"

#include <cmath>

namespace vernon {
namespace robotics {

std::string_view gaitName(GaitKind kind) {
    switch (kind) {
    case GaitKind::Stand:
        return "Stand";
    case GaitKind::Trot:
        return "Trot";
    case GaitKind::TrotRun:
        return "Trot run";
    case GaitKind::SlowTrot:
        return "Slow trot";
    case GaitKind::Walk:
        return "Walk";
    case GaitKind::Pace:
        return "Pace";
    case GaitKind::Bound:
        return "Bound";
    case GaitKind::Pronk:
        return "Pronk";
    case GaitKind::Gallop:
        return "Gallop";
    case GaitKind::FlyingTrot:
        return "Flying trot";
    case GaitKind::DoubleTrot:
        return "Double trot";
    }
    return "Unknown";
}

namespace {

/// MIT's offset-duration gait over its 10-segment horizon, its offsets given in its leg order (front right, front
/// left, hind right, hind left).
Gait offsetDuration(GaitKind kind, const LegArray<int> &mit_offsets, int stance) {
    constexpr int period = 10;
    const auto ours = [](const LegArray<int> &mit) { return LegArray<int>{mit[1], mit[0], mit[3], mit[2]}; };
    const f64 duration = stance;
    return {kind, {period, period, period, period}, ours(mit_offsets), {duration, duration, duration, duration}};
}

/// MIT's mixed-frequency gait, its periods given in its leg order.
Gait mixedFrequency(GaitKind kind, const LegArray<int> &mit_periods, f64 duty_cycle) {
    const LegArray<int> periods{mit_periods[1], mit_periods[0], mit_periods[3], mit_periods[2]};
    Gait gait{kind, periods, {0, 0, 0, 0}, {}};
    for (int leg = 0; leg < leg_count; ++leg) {
        gait.stances[leg] = duty_cycle * periods[leg];
    }
    return gait;
}

} // namespace

Gait Gait::of(GaitKind kind) {
    switch (kind) {
    case GaitKind::Stand:
        return offsetDuration(kind, {0, 0, 0, 0}, 10);
    case GaitKind::Trot:
        return offsetDuration(kind, {0, 5, 5, 0}, 5);
    case GaitKind::TrotRun:
        return offsetDuration(kind, {0, 5, 5, 0}, 4);
    case GaitKind::SlowTrot:
        return offsetDuration(kind, {0, 5, 5, 0}, 7);
    case GaitKind::Walk:
        return offsetDuration(kind, {0, 3, 5, 8}, 5);
    case GaitKind::Pace:
        return offsetDuration(kind, {5, 0, 5, 0}, 5);
    case GaitKind::Bound:
        return offsetDuration(kind, {5, 5, 0, 0}, 4);
    case GaitKind::Pronk:
        return offsetDuration(kind, {0, 0, 0, 0}, 4);
    case GaitKind::Gallop:
        return offsetDuration(kind, {0, 2, 7, 9}, 4);
    case GaitKind::FlyingTrot:
        return mixedFrequency(kind, {9, 13, 13, 9}, 0.4);
    case GaitKind::DoubleTrot:
        return mixedFrequency(kind, {8, 16, 16, 8}, 0.5);
    }
    return offsetDuration(GaitKind::Stand, {0, 0, 0, 0}, 10);
}

LegPhase Gait::phase(int leg, f64 time) const {
    const f64 period = periods[leg];
    f64 cycle = std::fmod(time - offsets[leg], period) / period;
    if (cycle < 0.0) {
        cycle += 1.0;
    }
    const f64 stance = stances[leg] / period;
    if (stance >= 1.0) {
        return {true, cycle, 0.0};
    }
    if (cycle < stance) {
        return {true, cycle / stance, 0.0};
    }
    return {false, 0.0, (cycle - stance) / (1.0 - stance)};
}

bool Gait::standsIn(int leg, i64 segment) const {
    const i64 period = periods[leg];
    const i64 into = (((segment - offsets[leg]) % period) + period) % period;
    return static_cast<f64>(into) < stances[leg];
}

} // namespace robotics
} // namespace vernon
