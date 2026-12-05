#ifndef VERNON_ROBOTICS_LOCOMOTION_GAIT_H
#define VERNON_ROBOTICS_LOCOMOTION_GAIT_H

#include "utils/types.h"

#include <array>
#include <string_view>

namespace vernon {
namespace robotics {

/// A quadruped's legs in the order front left, front right, back left, back right.
inline constexpr int leg_count = 4;
template <typename T> using LegArray = std::array<T, leg_count>;

/// The gaits of MIT Cheetah-Software's convex MPC locomotion, by its names.
enum class GaitKind : u8 {
    Stand,
    Trot,
    TrotRun,
    SlowTrot,
    Walk,
    Pace,
    Bound,
    Pronk,
    Gallop,
    FlyingTrot,
    DoubleTrot,
};

inline constexpr std::array<GaitKind, 11> gait_kinds{
    GaitKind::Stand, GaitKind::Trot,  GaitKind::TrotRun, GaitKind::SlowTrot,   GaitKind::Walk,      GaitKind::Pace,
    GaitKind::Bound, GaitKind::Pronk, GaitKind::Gallop,  GaitKind::FlyingTrot, GaitKind::DoubleTrot};

std::string_view gaitName(GaitKind kind);

/// Where a leg is in its cycle: on the ground through `stance` of it, in the air through `swing`, each the share of
/// that part already done in [0, 1). A leg not in a part has 0 of it.
struct LegPhase {
    bool contact{true};
    f64 stance{0.0};
    f64 swing{0.0};
};

/// A periodic contact schedule over the MPC's segments: leg `i` repeats every `periods[i]` segments and stands for
/// `stances[i]` of them from `offsets[i]` on. MIT's offset-duration gaits share one period; its mixed-frequency gaits
/// give each leg its own period, with no offset, and one duty cycle.
struct Gait {
    GaitKind kind{GaitKind::Stand};
    LegArray<int> periods{};
    LegArray<int> offsets{};
    LegArray<f64> stances{};

    static Gait of(GaitKind kind);

    /// Leg `leg`'s phase `time` segments into the gait.
    LegPhase phase(int leg, f64 time) const;
    /// Whether leg `leg` stands through segment `segment`, counted from the gait's start.
    bool standsIn(int leg, i64 segment) const;
    /// The seconds leg `leg` stands, and swings, per cycle with segments `segment_time` long.
    f64 stanceTime(int leg, f64 segment_time) const { return stances[leg] * segment_time; }
    f64 swingTime(int leg, f64 segment_time) const {
        return (static_cast<f64>(periods[leg]) - stances[leg]) * segment_time;
    }
};

} // namespace robotics
} // namespace vernon

#endif
