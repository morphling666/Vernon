#include "gait.h"
#include "utils/format.hpp"
using namespace vernon;

Gait::Gait(std::string name) : name_(std::move(name)) {}

OffsetDurationGait::OffsetDurationGait(int segment, Eigen::Vector4i offset, Eigen::Vector4i durations, std::string name)
    : Gait(std::move(name)), offsets_(std::move(offset)), durations_(std::move(durations)), stance_(durations_[0]),
      swing_(segment - durations_[0]), iterations_(segment) {
    // allocate memory for MPC gait table
    mpc_table_.resize(segment * 4);

    offsets_in_phase_ = offsets_.cast<double>() / segment;
    durations_in_phase_ = durations_.cast<double>() / segment;
}

Eigen::Vector4d OffsetDurationGait::getContactState() {
    Eigen::Vector4d progress = phase_ * Eigen::Vector4d::Ones() - offsets_in_phase_;

    for (int i = 0; i < 4; i++) {
        if (progress[i] < 0) {
            progress[i] += 1.;
        }
        if (progress[i] > durations_in_phase_[i]) {
            progress[i] = 0.;
        } else {
            progress[i] = progress[i] / durations_in_phase_[i];
        }
    }

    utils::println("contact state: {} {} {} {}", progress[0], progress[1], progress[2], progress[3]);
    return progress.matrix();
}

Eigen::Vector4d OffsetDurationGait::getSwingState() {
    Eigen::Vector4d swing_offset = offsets_in_phase_ + durations_in_phase_;
    for (int i = 0; i < 4; i++) {
        if (swing_offset[i] > 1) {
            swing_offset[i] -= 1.;
        }
    }
    Eigen::Vector4d swing_duration = Eigen::Vector4d::Ones() - durations_in_phase_;

    Eigen::Vector4d progress = phase_ * Eigen::Vector4d::Ones() - swing_offset;

    for (int i = 0; i < 4; i++) {
        if (progress[i] < 0) {
            progress[i] += 1.0;
        }
        if (progress[i] > swing_duration[i]) {
            progress[i] = 0.;
        } else {
            progress[i] = progress[i] / swing_duration[i];
        }
    }

    utils::println("swing state: {} {} {} {}", progress[0], progress[1], progress[2], progress[3]);
    return progress.matrix();
}

const std::vector<int> &OffsetDurationGait::getMpcTable() const { return mpc_table_; }

void OffsetDurationGait::setIterations(int iterations_per_mpc, int current_iteration) {
    iteration_ = (current_iteration / iterations_per_mpc) % iterations_;
    phase_ = static_cast<double>(current_iteration % (iterations_per_mpc * iterations_)) /
             (iterations_per_mpc * iterations_);
}

double OffsetDurationGait::getCurrentStanceTime(double mpc_time, int leg) {
    (void)leg;
    return mpc_time * stance_;
}

double OffsetDurationGait::getCurrentSwingTime(double mpc_time, int leg) {
    (void)leg;
    return mpc_time * swing_;
}

int OffsetDurationGait::getCurrentGaitPhase() { return iteration_; }

void OffsetDurationGait::debugPrint() {}