#ifndef FOOT_SWING_TRAJ_H
#define FOOT_SWING_TRAJ_H
#include "interpolate.hpp"

template <typename T> class FootSwingTrajectory {
public:
    /// \brief Construct a new foot swing trajectory with everything set to zero
    FootSwingTrajectory() = default;

    /// \brief Set the starting location of the foot
    /// \param p0: the initial foot position
    void setInitialPosition(Eigen::Vector3<T> p0) { pos_start_ = std::move(p0); }

    /// \brief Set the desired final position of the foot
    /// \param pf: the final foot posiiton
    void setFinalPosition(Eigen::Vector3<T> pf) { pos_final_ = std::move(pf); }

    /// \brief Set the maximum height of the swing
    /// \param h: the maximum height of the swing, achieved halfway through the swing
    void setHeight(T h) { height_ = h; }

    void computeSwingTrajectoryBezier(T phase, T swing_time) {
        position_ = interpolate::cubicBezier<Eigen::Vector3<T>, T>(pos_start_, pos_final_, phase);
        velocity_ =
            interpolate::cubicBezierFirstDerivative<Eigen::Vector3<T>, T>(pos_start_, pos_final_, phase) / swing_time;
        acceleration_ = interpolate::cubicBezierSecondDerivative<Eigen::Vector3<T>, T>(pos_start_, pos_final_, phase) /
                        (swing_time * swing_time);

        T zp;
        T zv;
        T za;

        if (phase < T(0.5)) {
            zp = interpolate::cubicBezier<T, T>(pos_start_(2), pos_start_(2) + height_, phase * 2);
            zv = interpolate::cubicBezierFirstDerivative<T, T>(pos_start_(2), pos_start_(2) + height_, phase * 2) * 2 /
                 swing_time;
            za = interpolate::cubicBezierSecondDerivative<T, T>(pos_start_(2), pos_start_(2) + height_, phase * 2) * 4 /
                 (swing_time * swing_time);
        } else {
            zp = interpolate::cubicBezier<T, T>(pos_start_(2) + height_, pos_final_[2], phase * 2 - 1);
            zv = interpolate::cubicBezierFirstDerivative<T, T>(pos_start_(2) + height_, pos_final_[2], phase * 2 - 1) *
                 2 / swing_time;
            za = interpolate::cubicBezierSecondDerivative<T, T>(pos_start_(2) + height_, pos_final_[2], phase * 2 - 1) *
                 4 / (swing_time * swing_time);
        }

        position_[2] = zp;
        velocity_[2] = zv;
        acceleration_[2] = za;
    }

    /// \brief Get the foot position at the current point along the swing
    /// \return: the foot position
    const Eigen::Vector3<T> &getPosition() const { return position_; }

    /// \brief Get the foot velocity at the current point along the swing
    /// \return: the foot position
    const Eigen::Vector3<T> &getVelocity() const { return velocity_; }

    /// \brief Get the foot acceleration at the current point along the swing
    /// \return: the foot acceleration
    const Eigen::Vector3<T> &getAcceleration() const { return acceleration_; }

private:
    Eigen::Vector3<T> pos_start_{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> pos_final_{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> position_{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> velocity_{Eigen::Vector3<T>::Zero()};
    Eigen::Vector3<T> acceleration_{Eigen::Vector3<T>::Zero()};
    T height_{0};
};

#endif