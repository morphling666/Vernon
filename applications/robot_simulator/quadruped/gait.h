#ifndef GAIT_H
#define GAIT_H

#include <Eigen/Eigen>
#include <queue>
#include <string>

class Gait {
public:
    virtual ~Gait() = default;

    virtual Eigen::Vector4d getContactState() = 0;
    virtual Eigen::Vector4d getSwingState() = 0;
    virtual const std::vector<int> &getMpcTable() const = 0;
    virtual void setIterations(int iterations_per_mpc, int current_iteration) = 0;
    virtual double getCurrentStanceTime(double mpc_time, int leg) = 0;
    virtual double getCurrentSwingTime(double mpc_time, int leg) = 0;
    virtual int getCurrentGaitPhase() = 0;
    virtual void debugPrint() {}

protected:
    Gait(std::string name);

private:
    std::string name_;
};

class OffsetDurationGait : public Gait {
public:
    OffsetDurationGait(int segment, Eigen::Vector4i offset, Eigen::Vector4i durations, std::string name);
    ~OffsetDurationGait() override = default;
    Eigen::Vector4d getContactState() override;
    Eigen::Vector4d getSwingState() override;
    const std::vector<int> &getMpcTable() const override;
    void setIterations(int iterations_per_mpc, int current_iteration) override;
    double getCurrentStanceTime(double mpc_time, int leg) override;
    double getCurrentSwingTime(double mpc_time, int leg) override;
    int getCurrentGaitPhase() override;
    void debugPrint() override;

private:
    std::vector<int> mpc_table_;
    Eigen::Vector4i offsets_;            // offset in mpc segments
    Eigen::Vector4i durations_;          // duration of step in mpc segments
    Eigen::Vector4d offsets_in_phase_;   // offsets in phase (0 to 1)
    Eigen::Vector4d durations_in_phase_; // durations in phase (0 to 1)
    int stance_;
    int swing_;
    int iteration_;
    int iterations_;
    double phase_{0};
};

#endif