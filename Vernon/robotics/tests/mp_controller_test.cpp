#include <gtest/gtest.h>

#include "asset/asset_service.h"
#include "model/model_assets.h"
#include "model/prefab_physics.h"
#include "robotics/controller/mp_controller.h"
#include "robotics/robot.h"
#include "testing/common.h"
#include "world/transform_hierarchy.h"

using namespace vernon;
using namespace vernon::robotics;

class MPControllerTest : public AppTestEnvironment {
protected:
    MPControllerTest() { world_.addDerivation<TransformHierarchy>(); }

    std::unique_ptr<Robot> spawnAcrobot() {
        auto prefab = asset::AssetService::load<PrefabAsset>(asset::AssetId("robots/acrobot"));
        EXPECT_TRUE(prefab) << prefab.unwrap_err();
        auto spawned = physics::spawnSimulated(world_, *prefab.unwrap());
        EXPECT_TRUE(spawned) << spawned.unwrap_err();
        return std::make_unique<Robot>(world_, spawned.unwrap().nodes.front());
    }

    world::World world_;
};

static bool isLinear(const std::vector<Eigen::VectorXd> &x_traj_sample, double tolerance = 1e-4) {
    if (x_traj_sample.size() < 2)
        return true; // A single point is trivially linear

    Eigen::VectorXd diff = x_traj_sample[1] - x_traj_sample[0]; // Reference difference

    for (size_t i = 1; i <= 5; ++i) {
        Eigen::VectorXd current_diff = x_traj_sample[i + 1] - x_traj_sample[i];
        if (!current_diff.isApprox(diff, tolerance)) {
            return false; // Differences are not constant
        }
    }
    return true;
}

TEST_F(MPControllerTest, FiveStep) {
    const std::unique_ptr<Robot> robot = spawnAcrobot();
    int dof = robot->degreeOfFreedom();

    Eigen::VectorXd startState(2 * dof);
    startState.setZero();
    startState[0] = 1.0;
    Eigen::VectorXd targetState(2 * dof);
    targetState.setZero();
    targetState[0] = 1.1;

    int N = 5;
    float time_step = 20.0 / 1000;

    auto mpc = std::make_unique<MPController>(dof, N, time_step, robot->getModel());
    mpc->initConstraints(startState, targetState);
    ASSERT_TRUE(mpc->solve());
    auto result_x = mpc->getSolutionX();
    EXPECT_EQ(result_x.col(result_x.cols() - 1), targetState);

    // keep at the target state
    mpc->updateStates(targetState, targetState);
    ASSERT_TRUE(mpc->solve());
    auto result_x_stop = mpc->getSolutionX();
    EXPECT_EQ(result_x_stop.col(result_x_stop.cols() - 1), targetState);
}

TEST_F(MPControllerTest, TrajTest) {
    const std::unique_ptr<Robot> robot = spawnAcrobot();
    int dof = robot->degreeOfFreedom();

    Eigen::VectorXd startState(2 * dof);
    startState.setZero();
    Eigen::VectorXd targetState(2 * dof);
    targetState.setZero();
    targetState[0] = -0.4;

    int N = 21;
    double start_time = 0;
    double end_time = 0.4;
    float time_step = (end_time - start_time) / (N - 1);

    auto mpc = std::make_unique<MPController>(dof, N, time_step, robot->getModel());
    mpc->initConstraints(startState, targetState);
    ASSERT_TRUE(mpc->solve());

    PiecewisePolynomial<double> x_trajectory = mpc->reconstructStateTrajectory();
    PiecewisePolynomial<double> u_trajectory = mpc->reconstructInputTrajectory();

    double sampled_time_step = time_step / 10;
    int enhanced_N = N * 10;
    std::vector<Eigen::VectorXd> x_traj_sample;
    for (int i = 0; i <= enhanced_N; i++) {
        double i_time = i * sampled_time_step;
        EXPECT_NO_THROW(x_trajectory.value(i_time));
        x_traj_sample.emplace_back(x_trajectory.value(i_time));
    }

    EXPECT_TRUE(isLinear(x_traj_sample));
}
