add_library(
    VernonRobotics STATIC
    controller/finite_horizon_linear_quadratic_regulator.cpp
    controller/linear_quadratic_regulator.cpp
    controller/mp_controller.cpp
    locomotion/convex_mpc.cpp
    locomotion/gait.cpp
    locomotion/locomotion.cpp
    locomotion/quadruped.cpp
    mjcf.cpp
    mjcf_assets.cpp
    planning/robot_constraints.cpp
    planning/trajectories/piecewise_polynomial.cpp
    planning/trajectories/piecewise_trajectory.cpp
    planning/trajectories/polynomial.cpp
    planning/trajectories/trajectory.cpp
    robot.cpp
    robot_assets.cpp
    robot_build.cpp
    urdf.cpp)
target_include_directories(VernonRobotics PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(
    VernonRobotics
    PUBLIC VernonMath VernonModel VernonPhysics
    PRIVATE tinyxml2)
