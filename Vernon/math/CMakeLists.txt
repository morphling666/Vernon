add_library(
    VernonMath STATIC
    decision_variable.cpp
    optimization/mathematical_program.cpp
    optimization/mathematical_program_result.cpp
    solvers/constraint.cpp
    solvers/cost.cpp
    solvers/evaluator_base.cpp
    solvers/interior_point_solver.cpp
    solvers/osqp_solver.cpp
    solvers/program_model.cpp
    solvers/solver_base.cpp
    solvers/solver_options.cpp
    solvers/sparse_qp.cpp)
target_include_directories(VernonMath PUBLIC ${CMAKE_SOURCE_DIR}/Vernon)
target_link_libraries(VernonMath PUBLIC VernonUtils osqp)
