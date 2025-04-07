#ifndef VERNON_OSQP_SOLVER_H
#define VERNON_OSQP_SOLVER_H

#include "utils/option.hpp"
#include <Eigen/Eigen>

namespace vernon {

class OSQPSolverInternal {
public:
    // constraint: lb<=C*x<=ub
    struct Constraint {
        Eigen::MatrixXd C;
        Eigen::VectorXd ub;
        Eigen::VectorXd lb;
    };
    struct Result {
        Eigen::VectorXd x;
    };
    OSQPSolverInternal(Eigen::MatrixXd Q, Eigen::MatrixXd q, Option<Constraint> constraint = std::nullopt);
    void setQuatraticCost(Eigen::MatrixXd Q, Eigen::MatrixXd q);
    void setConstraint(Constraint constraint);
    Result solve();

private:
    Eigen::MatrixXd Q_;
    Eigen::VectorXd q_;
    Option<Constraint> constraint_;
};

} // namespace vernon

#endif