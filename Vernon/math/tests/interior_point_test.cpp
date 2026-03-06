#include "macro.h"
#include "math/solvers/log_domain_ip_solver.h"
#include <gtest/gtest.h>
#include <random>
using namespace vernon;

// min_x f(x) = x^T*Q*x + q^T*x
// s.t.  Ax - b = 0
//       Gx - h >= 0
// L(x,\mu,\lambda) = f(x) + \mu*(Ax-b)-\lambda*(Gx-h)
// A. KKT Conditions
// df/dx+A^T*\mu-G^T*\lambda = 0    stationary
// Ax - b = 0                   primal feasibility
// Gx - h >= 0
// \lambda >= 0                 dual feasibility
// \lambda*(Gx-h)=0               complementarity

// B. Relax Complementarity
// Gx - h = s
// s >= 0
// \lambda s = 1^T \rou

// C. Log-domain Substitution
// \lambda = sqrt(\rou)*e^{-\delta}
// s = sqrt(\rou)*e^{\delta}
// final conditions:
// df/dx+A^T*\mu-G^T*sqrt(\rou)*e^{-\delta} = 0
// Ax - b = 0
// Gx - h = sqrt(\rou)*e^{\delta}

TEST(InteriorPointMethodTest, Solver) {
    Eigen::Matrix4d Q;
    // Symmetric 4x4: rows (1,0.3,0,0), (0.3,1,sqrt2,0), (0,sqrt2,0,0), (0,0,0,2)
    Q << 1, 0.3, 0, 0, 0.3, 1, std::sqrt(2), 0, 0, std::sqrt(2), 0, 0, 0, 0, 0, 2;
    Eigen::Vector4d q(-2, 3.4, 2, 4);
    LogDomainInteriorPointSolver solver;
    solver.addQuadraticCost(Q, q);
    // equality constraint
    // Ax - b = 0
    // [0 0 1 1]z - 1 = 0
    // [-1 2.3 1 -2]z - 3 = 0
    Eigen::MatrixXd A(2, 4);
    A << 0, 0, 1, 1, -1, 2.3, 1, -2;
    Eigen::Vector2d b(1, 3);
    solver.addEqualityConstraint([A, b](const Eigen::VectorXd &x) { return A * x - b; },
                                 [A](const Eigen::VectorXd &x) { return A.transpose(); });
    // inequality constraint
    // Gx - h >= 0
    // -y+1>=0       [-1 0 0 0]  [0 -1 0 0]
    // y+0.5>=0      [1  0 0 0]  [0 1  0 0]
    // -a+1>=0       [0  0 -1 0]
    // a+1>=0        [0  0  0 1]
    // -b+1>=0       [0  0  0 -1]
    // b+1>=0        [0  0  0 1]
    Eigen::MatrixXd G(8, 4);
    G << -1, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1, 0, 0, 0, -1, 0, 0, 0, 1;
    Eigen::VectorXd h(8);
    h << -1, -0.5, -1, -0.5, -1, -1, -1, -1;
    solver.addInequalityConstraint([G, h](const Eigen::VectorXd &x) { return G * x - h; },
                                   [G](const Eigen::VectorXd &x) { return G.transpose(); });
    Eigen::VectorXd y_a_b = solver.getSolution().segment(0, 4);
    std::cout << "cost1=" << 0.5 * y_a_b.transpose() * Q * y_a_b + q.dot(y_a_b) << std::endl;
    // test original answer, but seems my solution got a better result
    // y_a_b.segment(0, 2) = Eigen::Vector2d(-0.080823, 0.834424);
    std::cout << "cost2=" << 0.5 * y_a_b.transpose() * Q * y_a_b + q.dot(y_a_b) << std::endl;
    std::cout << "Ax-b=" << A * y_a_b - b << std::endl;
    std::cout << "Gx-h=" << G * y_a_b - h << std::endl;
    std::cout << "y_a_b=" << y_a_b << std::endl;
    Eigen::VectorXd inequality = G * y_a_b - h;
    EXPECT_LT((A * y_a_b - b).norm(), 1e-3);
    for (int i = 0; i < inequality.size(); ++i) {
        EXPECT_GT(inequality(i), -1e-7);
    }
    EXPECT_LT((y_a_b.segment(0, 2) - Eigen::Vector2d(-0.5, 0.652174)).norm(), 1e-3);
    EXPECT_LT(std::abs(y_a_b(2) - 1), 1e-3);
    EXPECT_LT(std::abs(y_a_b(3)), 1e-3);
}