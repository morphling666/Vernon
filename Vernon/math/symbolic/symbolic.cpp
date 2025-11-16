#include "symbolic.h"
#include "utils/format.hpp"

namespace vernon {
namespace symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col) {
    Eigen::MatrixXs matrix(row, col);
    for (int i = 0; i < row; ++i) {
        for (int j = 0; j < col; ++j) {
            // matrix(i, j) = Symbol(name + "_" + std::to_string(i) + "_" + std::to_string(j));
            matrix(i, j) = Symbol(utils::format("{}_{}_{}", name, i, j), Symbol::Type::Continuous);
        }
    }
    return matrix;
}

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row) {
    Eigen::VectorXs vector(row);
    for (int i = 0; i < row; ++i) {
        // vector(i) = Symbol(name + "_" + std::to_string(i));
        vector(i) = Symbol(utils::format("{}_{}", name, i), Symbol::Type::Continuous);
    }
    return vector;
}

Eigen::MatrixXe diff(const Eigen::VectorXe &expr, const Eigen::VectorXs &s) {
    Eigen::MatrixXe e(expr.size(), s.size());
    for (int i = 0; i < expr.size(); ++i) {
        for (int j = 0; j < s.size(); ++j) {
            e(i, j) = expr(i).diff(s(j)).simplify();
        }
    }
    return e;
}

Eigen::MatrixXe simplify(const Eigen::MatrixXe &expr) {
    Eigen::MatrixXe e(expr.rows(), expr.cols());
    for (int i = 0; i < expr.rows(); ++i) {
        for (int j = 0; j < expr.cols(); ++j) {
            e(i, j) = expr(i, j).simplify();
        }
    }
    return e;
}

} // namespace symbolic
} // namespace vernon