#include "symbolic.h"

namespace Vernon {
namespace Symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col) {
    Eigen::MatrixXs matrix(row, col);
    for (int i = 0; i < row; ++i) {
        for (int j = 0; j < col; ++j) {
            matrix(i, j) = Symbol(name + "_" + std::to_string(i) + "_" + std::to_string(j));
        }
    }
    return matrix;
}

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row) {
    Eigen::VectorXs vector(row);
    for (int i = 0; i < row; ++i) {
        vector(i) = Symbol(name + "_" + std::to_string(i));
    }
    return vector;
}

Eigen::MatrixXe diff(const Eigen::MatrixXe &expr, const Symbol &s) {
    Eigen::MatrixXe e(expr.rows(), expr.cols());
    for (int i = 0; i < expr.rows(); ++i) {
        for (int j = 0; j < expr.cols(); ++j) {
            e(i, j) = expr(i, j).diff(s).simplify();
        }
    }
    return e;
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

void addDepend(Eigen::VectorXs &syms, const Symbol &s) {
    for (int i = 0; i < syms.rows(); ++i) {
        syms(i).addDepend(s);
    }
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

} // namespace Symbolic
} // namespace Vernon