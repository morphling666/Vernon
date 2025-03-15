#ifndef SYMBOLIC_H
#define SYMBOLIC_H

#include "expression.h"
#include <Eigen/Eigen>

namespace Eigen {

using Matrix3e = Matrix3<vernon::symbolic::Expression>;
using Matrix3s = Matrix3<vernon::symbolic::Symbol>;
using Matrix4e = Matrix4<vernon::symbolic::Expression>;
using Matrix4s = Matrix4<vernon::symbolic::Symbol>;
using MatrixXe = MatrixX<vernon::symbolic::Expression>;
using MatrixXs = MatrixX<vernon::symbolic::Symbol>;

using Vector3e = Vector3<vernon::symbolic::Expression>;
using Vector3s = Vector3<vernon::symbolic::Symbol>;
using Vector4e = Vector4<vernon::symbolic::Expression>;
using Vector4s = Vector4<vernon::symbolic::Symbol>;
using VectorXe = VectorX<vernon::symbolic::Expression>;
using VectorXs = VectorX<vernon::symbolic::Symbol>;

using AngleAxise = AngleAxis<vernon::symbolic::Expression>;

// permits to get the epsilon, dummy_precision, lowest, highest functions
template <> struct NumTraits<vernon::symbolic::Expression> : GenericNumTraits<vernon::symbolic::Expression> {
    typedef vernon::symbolic::Expression Real;
    typedef vernon::symbolic::Expression NonInteger;
    typedef vernon::symbolic::Expression Nested;
    static inline Real epsilon() { return 0; }
    static inline Real dummy_precision() { return 0; }
    static inline int digits10() { return 0; }
    enum {
        IsComplex = 0,
        IsInteger = 0,
        IsSigned = 1,
        RequireInitialization = 1,
        ReadCost = 1,
        AddCost = 3,
        MulCost = 3
    };
};

} // namespace Eigen
namespace vernon {
namespace symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col);

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row);

template <int Rows> Eigen::Vector<vernon::symbolic::Symbol, Rows> makeVectorSymbol(const std::string &name) {
    Eigen::Vector<vernon::symbolic::Symbol, Rows> vector;
    for (int i = 0; i < Rows; ++i) {
        vector(i) = Symbol(name + "_" + std::to_string(i));
    }
    return vector;
}

template <int Rows, int Cols>
Eigen::Matrix<vernon::symbolic::Symbol, Rows, Cols> makeMatrixSymbol(const std::string &name) {
    Eigen::Matrix<vernon::symbolic::Symbol, Rows, Cols> matrix;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            matrix(i, j) = Symbol(name + "_" + std::to_string(i) + "_" + std::to_string(j));
        }
    }
    return matrix;
}

void addDepend(Eigen::VectorXs &syms, const Symbol &s);

template <typename T> Eigen::MatrixXe diff(const Eigen::MatrixX<T> &sym, const Symbol &s) {
    Eigen::MatrixXe e(sym.rows(), sym.cols());
    for (int i = 0; i < sym.rows(); ++i) {
        for (int j = 0; j < sym.cols(); ++j) {
            e(i, j) = sym(i, j).diff(s).simplify();
        }
    }
    return e;
}

Eigen::MatrixXe diff(const Eigen::VectorXe &expr, const Eigen::VectorXs &s);

Eigen::MatrixXe simplify(const Eigen::MatrixXe &expr);

template <int Rows, int Cols>
Eigen::Matrix<vernon::symbolic::Expression, Rows, Cols>
simplify(const Eigen::Matrix<vernon::symbolic::Expression, Rows, Cols> &expr) {
    Eigen::Matrix<vernon::symbolic::Expression, Rows, Cols> e;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            e(i, j) = expr(i, j).simplify();
        }
    }
    return e;
}

template <int Rows, int Cols>
std::ostream &operator<<(std::ostream &o, const Eigen::Matrix<vernon::symbolic::Expression, Rows, Cols> &expr) {
    for (int i = 0; i < Rows; ++i) {
        o << "[ ";
        for (int j = 0; j < Cols; ++j) {
            o << expr(i, j) << " ";
        }
        o << "]\n";
    }
    return o;
}

std::ostream &operator<<(std::ostream &o, const Eigen::MatrixXe &expr);

} // namespace symbolic
} // namespace vernon

#endif