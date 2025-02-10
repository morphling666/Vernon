#ifndef SYMBOLIC_H
#define SYMBOLIC_H

#include "expression.h"
#include <Eigen/Eigen>

namespace Eigen {

using Matrix3e = Matrix3<Vernon::Symbolic::Expression>;
using Matrix3s = Matrix3<Vernon::Symbolic::Symbol>;
using Matrix4e = Matrix4<Vernon::Symbolic::Expression>;
using Matrix4s = Matrix4<Vernon::Symbolic::Symbol>;
using MatrixXe = MatrixX<Vernon::Symbolic::Expression>;
using MatrixXs = MatrixX<Vernon::Symbolic::Symbol>;

using Vector3e = Vector3<Vernon::Symbolic::Expression>;
using Vector3s = Vector3<Vernon::Symbolic::Symbol>;
using Vector4e = Vector4<Vernon::Symbolic::Expression>;
using Vector4s = Vector4<Vernon::Symbolic::Symbol>;
using VectorXe = VectorX<Vernon::Symbolic::Expression>;
using VectorXs = VectorX<Vernon::Symbolic::Symbol>;

typedef AngleAxis<Vernon::Symbolic::Expression> AngleAxise;

// permits to get the epsilon, dummy_precision, lowest, highest functions
template <> struct NumTraits<Vernon::Symbolic::Expression> : GenericNumTraits<Vernon::Symbolic::Expression> {
    typedef Vernon::Symbolic::Expression Real;
    typedef Vernon::Symbolic::Expression NonInteger;
    typedef Vernon::Symbolic::Expression Nested;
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
namespace Vernon {
namespace Symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col);

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row);

template <int Rows> Eigen::Vector<Vernon::Symbolic::Symbol, Rows> makeVectorSymbol(const std::string &name) {
    Eigen::Vector<Vernon::Symbolic::Symbol, Rows> vector;
    for (int i = 0; i < Rows; ++i) {
        vector(i) = Symbol(name + "_" + std::to_string(i));
    }
    return vector;
}

template <int Rows, int Cols>
Eigen::Matrix<Vernon::Symbolic::Symbol, Rows, Cols> makeMatrixSymbol(const std::string &name) {
    Eigen::Matrix<Vernon::Symbolic::Symbol, Rows, Cols> matrix;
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
Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols>
simplify(const Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> &expr) {
    Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> e;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            e(i, j) = expr(i, j).simplify();
        }
    }
    return e;
}

template <int Rows, int Cols>
std::ostream &operator<<(std::ostream &o, const Eigen::Matrix<Vernon::Symbolic::Expression, Rows, Cols> &expr) {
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

} // namespace Symbolic
} // namespace Vernon

#endif