#ifndef VERNON_MATH_SYMBOLIC_H
#define VERNON_MATH_SYMBOLIC_H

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
    static inline Real highest() { return Real(std::numeric_limits<double>::max()); }
    static inline Real lowest() { return Real(std::numeric_limits<double>::lowest()); }
    enum {
        IsComplex = 0,
        IsInteger = 0,
        IsSigned = 1,
        // RequireInitialization = 1 so Eigen value-initializes (default-constructs) each
        // element when allocating. Expression has non-trivial copy/move assignment that
        // assumes the LHS is a valid object; without init, e.g. "VectorX<Expression> Gx = G*x"
        // would assign into uninitialized memory and trigger UB/ASAN.
        RequireInitialization = 1,
        ReadCost = 1,
        AddCost = 3,
        MulCost = 3
    };
};

template <> struct ScalarBinaryOpTraits<vernon::symbolic::Expression, double> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <> struct ScalarBinaryOpTraits<double, vernon::symbolic::Expression> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Expression, double,
                            internal::scalar_conj_product_op<vernon::symbolic::Expression, double>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<double, vernon::symbolic::Expression,
                            internal::scalar_conj_product_op<double, vernon::symbolic::Expression>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <> struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, double> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <> struct ScalarBinaryOpTraits<double, vernon::symbolic::Symbol> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, double,
                            internal::scalar_conj_product_op<vernon::symbolic::Symbol, double>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<double, vernon::symbolic::Symbol,
                            internal::scalar_conj_product_op<double, vernon::symbolic::Symbol>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, double,
                            internal::scalar_difference_op<vernon::symbolic::Symbol, double>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<double, vernon::symbolic::Symbol,
                            internal::scalar_difference_op<double, vernon::symbolic::Symbol>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <> struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, vernon::symbolic::Expression> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <> struct ScalarBinaryOpTraits<vernon::symbolic::Expression, vernon::symbolic::Symbol> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, vernon::symbolic::Expression,
                            internal::scalar_conj_product_op<vernon::symbolic::Symbol, vernon::symbolic::Expression>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Expression, vernon::symbolic::Symbol,
                            internal::scalar_conj_product_op<vernon::symbolic::Expression, vernon::symbolic::Symbol>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Symbol, vernon::symbolic::Expression,
                            internal::scalar_difference_op<vernon::symbolic::Symbol, vernon::symbolic::Expression>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Expression, vernon::symbolic::Symbol,
                            internal::scalar_difference_op<vernon::symbolic::Expression, vernon::symbolic::Symbol>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

template <>
struct ScalarBinaryOpTraits<vernon::symbolic::Expression, vernon::symbolic::Symbol,
                            internal::assign_op<vernon::symbolic::Expression, vernon::symbolic::Symbol>> {
    // 定义运算后的返回类型（根据你的需求选择）
    typedef vernon::symbolic::Expression ReturnType;
};

} // namespace Eigen
namespace vernon {
namespace symbolic {

Eigen::MatrixXs makeMatrixSymbol(const std::string &name, int row, int col);

Eigen::VectorXs makeVectorSymbol(const std::string &name, int row);

template <int Rows> Eigen::Vector<Symbol, Rows> makeVectorSymbol(const std::string &name) {
    Eigen::Vector<Symbol, Rows> vector;
    for (int i = 0; i < Rows; ++i) {
        vector(i) = Symbol(name + "_" + std::to_string(i), Symbol::Type::Continuous);
    }
    return vector;
}

template <int Rows, int Cols> Eigen::Matrix<Symbol, Rows, Cols> makeMatrixSymbol(const std::string &name) {
    Eigen::Matrix<Symbol, Rows, Cols> matrix;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            matrix(i, j) = Symbol(name + "_" + std::to_string(i) + "_" + std::to_string(j), Symbol::Type::Continuous);
        }
    }
    return matrix;
}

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
Eigen::Matrix<Expression, Rows, Cols> simplify(const Eigen::Matrix<Expression, Rows, Cols> &expr) {
    Eigen::Matrix<Expression, Rows, Cols> e;
    for (int i = 0; i < Rows; ++i) {
        for (int j = 0; j < Cols; ++j) {
            e(i, j) = expr(i, j).simplify();
        }
    }
    return e;
}

template <int Rows, int Cols>
std::ostream &operator<<(std::ostream &o, const Eigen::Matrix<Expression, Rows, Cols> &expr) {
    for (int i = 0; i < expr.rows(); ++i) {
        o << "[ ";
        for (int j = 0; j < expr.cols(); ++j) {
            o << expr(i, j) << " ";
        }
        o << "]\n";
    }
    return o;
}

template <int Rows, int Cols> std::ostream &operator<<(std::ostream &o, const Eigen::Matrix<Symbol, Rows, Cols> &syms) {
    for (int i = 0; i < syms.rows(); ++i) {
        o << "[ ";
        for (int j = 0; j < syms.cols(); ++j) {
            o << syms(i, j) << " ";
        }
        o << "]\n";
    }
    return o;
}

} // namespace symbolic
} // namespace vernon

#endif