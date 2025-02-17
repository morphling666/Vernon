//
// Created by teh on 1/5/2025.
//
#include "piecewise_polynomial.h"

#include <algorithm>
#include <utility>

#include <Eigen/SparseCore>

using Eigen::VectorXd;
using std::abs;
using std::clamp;
using std::max;
using std::runtime_error;
using std::vector;

template <typename T>
PiecewisePolynomial<T>::PiecewisePolynomial(const std::vector<PolynomialMatrix> &polynomials,
                                            const std::vector<T> &breaks)
    : PiecewiseTrajectory<T>(breaks), polynomials_(polynomials) {
    assert(breaks.size() == (polynomials.size() + 1));
    for (int i = 1; i < this->get_number_of_segments(); i++) {
        if (polynomials[i].rows() != polynomials[0].rows())
            throw std::runtime_error("The polynomial matrix for each segment must have the same number of "
                                     "rows.");
        if (polynomials[i].cols() != polynomials[0].cols())
            throw std::runtime_error("The polynomial matrix for each segment must have the same number of "
                                     "columns.");
    }
}

template <typename T>
PiecewisePolynomial<T>::PiecewisePolynomial(const std::vector<Polynomial<T>> &polynomials, const std::vector<T> &breaks)
    : PiecewiseTrajectory<T>(breaks) {
    assert(breaks.size() == (polynomials.size() + 1));

    for (size_t i = 0; i < polynomials.size(); i++) {
        PolynomialMatrix matrix(1, 1);
        matrix(0, 0) = polynomials[i];
        polynomials_.push_back(matrix);
    }
}

// template <typename T>
// PiecewisePolynomial<T>::~PiecewisePolynomial() = default;

template <typename T> std::unique_ptr<Trajectory<T>> PiecewisePolynomial<T>::DoClone() const {
    return std::make_unique<PiecewisePolynomial<T>>(*this);
}

template <typename T> PiecewisePolynomial<T> PiecewisePolynomial<T>::derivative(int derivative_order) const {
    assert(derivative_order >= 0);
    PiecewisePolynomial ret = *this;
    if (derivative_order == 0) {
        return ret;
    }
    for (auto it = ret.polynomials_.begin(); it != ret.polynomials_.end(); ++it) {
        PolynomialMatrix &matrix = *it;
        for (Eigen::Index row = 0; row < rows(); row++) {
            for (Eigen::Index col = 0; col < cols(); col++) {
                matrix(row, col) = matrix(row, col).Derivative(derivative_order);
            }
        }
    }
    return ret;
}

template <typename T>
Eigen::MatrixX<T> PiecewisePolynomial<T>::DoEvalDerivative(const T &t, int derivative_order) const {
    const int segment_index = this->get_segment_index(t);
    const T time = clamp(t, this->start_time(), this->end_time());
    Eigen::Matrix<T, PolynomialMatrix::RowsAtCompileTime, PolynomialMatrix::ColsAtCompileTime> ret(rows(), cols());
    for (Eigen::Index row = 0; row < rows(); row++) {
        for (Eigen::Index col = 0; col < cols(); col++) {
            ret(row, col) = EvaluateSegmentAbsoluteTime(segment_index, time, row, col, derivative_order);
        }
    }
    return ret;
}

template <typename T>
T PiecewisePolynomial<T>::EvaluateSegmentAbsoluteTime(int segment_index, const T &t, Eigen::Index row, Eigen::Index col,
                                                      int derivative_order) const {
    // assert(static_cast<int>(polynomials_.size()) > segment_index);
    return polynomials_[segment_index](row, col).EvaluateUnivariate(t - this->start_time(segment_index),
                                                                    derivative_order);
}

template <typename T> Eigen::Index PiecewisePolynomial<T>::do_rows() const {
    if (polynomials_.size() > 0) {
        return polynomials_[0].rows();
    } else {
        throw std::runtime_error("PiecewisePolynomial has no segments. Number of rows is undefined.");
    }
}

template <typename T> Eigen::Index PiecewisePolynomial<T>::do_cols() const {
    if (polynomials_.size() > 0) {
        return polynomials_[0].cols();
    } else {
        throw std::runtime_error("PiecewisePolynomial has no segments. Number of columns is undefined.");
    }
}

// Explicit template instantiation for double
template class PiecewisePolynomial<double>;