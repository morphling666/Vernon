//
// Created by teh on 1/12/2025.
//

#ifndef VERNON_POLYNOMIAL_H
#define VERNON_POLYNOMIAL_H

#pragma once

#include "utils/format.hpp"

#include <algorithm>
#include <complex>
#include <cstring>
#include <limits>
#include <map>
#include <numeric>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <unsupported/Eigen/Polynomials>

#include "math/symbolic/expression.h"
#include "utils/common.hpp"

namespace vernon {

/** A scalar multi-variate polynomial, modeled after the msspoly in spotless.
 *
 * Polynomial represents a list of additive Monomials, each one of which is a
 * product of a constant coefficient (of T, which by default is double) and any
 * number of distinct Terms (variables raised to positive integer powers).
 *
 * Variables are identified by integer indices rather than symbolic names, but
 * an automatic facility is provided to convert variable names up to four
 * characters into unique integers, provided those variables are named using
 * only lowercase letters and the "@#_." characters followed by a number.  For
 * example, valid names include "dx4" and "m_x".
 *
 * Monomials which have the same variables and powers may be constructed but
 * will be automatically combined: (3 * a * b * a) + (1.5 * b * a**2) will be
 * reduced to (4.5 * b * a**2) internally after construction.
 *
 * Polynomials can be added, subtracted, and multiplied.  They may only be
 * divided by scalars (of T) because Polynomials are not closed under division.
 *
 * @tparam_default_scalar
 */
template <typename T = double> class Polynomial {
public:
    typedef unsigned int VarType;
    /// This should be 'unsigned int' but MSVC considers a call to std::pow(...,
    /// unsigned int) ambiguous because it won't cast unsigned int to int.
    typedef int PowerType;
    typedef typename Eigen::NumTraits<T>::Real RealScalar;
    typedef std::complex<RealScalar> RootType;
    typedef Eigen::Matrix<RootType, Eigen::Dynamic, 1> RootsType;

    template <typename Rhs, typename Lhs> struct Product {
        typedef decltype(static_cast<Rhs>(0) * static_cast<Lhs>(0)) type;
    };

    /// An individual variable raised to an integer power; e.g. x**2.
    class Term {
    public:
        VarType var;
        PowerType power;

        bool operator==(const Term &other) const { return (var == other.var) && (power == other.power); }

        /// A comparison to allow std::lexicographical_compare on this class; does
        /// not reflect any sort of mathematical total order.
        bool operator<(const Term &other) const {
            return ((var < other.var) || ((var == other.var) && (power < other.power)));
        }
    };

    /// An additive atom of a Polynomial: The product of any number of
    /// Terms and a coefficient.
    class Monomial {
    public:
        T coefficient;
        std::vector<Term> terms; // a list of N variable ids

        bool operator==(const Monomial &other) const {
            return (coefficient == other.coefficient) && (terms == other.terms);
        }

        /// A comparison to allow std::lexicographical_compare on this class; does
        /// not reflect any sort of mathematical total order.
        bool operator<(const Monomial &other) const {
            return ((coefficient < other.coefficient) || ((coefficient == other.coefficient) && (terms < other.terms)));
        }

        int getDegree() const;
        int getDegreeOf(VarType var) const;
        bool hasSameExponents(const Monomial &other) const;
        bool hasVariable(const VarType &var) const;

        /// Factors this by other; returns 0 iff other does not divide this.
        Monomial factor(const Monomial &divisor) const;
    };

    /// Construct the vacuous polynomial, "0".
    Polynomial(void) : is_univariate_(true) {}

    /// Construct a Polynomial of a single constant. e.g. "5".
    // This is required for some Eigen operations when used in a
    // polynomial matrix.
    // NOLINTNEXTLINE(runtime/explicit) This conversion is desirable.
    Polynomial(const T &scalar);

    /// Construct a Polynomial consisting of a single Monomial, e.g. "5xy**3".
    Polynomial(const T coeff, const std::vector<Term> &terms);

    /// Construct a Polynomial from a sequence of Monomials.
    Polynomial(typename std::vector<Monomial>::const_iterator start,
               typename std::vector<Monomial>::const_iterator finish);

    /// Constructs a polynomial consisting of a single Monomial of the variable
    /// named `varname1`.
    ///
    /// @note: This constructor is only provided for T = double. For the other
    /// cases, a user should use the constructor with two arguments below (taking
    /// std::string and unsigned int). If we provided this constructor for T =
    /// AutoDiffXd and T = symbolic::Expression, there would be compiler errors
    /// for `Polynomial<T>(0)` as the following candidates are ambiguous:
    ///  - Polynomial(const T& scalar)
    ///  - Polynomial(const std::string& varname, const unsigned int num = 1)
    template <typename U = T>
    explicit Polynomial(const std::enable_if_t<std::is_same_v<U, double>, std::string> &varname)
        : Polynomial<T>(varname, 1) {}

    /// Construct a polynomial consisting of a single Monomial of the variable
    /// named varname + num.
    Polynomial(const std::string &varname, unsigned int num);

    /// Construct a single Monomial of the given coefficient and variable.
    Polynomial(const T &coeff, const VarType &v);

    /// A constructor for univariate polynomials: takes a vector of coefficients
    /// for the x**0, x**1, x**2, x**3... Monomials. All terms are always added,
    /// even if a coefficient is zero.
    template <typename Derived> explicit Polynomial(const Eigen::MatrixBase<Derived> &coefficients) {
        assert((coefficients.cols() == 1) || (coefficients.rows() == 1) || (coefficients.size() == 0));
        *this = Polynomial(WithCoefficients{coefficients.template cast<T>()});
    }

    /// Returns the number of unique Monomials (and thus the number of
    /// coefficients) in this Polynomial.
    int getNumberOfCoefficients() const;

    /** Returns the highest degree of any Monomial in this Polynomial.
     *
     * The degree of a multivariate Monomial is the product of the degrees of
     * each of its terms. */
    int getDegree() const;

    /// Returns true iff this is a sum of terms of degree 1, plus a constant.
    bool isAffine() const;

    /// If the polynomial is "simple" -- e.g. just a single term with
    /// coefficient 1 -- then returns that variable; otherwise returns 0.
    VarType getSimpleVariable() const;

    const std::vector<Monomial> &getMonomials() const;

    /** Returns the vector of the coefficients of the polynomial in the order
     * of powers of the variable - the [i]th element is the coefficient of the
     * variable raised to the ith power.
     *
     * @throws std::cerr if this Polynomial is not univariate.
     */
    Eigen::VectorX<T> getCoefficients() const;

    /// Returns a set of all of the variables present in this Polynomial.
    std::set<VarType> getVariables() const;

    /** Evaluate a univariate Polynomial at a specific point.
     *
     * Evaluates a univariate Polynomial at the given x.
     * @throws std::exception if this Polynomial is not univariate.
     *
     * @p x may be of any type supporting the ** and + operations (which can be
     * different from both CoefficientsType and RealScalar).
     *
     * This method may also be used for efficient evaluation of the derivatives of
     * the univariate polynomial, evaluated at @p x.  @p derivative_order = 0 (the
     * default) returns the polynomial value without differentiation.  @p
     * derivative_order = 1 returns the first derivative, etc.
     *
     * @pre derivative_order must be non-negative.
     */
    template <typename U> typename Product<T, U>::type evaluateUnivariate(const U &x, int derivative_order = 0) const {
        // Note: have to remove_const because Product<AutoDiff, AutoDiff>::type and
        // even Product<double, AutoDiff>::type returns const AutoDiff.
        typedef typename std::remove_const_t<typename Product<T, U>::type> ProductType;

        if (!is_univariate_)
            VERNON_PANIC("this method can only be used for univariate polynomials");

        assert(derivative_order >= 0);
        ProductType value = 0;
        using std::pow;
        for (typename std::vector<Monomial>::const_iterator iter = monomials_.begin(); iter != monomials_.end();
             iter++) {
            PowerType degree = iter->terms.empty() ? 0 : iter->terms[0].power;
            if (degree < derivative_order)
                continue;
            T coefficient = iter->coefficient;
            for (int i = 0; i < derivative_order; i++) {
                coefficient *= degree--;
            }
            if (degree == 0) {
                value += coefficient;
            } else if (degree == 1) {
                value += coefficient * x;
            } else { // degree > 1.
                value += coefficient * pow(static_cast<ProductType>(x), degree);
            }
        }
        return value;
    }

    /** Evaluate a multivariate Polynomial at a specific point.
     *
     * Evaluates a Polynomial with the given values for each variable.
     * @throws std::exception if the Polynomial contains variables for which
     * values were not provided.
     *
     * The provided values may be of any type which is std::is_arithmetic
     * (supporting the std::pow, *, and + operations) and need not be
     * CoefficientsType or RealScalar)
     */
    template <typename U>
    typename Product<T, U>::type evaluateMultivariate(const std::map<VarType, U> &var_values) const {
        using std::pow;
        typedef typename std::remove_const_t<typename Product<T, U>::type> ProductType;
        ProductType value = 0;
        for (const Monomial &monomial : monomials_) {
            ProductType monomial_value = monomial.coefficient;
            for (const Term &term : monomial.terms) {
                monomial_value *= pow(static_cast<ProductType>(var_values.at(term.var)), term.power);
            }
            value += monomial_value;
        }
        return value;
    }

    /** Substitute values for some but not necessarily all variables of a
     * Polynomial.
     *
     * Analogous to EvaluateMultivariate, but:
     *  (1) Restricted to T, and
     *  (2) Need not map every variable in var_values.
     *
     * Returns a Polynomial in which each variable in var_values has been
     * replaced with its value and constants appropriately combined.
     */
    Polynomial evaluatePartial(const std::map<VarType, T> &var_values) const;

    /// Replaces all instances of variable orig with replacement.
    void subs(const VarType &orig, const VarType &replacement);

    /// Replaces all instances of variable orig with replacement.
    // Polynomial Substitute(const VarType& orig,
    //                      const Polynomial& replacement) const;

    /** Takes the derivative of this (univariate) Polynomial.
     *
     * Returns a new Polynomial that is the derivative of this one in its sole
     * variable.
     * @throws std::exception if this Polynomial is not univariate.
     *
     * If derivative_order is given, takes the nth derivative of this
     * Polynomial.
     */
    Polynomial derivative(int derivative_order = 1) const;

    /** Takes the integral of this (univariate, non-constant) Polynomial.
     *
     * Returns a new Polynomial that is the indefinite integral of this one in
     * its sole variable.
     * @throws std::exception if this Polynomial is not univariate, or if it has
     * no variables.
     *
     * If integration_constant is given, adds that constant as the constant
     * term (zeroth-order coefficient) of the resulting Polynomial.
     */
    Polynomial integral(const T &integration_constant = 0.0) const;

    /** Returns true if this is a univariate polynomial */
    bool is_univariate() const;

    bool operator==(const Polynomial &other) const;

    Polynomial &operator+=(const Polynomial &other);

    Polynomial &operator-=(const Polynomial &other);

    Polynomial &operator*=(const Polynomial &other);

    Polynomial &operator+=(const T &scalar);

    Polynomial &operator-=(const T &scalar);

    Polynomial &operator*=(const T &scalar);

    Polynomial &operator/=(const T &scalar);

    const Polynomial operator+(const Polynomial &other) const;

    const Polynomial operator-(const Polynomial &other) const;

    const Polynomial operator-() const;

    const Polynomial operator*(const Polynomial &other) const;

    friend const Polynomial operator+(const Polynomial &p, const T &scalar) {
        Polynomial ret = p;
        ret += scalar;
        return ret;
    }

    friend const Polynomial operator+(const T &scalar, const Polynomial &p) {
        Polynomial ret = p;
        ret += scalar;
        return ret;
    }

    friend const Polynomial operator-(const Polynomial &p, const T &scalar) {
        Polynomial ret = p;
        ret -= scalar;
        return ret;
    }

    friend const Polynomial operator-(const T &scalar, const Polynomial &p) {
        Polynomial ret = -p;
        ret += scalar;
        return ret;
    }

    friend const Polynomial operator*(const Polynomial &p, const T &scalar) {
        Polynomial ret = p;
        ret *= scalar;
        return ret;
    }
    friend const Polynomial operator*(const T &scalar, const Polynomial &p) {
        Polynomial ret = p;
        ret *= scalar;
        return ret;
    }

    const Polynomial operator/(const T &scalar) const;

    /// A comparison to allow std::lexicographical_compare on this class; does
    /// not reflect any sort of mathematical total order.
    bool operator<(const Polynomial &other) const {
        // Just delegate to the default vector std::lexicographical_compare.
        return monomials_ < other.monomials_;
    }

    /** Returns the roots of this (univariate) Polynomial.
     *
     * Returns the roots of a univariate Polynomial as an Eigen column vector of
     * complex numbers whose components are of the RealScalar type.
     * @throws std::exception of this Polynomial is not univariate.
     */
    RootsType roots() const;

    //// TODO(jwnimmer-tri) Rewrite this as a fmt::formatter specialization.
    friend std::ostream &operator<<(std::ostream &os, const Monomial &m) {
        //    if (m.coefficient == 0) return os;

        bool print_star = false;
        if (m.coefficient == -1) {
            os << "-";
        } else if (m.coefficient != 1 || m.terms.empty()) {
            os << '(' << m.coefficient << ")";
            print_star = true;
        }

        for (typename std::vector<Term>::const_iterator iter = m.terms.begin(); iter != m.terms.end(); iter++) {
            if (print_star)
                os << '*';
            else
                print_star = true;
            os << idToVariableName(iter->var);
            if (iter->power != 1) {
                os << "^" << iter->power;
            }
        }
        return os;
    }

    friend std::ostream &operator<<(std::ostream &os, const Polynomial &poly) {
        if (poly.monomials_.empty()) {
            os << "0";
            return os;
        }

        for (typename std::vector<Monomial>::const_iterator iter = poly.monomials_.begin();
             iter != poly.monomials_.end(); iter++) {
            os << *iter;
            if (iter + 1 != poly.monomials_.end() && (iter + 1)->coefficient != -1)
                os << '+';
        }
        return os;
    }

    //@{
    /** Variable name/ID conversion facility. */
    static bool isValidVariableName(const std::string name);

    static VarType variableNameToId(const std::string name, unsigned int m = 1);

    static std::string idToVariableName(const VarType id);
    //@}

    template <typename U> friend Polynomial<U> pow(const Polynomial<U> &p, typename Polynomial<U>::PowerType n);

private:
    // A wrapper struct to help guide constructor overload resolution.
    struct WithCoefficients {
        Eigen::Ref<const Eigen::VectorX<T>> value;
    };

    explicit Polynomial(const WithCoefficients &coefficients);

    /// The Monomial atoms of the Polynomial.
    std::vector<Monomial> monomials_;

    /// True iff only 0 or 1 distinct variables appear in the Polynomial.
    bool is_univariate_;

    /// Sorts through Monomial list and merges any that have the same powers.
    void makeMonomialsUnique(void);

    // Constants for name characters and lengths
    constexpr static char kNameChars[] = "@#_.abcdefghijklmnopqrstuvwxyz";
    constexpr static unsigned int kNumNameChars = sizeof(kNameChars) - 1;
    constexpr static unsigned int kNameLength = 4;
    constexpr static unsigned int kMaxNamePart = 923521; // (kNumNameChars+1)^kNameLength;
};

/** Provides power function for Polynomial. */
template <typename T> Polynomial<T> pow(const Polynomial<T> &base, typename Polynomial<T>::PowerType exponent) {
    assert(exponent >= 0);
    if (exponent == 0) {
        return Polynomial<T>{1.0};
    }
    const Polynomial<T> pow_half{pow(base, exponent / 2)};
    if (exponent % 2 == 1) {
        return base * pow_half * pow_half; // Odd exponent case.
    } else {
        return pow_half * pow_half; // Even exponent case.
    }
}

template <typename T, int Rows, int Cols>
std::ostream &operator<<(std::ostream &os, const Eigen::Matrix<Polynomial<T>, Rows, Cols> &poly_mat) {
    for (int i = 0; i < poly_mat.rows(); i++) {
        os << "[ ";
        for (int j = 0; j < poly_mat.cols(); j++) {
            os << poly_mat(i, j);
            if (j < (poly_mat.cols() - 1))
                os << " , ";
        }
        os << " ]" << std::endl;
    }
    return os;
}

template <typename T> std::string Polynomial<T>::idToVariableName(const VarType id) {
    VarType name_part = (id / 2) % kMaxNamePart; // id/2 to be compatible w/
                                                 // msspoly, even though I'm not
                                                 // doing the trig support here

    unsigned int m = id / 2 / kMaxNamePart;
    unsigned int multiplier =
        static_cast<unsigned int>(std::pow(static_cast<double>(kNumNameChars + 1), static_cast<int>(kNameLength) - 1));
    char name[kNameLength + 1];
    int j = 0;
    for (int i = 0; i < static_cast<int>(kNameLength); i++) {
        unsigned int name_ind = (name_part / multiplier) % (kNumNameChars + 1);
        if (name_ind > 0)
            name[j++] = kNameChars[name_ind - 1];
        multiplier /= kNumNameChars + 1;
    }
    if (j == 0)
        name[j++] = kNameChars[0];
    name[j] = '\0';
    return std::string(name) + std::to_string((m + 1));
}

template <typename T> bool Polynomial<T>::isValidVariableName(const std::string name) {
    size_t len = name.length();
    if (len < 1)
        return false;
    for (size_t i = 0; i < len; i++)
        if (!strchr(kNameChars, name[i]))
            return false;
    return true;
}

template <typename T>
typename Polynomial<T>::VarType Polynomial<T>::variableNameToId(std::string name, const unsigned int m) {
    unsigned int multiplier = 1;
    VarType name_part = 0;
    for (int i = static_cast<int>(name.size()) - 1; i >= 0; i--) {
        const char *const character_match = strchr(kNameChars, name[i]);
        assert(character_match != nullptr);
        VarType offset = static_cast<VarType>(character_match - kNameChars);
        name_part += (offset + 1) * multiplier;
        multiplier *= kNumNameChars + 1;
    }
    if (name_part > kMaxNamePart) {
        VERNON_PANIC("name " + name + " (" + std::to_string(name_part) + ") exceeds max allowed");
    }
    const VarType maxId = std::numeric_limits<VarType>::max() / 2 / kMaxNamePart;
    if (m > maxId)
        VERNON_PANIC("name exceeds max ID");
    if (m < 1)
        VERNON_PANIC("m must be >0");
    return static_cast<VarType>(2) * (name_part + kMaxNamePart * (m - 1));
}

using Polynomiald = Polynomial<double>;

/// A column vector of polynomials; used in several optimization classes.
using VectorXPoly = Eigen::Matrix<Polynomiald, Eigen::Dynamic, 1>;

} // namespace vernon

#endif // VERNON_POLYNOMIAL_H
