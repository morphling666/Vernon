#ifndef RATIONAL_H
#define RATIONAL_H

#include "numeric.h"

#include <cstdlib>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace Vernon {
namespace Math {

enum RationalOutputType { Decimal, Fraction };
// output type : decimal or fraction
static RationalOutputType output_preference = Fraction;
template <typename T> class Rational {
public:
    // Constructors and Destructor
    Rational() : _numerator(zero(T())), _denominator(one(T())) {}
    Rational(T N) : _numerator(N), _denominator(one(T())) {}
    Rational(T p, T q) : _numerator(p), _denominator(q) {
        if (_denominator == zero(T())) {
            // std::cerr << "Zero denominator in Rational Number " << endl;
            return;
        }
        if (q < zero(T())) {
            p = -p;
            q = -q;
        }
        normalize();
    }
    Rational(const std::string &s) {
        std::string s1 = s;
        std::string::size_type fraction, decimal, space;
        _numerator = zero(T());
        _denominator = one(T());
        // erase spaces
        space = s1.find(" ");
        while (space != std::string::npos) {
            s1.erase(space, 1);
            space = s1.find(" ");
        }
        bool sign = s1.find("-") == std::string::npos ? false : true;
        fraction = s1.find("/");
        decimal = s1.find(".");

        if (fraction != std::string::npos) {
            std::istringstream istr(s1.substr(0, fraction));
            istr >> _numerator;
            // the following line allows 1/2/3 == 1/6
            *this /= Rational<T>(s1.substr(fraction + 1));
        } else if (decimal != std::string::npos) {
            std::istringstream istr(s1.substr(0, decimal));
            istr >> _numerator;
            std::string s2 = s1.substr(decimal + 1);
            int power = s2.length(); // 10^power in denomenator
            // change aaa.bbbb -> aaa + bbbb/10000
            while (s2[0] == '0')
                s2.erase(0, 1);
            if (sign)
                *this -= Rational<T>(s2 + "/" + "1" + std::string(power, '0'));
            else
                *this += Rational<T>(s2 + "/" + "1" + std::string(power, '0'));
        } else {
            std::istringstream istr(s1);
            istr >> _numerator;
        }
    }
    Rational(double d) : Rational<T>(std::to_string(d)) {}
    ~Rational() {}
    // Conversion operator
    operator double() const { return double(_numerator) / double(_denominator); }

    // numerator of r
    T numerator() const { return _numerator; }
    // denominator of r
    T denominator() const { return _denominator; }
    // fractional part of r
    Rational<T> fraction() const {
        static Rational<T> zero(zero(T())), one(one(T()));
        Rational<T> temp(*this);

        if (temp < zero) {
            while (temp < zero)
                temp = temp + one;
            return temp - one;
        } else {
            while (zero < temp)
                temp = temp - one;
            return temp + one;
        }
    }
    // normalize the rational number
    void normalize() {
        T t;
        if (_numerator < zero(T()))
            t = -_numerator;
        else
            t = _numerator;
        t = gcd(t, _denominator);
        if (t > one(T())) {
            _numerator /= t;
            _denominator /= t;
        }
    }

    // Arithmetic operators and Relational operators
    Rational<T> &operator=(const Rational<T> &r) {
        _numerator = r._numerator;
        _denominator = r._denominator;
        return *this;
    }
    Rational<T> operator-() const { return Rational<T>(-_numerator, _denominator); }
    Rational<T> &operator+=(const Rational<T> &r) { return *this = *this + r; }
    Rational<T> &operator-=(const Rational<T> &r) { return *this = *this - r; }
    Rational<T> &operator*=(const Rational<T> &r) { return *this = *this * r; }
    Rational<T> &operator/=(const Rational<T> &r) { return *this = *this / r; }
    Rational<T> operator+(const Rational<T> &r) const {
        return Rational<T>(_numerator * r._denominator + r._numerator * _denominator, _denominator * r._denominator);
    }
    Rational<T> operator-(const Rational<T> &r) const {
        return Rational<T>(_numerator * r._denominator - r._numerator * _denominator, _denominator * r._denominator);
    }
    Rational<T> operator*(const Rational<T> &r) const {
        return Rational<T>(_numerator * r._numerator, _denominator * r._denominator);
    }
    Rational<T> operator/(const Rational<T> &r) const {
        return Rational<T>(_numerator * r._denominator, _denominator * r._numerator);
    }

    Rational<T> operator++() {
        _numerator += _denominator;
        return *this;
    }
    Rational<T> operator++(int) {
        Rational<T> r = *this;
        ++(*this);
        return r;
    }
    Rational<T> operator--() {
        _numerator -= _denominator;
        return *this;
    }
    Rational<T> operator--(int) {
        Rational<T> r = *this;
        --(*this);
        return r;
    }
    bool operator==(const Rational<T> &r) const {
        return (_numerator * r._denominator) == (r._numerator * _denominator);
    }
    bool operator!=(const Rational<T> &r) const { return !(*this == r); }
    bool operator>(const Rational<T> &r) const {
        return (_numerator * r._denominator - r._numerator * _denominator > zero(T()));
    }
    bool operator<(const Rational<T> &r) const {
        return (_numerator * r._denominator - r._numerator * _denominator < zero(T()));
    }
    bool operator>=(const Rational<T> &r) const { return (*this > r) || (*this == r); }
    bool operator<=(const Rational<T> &r) const { return (*this < r) || (*this == r); }

    static void output_style(RationalOutputType t) { output_preference = t; }
    std::string to_string() const {
        switch (output_preference) {
        case Fraction:
            if (_denominator == one(T()))
                return std::to_string(_numerator);
            return std::to_string(_numerator) + "/" + std::to_string(_denominator);
        case Decimal:
        default:
            return std::to_string(double(*this));
            break;
        }
        return std::to_string(double(*this));
    }
    friend std::ostream &operator<<(std::ostream &s, const Rational<T> &r);

private:
    // Data Fields : Numerator and Denominator
    T _numerator;
    T _denominator;

    // Private member function
    T gcd(T a, T b) {
        while (b > zero(T())) {
            T m = a % b;
            a = b;
            b = m;
        }
        return a;
    }
};

template <typename T> std::ostream &operator<<(std::ostream &s, const Rational<T> &r) {
    s << r.to_string();
    return s;
}
// This function is a global function.
// It should be in a global header file.
template <typename T> T abs(const T &x) {
    if (x > zero(T()))
        return x;
    return -x;
}

template <typename T> Rational<T> zero(Rational<T>) { return Rational<T>(zero(T())); }

template <typename T> Rational<T> one(Rational<T>) { return Rational<T>(one(T())); }

} // namespace Math
} // namespace Vernon

#endif