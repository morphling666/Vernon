#ifndef RATIONAL_H
#define RATIONAL_H

#include "numeric.h"

#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace Vernon {
namespace Math {

template <typename T> class Rational {
public:
    enum RationalOutputType { Decimal, Fraction };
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
    Rational(double d) {
        static int base = std::numeric_limits<double>::radix;
        static std::vector<Rational<T>> digits(0);
        static Rational<T> rbase("0");
        Rational<T> rint("0"), rfrac("0"), rfact;
        double integer, fraction;
        int sign = (d < 0);

        // since we don't know the type T and base is usually small
        // we can increment to find rbase
        if (digits.size() == 0) {
            digits.resize(base);
            for (int i = 0; i < base; i++)
                digits[i] = rbase++;
        }

        if (sign)
            fraction = modf(-d, &integer);
        else
            fraction = modf(d, &integer);

        rfact = Rational<T>("1");
        while (floor(integer) != 0.0) {
            rint += digits[int(fmod(integer, base))];
            integer /= base;
            rint /= rbase;
            rfact *= rbase;
        }

        rint *= rfact;
        rfact = Rational<T>("1");
        while (fraction != 0.0) {
            rfrac *= rbase;
            rfact /= rbase;
            fraction *= base;
            fraction = modf(fraction, &integer);
            rfrac += digits[int(integer)];
        }
        rfrac *= rfact;
        if (sign)
            *this = -rint - rfrac;
        else
            *this = rint + rfrac;
    }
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

    // output type : decimal or fraction
    static RationalOutputType output_preference;
};

// This function is a global function.
// It should be in a global header file.
template <class T> T abs(const T &x) {
    if (x > zero(T()))
        return x;
    return -x;
}

template <class T> Rational<T> zero(Rational<T>) { return Rational<T>(zero(T())); }

template <class T> Rational<T> one(Rational<T>) { return Rational<T>(one(T())); }

class Number {
public:
    template <typename NumType> Number(NumType val) { _value = std::make_unique<NumberStorage<NumType>>(val); }
    bool has_value() const { return _value != nullptr; }
    const std::type_info &type() const { return _value ? _value->type() : typeid(void); }
    template <typename NumType> NumType cast() {
        auto tmp = dynamic_cast<NumberStorage<NumType> *>(_value.get());
        return static_cast<NumType>(tmp->value);
    }
    Number &operator=(const Number &num) {
        _value = num._value->clone();
        return *this;
    }
    template <typename NumType> Number &operator=(NumType val) {
        _value = std::make_unique<NumberStorage<NumType>>(val);
        return *this;
    }
    template <typename NumType> Number operator+(NumType val) {
        if (type() == typeid(int)) {
            auto tmp = cast<int>() + val;
            return Number(tmp);
        } else if (type() == typeid(double)) {
            auto tmp = cast<double>() + val;
            return Number(tmp);
        } else if (type() == typeid(Rational<int>)) {
            auto tmp = cast<Rational<int>>() + val;
            return Number(tmp);
        } else if (type() == typeid(Rational<double>)) {
            auto tmp = cast<Rational<double>>() + val;
            return Number(tmp);
        } else if (type() == typeid(std::complex<int>)) {
            auto tmp = cast<std::complex<int>>() + val;
            return Number(tmp);
        } else if (type() == typeid(std::complex<double>)) {
            auto tmp = cast<std::complex<double>>() + val;
            return Number(tmp);
        }
        return Number(val);
    }

private:
    struct StorageBase {
        virtual ~StorageBase() = default;
        virtual const std::type_info &type() const = 0;
        virtual std::unique_ptr<StorageBase> clone() const = 0;
    };
    template <typename NumType> struct NumberStorage : public StorageBase {
    public:
        NumberStorage() {}
        NumberStorage(NumType val) : value(val) {}
        const std::type_info &type() const override { return typeid(NumType); }
        std::unique_ptr<StorageBase> clone() const override { return std::make_unique<NumberStorage<NumType>>(value); }
        NumType value;
    };
    std::unique_ptr<StorageBase> _value;
};

} // namespace Math
} // namespace Vernon

#endif