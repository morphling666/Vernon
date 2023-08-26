#ifndef NUMERIC_H
#define NUMERIC_H

#include <complex>
#include <typeindex>

namespace Vernon {
namespace Math {

template <typename T> T zero(T) {
    static const T z = T() - T();
    return z;
}

template <typename T> T one(T) {
    static T z(zero(T()));
    static const T o = ++z;
    return o;
}

// template <> char zero(char) { return (char) 0; }
// template <> char one(char) { return (char) 1; }

// template <> short zero(short) { return (short) 0; }
// template <> short one(short) { return (short) 1; }

// template <> int zero(int) { return (int) 0; }
// template <> int one(int) { return (int) 1; }

// template <> long zero(long) { return (long) 0; }
// template <> long one(long) { return (long) 1; }

// template <> float zero(float) { return (float) 0.0; }
// template <> float one(float) { return (float) 1.0; }

// template <> double zero(double) { return (double) 0.0; }
// template <> double one(double) { return (double) 1.0; }

template <class T> std::complex<T> zero(std::complex<T>) { return std::complex<T>(zero(T())); }

template <class T> std::complex<T> one(std::complex<T>) { return std::complex<T>(one(T())); }

static std::unordered_map<std::type_index, int> type_order{{std::type_index(typeid(char)), 0},
                                                           {std::type_index(typeid(std::complex<double>)), 20}};

} // namespace Math
} // namespace Vernon

#endif