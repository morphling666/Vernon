#ifndef NUMERIC_H
#define NUMERIC_H

#include <complex>
#include <typeindex>
#include <unordered_map>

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

static std::unordered_map<std::type_index, int> index_to_id = {
    {std::type_index(typeid(unsigned char)), 0},
    {std::type_index(typeid(unsigned short)), 1},
    {std::type_index(typeid(unsigned)), 2},
    {std::type_index(typeid(unsigned long)), 3},
    {std::type_index(typeid(unsigned long long)), 4},
    {std::type_index(typeid(char)), 5},
    {std::type_index(typeid(short)), 6},
    {std::type_index(typeid(int)), 7},
    {std::type_index(typeid(long)), 8},
    {std::type_index(typeid(long long)), 9},
    {std::type_index(typeid(float)), 10},
    {std::type_index(typeid(double)), 11},
    {std::type_index(typeid(std::complex<unsigned char>)), 12},
    {std::type_index(typeid(std::complex<unsigned short>)), 13},
    {std::type_index(typeid(std::complex<unsigned>)), 14},
    {std::type_index(typeid(std::complex<unsigned long>)), 15},
    {std::type_index(typeid(std::complex<unsigned long long>)), 16},
    {std::type_index(typeid(std::complex<char>)), 17},
    {std::type_index(typeid(std::complex<short>)), 18},
    {std::type_index(typeid(std::complex<int>)), 19},
    {std::type_index(typeid(std::complex<long>)), 20},
    {std::type_index(typeid(std::complex<long long>)), 21},
    {std::type_index(typeid(std::complex<float>)), 22},
    {std::type_index(typeid(std::complex<double>)), 23},
};

struct Number {
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> Number(T val) {
        m_value = std::make_unique<NumberStorage<T>>(val);
        type = index_to_id[std::type_index(typeid(T))];
    }
    Number(const Number &n) {
        m_value = n.m_value->clone();
        type = n.type;
    }
    const std::type_info &numericType() const { return m_value->type(); }
    Number &operator-() {
        switch (type) {
        case 0:
            m_value = std::make_unique<NumberStorage<unsigned char>>(-cast<unsigned char>());
            break;
        case 1:
            m_value = std::make_unique<NumberStorage<unsigned short>>(-cast<unsigned short>());
            break;
        case 2:
            m_value = std::make_unique<NumberStorage<unsigned>>(-cast<unsigned>());
            break;
        case 3:
            m_value = std::make_unique<NumberStorage<unsigned long>>(-cast<unsigned long>());
            break;
        case 4:
            m_value = std::make_unique<NumberStorage<unsigned long long>>(-cast<unsigned long long>());
            break;
        case 5:
            m_value = std::make_unique<NumberStorage<char>>(-cast<char>());
            break;
        case 6:
            m_value = std::make_unique<NumberStorage<short>>(-cast<short>());
            break;
        case 7:
            m_value = std::make_unique<NumberStorage<int>>(-cast<int>());
            break;
        case 8:
            m_value = std::make_unique<NumberStorage<long>>(-cast<long>());
            break;
        case 9:
            m_value = std::make_unique<NumberStorage<long long>>(-cast<long long>());
            break;
        case 10:
            m_value = std::make_unique<NumberStorage<float>>(-cast<float>());
            break;
        case 11:
            m_value = std::make_unique<NumberStorage<double>>(-cast<double>());
            break;
        }
        return *this;
    }
    Number &operator=(const Number &n) {
        m_value = n.m_value->clone();
        type = n.type;
        return *this;
    }
    Number operator+(const Number &n) const {
        int res_type = type > n.type ? type : n.type;
        switch (res_type) {
        case 0:
            return Number(cast<unsigned char>() + n.cast<unsigned char>());
        case 1:
            return Number(cast<unsigned short>() + n.cast<unsigned short>());
        case 2:
            return Number(cast<unsigned>() + n.cast<unsigned>());
        case 3:
            return Number(cast<unsigned long>() + n.cast<unsigned long>());
        case 4:
            return Number(cast<unsigned long long>() + n.cast<unsigned long long>());
        case 5:
            return Number(cast<char>() + n.cast<char>());
        case 6:
            return Number(cast<short>() + n.cast<short>());
        case 7:
            return Number(cast<int>() + n.cast<int>());
        case 8:
            return Number(cast<long>() + n.cast<long>());
        case 9:
            return Number(cast<long long>() + n.cast<long long>());
        case 10:
            return Number(cast<float>() + n.cast<float>());
        case 11:
            return Number(cast<double>() + n.cast<double>());
        }
        return Number(0);
    }
    Number operator-(const Number &n) const {
        int res_type = type > n.type ? type : n.type;
        switch (res_type) {
        case 0:
            return Number(cast<unsigned char>() - n.cast<unsigned char>());
        case 1:
            return Number(cast<unsigned short>() - n.cast<unsigned short>());
        case 2:
            return Number(cast<unsigned>() - n.cast<unsigned>());
        case 3:
            return Number(cast<unsigned long>() - n.cast<unsigned long>());
        case 4:
            return Number(cast<unsigned long long>() - n.cast<unsigned long long>());
        case 5:
            return Number(cast<char>() - n.cast<char>());
        case 6:
            return Number(cast<short>() - n.cast<short>());
        case 7:
            return Number(cast<int>() - n.cast<int>());
        case 8:
            return Number(cast<long>() - n.cast<long>());
        case 9:
            return Number(cast<long long>() - n.cast<long long>());
        case 10:
            return Number(cast<float>() - n.cast<float>());
        case 11:
            return Number(cast<double>() - n.cast<double>());
        }
        return Number(0);
    }
    Number operator*(const Number &n) const {
        int res_type = type > n.type ? type : n.type;
        switch (res_type) {
        case 0:
            return Number(cast<unsigned char>() * n.cast<unsigned char>());
        case 1:
            return Number(cast<unsigned short>() * n.cast<unsigned short>());
        case 2:
            return Number(cast<unsigned>() * n.cast<unsigned>());
        case 3:
            return Number(cast<unsigned long>() * n.cast<unsigned long>());
        case 4:
            return Number(cast<unsigned long long>() * n.cast<unsigned long long>());
        case 5:
            return Number(cast<char>() * n.cast<char>());
        case 6:
            return Number(cast<short>() * n.cast<short>());
        case 7:
            return Number(cast<int>() * n.cast<int>());
        case 8:
            return Number(cast<long>() * n.cast<long>());
        case 9:
            return Number(cast<long long>() * n.cast<long long>());
        case 10:
            return Number(cast<float>() * n.cast<float>());
        case 11:
            return Number(cast<double>() * n.cast<double>());
        }
        return Number(0);
    }
    Number operator/(const Number &n) const {
        int res_type = type > n.type ? type : n.type;
        switch (res_type) {
        case 0:
            return Number(cast<unsigned char>() / n.cast<unsigned char>());
        case 1:
            return Number(cast<unsigned short>() / n.cast<unsigned short>());
        case 2:
            return Number(cast<unsigned>() / n.cast<unsigned>());
        case 3:
            return Number(cast<unsigned long>() / n.cast<unsigned long>());
        case 4:
            return Number(cast<unsigned long long>() / n.cast<unsigned long long>());
        case 5:
            return Number(cast<char>() / n.cast<char>());
        case 6:
            return Number(cast<short>() / n.cast<short>());
        case 7:
            return Number(cast<int>() / n.cast<int>());
        case 8:
            return Number(cast<long>() / n.cast<long>());
        case 9:
            return Number(cast<long long>() / n.cast<long long>());
        case 10:
            return Number(cast<float>() / n.cast<float>());
        case 11:
            return Number(cast<double>() / n.cast<double>());
        }
        return Number(0);
    }
    Number &operator+=(const Number &n) {
        *this = *this + n;
        return *this;
    }
    Number &operator-=(const Number &n) {
        *this = *this - n;
        return *this;
    }
    Number &operator*=(const Number &n) {
        *this = *this * n;
        return *this;
    }
    Number &operator/=(const Number &n) {
        *this = *this / n;
        return *this;
    }
    bool operator==(const Number &n) const {
        Number tmp = *this - n;
        if (std::abs(tmp.cast<double>()) < 1e-10)
            return true;
        return false;
    }
    bool operator!=(const Number &n) const { return !(*this == n); }
    bool operator>=(const Number &n) const { return *this > n || *this == n; }
    bool operator<=(const Number &n) const { return *this < n || *this == n; }
    bool operator>(const Number &n) const {
        Number tmp = *this - n;
        if (tmp.cast<double>() > 1e-10)
            return true;
        return false;
    }
    bool operator<(const Number &n) const {
        Number tmp = *this - n;
        if (-tmp.cast<double>() > 1e-10)
            return true;
        return false;
    }
    template <typename T, typename = std::enable_if_t<std::is_arithmetic_v<T>, T>> T cast() const {
        switch (type) {
        case 0:
            return T(dynamic_cast<NumberStorage<unsigned char> *>(m_value.get())->value);
        case 1:
            return T(dynamic_cast<NumberStorage<unsigned short> *>(m_value.get())->value);
        case 2:
            return T(dynamic_cast<NumberStorage<unsigned> *>(m_value.get())->value);
        case 3:
            return T(dynamic_cast<NumberStorage<unsigned long> *>(m_value.get())->value);
        case 4:
            return T(dynamic_cast<NumberStorage<unsigned long long> *>(m_value.get())->value);
        case 5:
            return T(dynamic_cast<NumberStorage<char> *>(m_value.get())->value);
        case 6:
            return T(dynamic_cast<NumberStorage<short> *>(m_value.get())->value);
        case 7:
            return T(dynamic_cast<NumberStorage<int> *>(m_value.get())->value);
        case 8:
            return T(dynamic_cast<NumberStorage<long> *>(m_value.get())->value);
        case 9:
            return T(dynamic_cast<NumberStorage<long long> *>(m_value.get())->value);
        case 10:
            return T(dynamic_cast<NumberStorage<float> *>(m_value.get())->value);
        case 11:
            return T(dynamic_cast<NumberStorage<double> *>(m_value.get())->value);
        }
        return T(0);
    }
    std::string to_string() const {
        switch (type) {
        case 0:
            return std::to_string(dynamic_cast<NumberStorage<unsigned char> *>(m_value.get())->value);
        case 1:
            return std::to_string(dynamic_cast<NumberStorage<unsigned short> *>(m_value.get())->value);
        case 2:
            return std::to_string(dynamic_cast<NumberStorage<unsigned> *>(m_value.get())->value);
        case 3:
            return std::to_string(dynamic_cast<NumberStorage<unsigned long> *>(m_value.get())->value);
        case 4:
            return std::to_string(dynamic_cast<NumberStorage<unsigned long long> *>(m_value.get())->value);
        case 5:
            return std::to_string(dynamic_cast<NumberStorage<char> *>(m_value.get())->value);
        case 6:
            return std::to_string(dynamic_cast<NumberStorage<short> *>(m_value.get())->value);
        case 7:
            return std::to_string(dynamic_cast<NumberStorage<int> *>(m_value.get())->value);
        case 8:
            return std::to_string(dynamic_cast<NumberStorage<long> *>(m_value.get())->value);
        case 9:
            return std::to_string(dynamic_cast<NumberStorage<long long> *>(m_value.get())->value);
        case 10:
            return std::to_string(dynamic_cast<NumberStorage<float> *>(m_value.get())->value);
        case 11:
            return std::to_string(dynamic_cast<NumberStorage<double> *>(m_value.get())->value);
        }
        return "";
    }
    struct Storage {
        Storage() {}
        virtual std::unique_ptr<Storage> clone() const = 0;
        virtual const std::type_info &type() const = 0;
        virtual ~Storage() {}
    };
    template <typename T> struct NumberStorage : public Storage {
        NumberStorage(T val) : value(val) {}
        const std::type_info &type() const override { return typeid(T); }
        std::unique_ptr<Storage> clone() const override { return std::make_unique<NumberStorage<T>>(value); }
        T value;
    };
    int type;
    std::unique_ptr<Storage> m_value;
};

} // namespace Math
} // namespace Vernon

#endif