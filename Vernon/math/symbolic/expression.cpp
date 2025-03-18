#include "expression.h"
#include "env.h"

namespace vernon {
namespace symbolic {

Expression::Expression(const Symbol &s) : expression_(s.expression_) {}

std::vector<Symbol> Expression::freeSymbols() const {
    std::vector<Symbol> symbols;
    py::set sym_set = expression_.attr("free_symbols").cast<py::set>();
    for (const auto &symbol : sym_set) {
        // for (py::handle symbol : sym_set) {
        Symbol::Id sym_id = symbol.attr("name").cast<std::string>();
        auto [name, type] = Symbol::parseFromId(sym_id);
        symbols.emplace_back(name, type);
    }
    return symbols;
}

int Expression::totalDegree() const {
    if (!is_polynomial()) {
        // invalid degree if not polynomial
        return -1;
    }
    if (*this == Expression(1)) {
        return 0;
    }
    return expression_.attr("as_poly")().attr("total_degree")().cast<int>();
}

Expression Expression::diff(const Symbol &s, int times) const {
    return PyEnv::pyModule("sympy").attr("diff")(expression_, s.expression_, times);
}

Expression Expression::integrate(const Symbol &s, int times) const {
    return PyEnv::pyModule("sympy").attr("integrate")(expression_, s.expression_);
}

std::vector<std::pair<Expression, double>> Expression::getCoefficientsDict() const {
    py::dict py_dict = expression_.attr("as_coefficients_dict")();
    std::vector<std::pair<Expression, double>> cpp_map;

    // 遍历 Python 字典的键值对
    for (auto item : py_dict) {
        // 处理键：将 Python 对象转换为字符串
        py::handle key = item.first;
        // 处理值：将系数转换为 double
        py::handle value = item.second;
        double coeff = value.cast<double>();
        // std::cout << "expr=" << Expression(key.cast<py::object>()) << std::endl;
        // 存入 C++ map
        cpp_map.emplace_back(Expression(key.cast<py::object>()), coeff);
    }
    return cpp_map;
}

Expression Expression::operator-() const { return -expression_; }

Expression Expression::operator+(const Expression &e) const { return expression_ + e.expression_; }

Expression Expression::operator-(const Expression &e) const { return expression_ - e.expression_; }

Expression Expression::operator*(const Expression &e) const { return expression_ * e.expression_; }

Expression Expression::operator/(const Expression &e) const { return expression_ / e.expression_; }

Expression Expression::operator^(const Expression &e) const { return pow(e); }

Expression &Expression::operator+=(const Expression &e) {
    expression_ = expression_ + e.expression_;
    return *this;
}

Expression &Expression::operator-=(const Expression &e) {
    expression_ = expression_ - e.expression_;
    return *this;
}

Expression &Expression::operator*=(const Expression &e) {
    expression_ = expression_ * e.expression_;
    return *this;
}

Expression &Expression::operator/=(const Expression &e) {
    expression_ = expression_ / e.expression_;
    return *this;
}

bool Expression::operator==(const Expression &e) const {
    return expression_.attr("equals")(e.expression_).cast<bool>();
}

bool Expression::operator!=(const Expression &e) const { return !(*this == e); }

bool Expression::operator>(const Expression &e) const { return true; }

bool Expression::operator<(const Expression &e) const { return true; }

bool Expression::operator>=(const Expression &e) const { return true; }

bool Expression::operator<=(const Expression &e) const { return true; }

Expression Expression::pow(const vernon::symbolic::Expression &power) const {
    return PyEnv::pyModule("sympy").attr("Pow")(expression_, power.expression_);
}

Expression Expression::exp() const { return PyEnv::pyModule("sympy").attr("exp")(expression_); }

Expression Expression::log() const { return PyEnv::pyModule("sympy").attr("log")(expression_); }

Expression Expression::sin() const { return PyEnv::pyModule("sympy").attr("sin")(expression_); }

Expression Expression::cos() const { return PyEnv::pyModule("sympy").attr("cos")(expression_); }

Expression Expression::sinh() const { return PyEnv::pyModule("sympy").attr("sinh")(expression_); }

Expression Expression::cosh() const { return PyEnv::pyModule("sympy").attr("log")(expression_); }

Expression Expression::sqrt() const { return PyEnv::pyModule("sympy").attr("sqrt")(expression_); }

vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power) {
    return base.pow(power);
}

vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti) { return anti.log(); }

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e) { return e.sin(); }

vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e) { return e.cos(); }

vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e) { return e.sinh(); }

vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e) { return e.cosh(); }

vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e) { return e.exp(); }

vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e) { return e.sqrt(); }

std::tuple<std::string, Symbol::Type> Symbol::parseFromId(const Symbol::Id &sym_id) {
    auto pos = sym_id.find_last_of("_");
    std::string name = sym_id.substr(0, pos);
    Symbol::Type type = stringToEnum(sym_id.substr(pos + 1)).unwrap();
    return {name, type};
}

} // namespace symbolic
} // namespace vernon

namespace std {
vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power) {
    return base.pow(power);
}

vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti) { return anti.log(); }

vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e) { return e.sin(); }

vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e) { return e.cos(); }

vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e) { return e.sinh(); }

vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e) { return e.cosh(); }

vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e) { return e.exp(); }

vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e) { return e.sqrt(); }

} // namespace std
