#include "expression.h"
#include <symengine/printers/latex.h>
#include <symengine/simplify.h>
#include <symengine/subs.h>

namespace vernon::symbolic {

std::vector<Symbol> Expression::freeSymbols() const {
    std::vector<Symbol> symbols;
    std::set<SymEngine::RCP<const SymEngine::Symbol>, SymEngine::RCPBasicKeyLess> internal_symbols;
    collectSymbols(get_basic(), internal_symbols);
    for (const auto &sym : internal_symbols) {
        auto [name, type] = Symbol::parseFromId(sym->get_name());
        symbols.emplace_back(name, type);
        // utils::println("name={}, type={}", name, static_cast<int>(type));
    }
    return symbols;
}

bool isPolynomialRec(const SymEngine::RCP<const SymEngine::Basic> &b) {
    // SymEngine::UPoly
    if (SymEngine::is_a_Number(*b)) {
        return true; // constants
    }
    if (SymEngine::is_a<SymEngine::Symbol>(*b)) {
        return true; // variables
    }
    if (SymEngine::is_a<SymEngine::Add>(*b) || SymEngine::is_a<SymEngine::Mul>(*b)) {
        // all args must be polynomials
        for (const auto &arg : b->get_args()) {
            if (!isPolynomialRec(arg)) {
                return false;
            }
        }
        return true;
    }
    if (SymEngine::is_a<SymEngine::Pow>(*b)) {
        auto base = b->get_args()[0];
        auto exp = b->get_args()[1];
        // exponent must be a non-negative integer
        if (!SymEngine::is_a<SymEngine::Integer>(*exp)) {
            return false;
        }

        if (SymEngine::rcp_static_cast<const SymEngine::Integer>(exp)->as_int() < 0) {
            return false;
        }
        return isPolynomialRec(base);
    }
    // any other type (functions like sin, cos, division) is not a polynomial
    return false;
}

bool Expression::isPolynomial() const { return isPolynomialRec(get_basic()); }

int degreeRec(const SymEngine::RCP<const SymEngine::Basic> &b) {
    if (SymEngine::is_a_Number(*b)) {
        return 0; // constants
    }
    if (SymEngine::is_a<SymEngine::Symbol>(*b)) {
        return 1; // variables
    }
    if (SymEngine::is_a<SymEngine::Add>(*b)) {
        int max_deg = -1;
        for (auto &arg : b->get_args()) {
            int d = degreeRec(arg);
            if (d < 0) {
                return -1; // not polynomial
            }
            max_deg = std::max(max_deg, d);
        }
        return max_deg;
    }
    if (SymEngine::is_a<SymEngine::Mul>(*b)) {
        int sum_deg = 0;
        for (auto &arg : b->get_args()) {
            int d = degreeRec(arg);
            if (d < 0) {
                return -1; // not polynomial
            }
            sum_deg += d;
        }
        return sum_deg;
    }
    if (SymEngine::is_a<SymEngine::Pow>(*b)) {
        auto pow = SymEngine::rcp_static_cast<const SymEngine::Pow>(b);
        auto base = pow->get_base();
        auto exp = pow->get_exp();
        if (!SymEngine::is_a<SymEngine::Integer>(*exp)) {
            return -1; // non-integer exponent → not polynomial
        }
        int n = SymEngine::rcp_static_cast<const SymEngine::Integer>(exp)->as_int();
        if (n < 0) {
            return -1; // negative exponent → not polynomial
        }
        int d = degreeRec(base);
        if (d < 0) {
            return -1;
        }
        return n * d;
    }
    return -1; // any other function (sin, exp, etc.) → not polynomial
}

int Expression::totalDegree() const { return degreeRec(get_basic()); }

// Helper: split a term into coefficient and monomial
std::pair<SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCP<const SymEngine::Basic>>
splitTerm(const SymEngine::RCP<const SymEngine::Basic> &term) {
    if (SymEngine::is_a_Number(*term)) {
        return {term, SymEngine::integer(1)};
    } else if (SymEngine::is_a<SymEngine::Mul>(*term)) {
        // Assume first argument is coefficient if numeric
        SymEngine::vec_basic args = term->get_args();
        SymEngine::RCP<const SymEngine::Basic> coeff = SymEngine::integer(1);
        SymEngine::RCP<const SymEngine::Basic> mono = SymEngine::integer(1);

        for (auto &arg : args) {
            if (SymEngine::is_a_Number(*arg)) {
                coeff = SymEngine::mul(coeff, arg); // accumulate numeric coefficients
            } else {
                mono = SymEngine::mul(mono, arg); // accumulate symbolic factors
            }
        }
        return {coeff, mono};
    }
    // otherwise coefficient=1, monomial=term itself
    return {SymEngine::integer(1), term};
}

Option<double> convertToDouble(const SymEngine::RCP<const SymEngine::Basic> &num) {
    if (SymEngine::is_a<SymEngine::Integer>(*num)) {
        auto n = SymEngine::rcp_static_cast<const SymEngine::Integer>(num);
        return SymEngine::mp_get_d(n->as_integer_class()); // convert mpz_class → double
    }
    if (SymEngine::is_a<SymEngine::Rational>(*num)) {
        auto q = SymEngine::rcp_static_cast<const SymEngine::Rational>(num);
        return q->as_rational_class().get_d(); // mpq_class → double
    }
    if (SymEngine::is_a<SymEngine::RealDouble>(*num)) {
        auto rd = SymEngine::rcp_static_cast<const SymEngine::RealDouble>(num);
        return rd->as_double();
    }
    return std::nullopt;
}

std::vector<std::pair<Expression, double>> Expression::getCoefficientsDict() const {
    Expression simp_expr = SymEngine::expand(get_basic());
    std::vector<std::pair<Expression, double>> dict;
    std::map<SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCP<const SymEngine::Basic>, SymEngine::RCPBasicKeyLess>
        out;
    SymEngine::RCP<const SymEngine::Basic> expr = simp_expr.get_basic();
    if (SymEngine::is_a<SymEngine::Add>(*expr)) {
        for (auto &arg : expr->get_args()) {
            auto pair = splitTerm(arg);
            if (out.count(pair.second))
                out[pair.second] = SymEngine::add(out[pair.second], pair.first);
            else
                out[pair.second] = pair.first;
        }
    } else {
        auto pair = splitTerm(expr);
        out[pair.second] = pair.first;
    }
    for (auto &[key, val] : out) {
        dict.emplace_back(Expression(key), convertToDouble(val).unwrap());
    }
    return dict;
}

Expression Expression::coeff(const Expression &pattern) const {
    if (SymEngine::eq(*pattern.get_basic(), *SymEngine::integer(1))) {
        // pattern is 1, directly return self
        return *this;
    }

    const auto &pat = pattern.get_basic();

    SymEngine::RCP<const SymEngine::Basic> total = SymEngine::integer(0);
    auto handle_term = [&total, &pat](const SymEngine::RCP<const SymEngine::Basic> &term) {
        if (SymEngine::eq(*term, *pat)) {
            total = SymEngine::add(total, SymEngine::integer(1));
            return;
        }
        if (SymEngine::is_a<SymEngine::Mul>(*term)) {
            bool find_pattern = false;
            SymEngine::RCP<const SymEngine::Basic> mul_expr = SymEngine::integer(1);
            for (auto &arg : term->get_args()) {
                if (!find_pattern && SymEngine::eq(*arg, *pat)) {
                    find_pattern = true;
                } else {
                    mul_expr = SymEngine::mul(mul_expr, arg);
                }
            }
            if (find_pattern) {
                total = SymEngine::add(total, mul_expr);
            }
        }
    };
    if (SymEngine::is_a<SymEngine::Add>(*get_basic())) {
        for (auto &arg : get_basic()->get_args()) {
            handle_term(arg);
        }
    } else {
        handle_term(get_basic());
    }

    return Expression(total);
}

Expression Expression::substitute(const Expression &a, const Expression &b) const {
    // direct match
    SymEngine::map_basic_basic subs_map;
    subs_map[a.get_basic()] = b.get_basic();
    return Expression(subs(subs_map));
}

Expression Expression::diff(const Symbol &s, int times) const {
    SymEngine::Expression expr(get_basic());
    while (times--) {
        expr = expr.diff(s.get_basic());
    }
    return Expression(expr);
}

Expression Expression::integrate(const Symbol &s, int times) const {
    /// FIXME: real inegrate implement
    return *this;
}

Expression Expression::simplify() const { return SymEngine::simplify(get_basic()); }

std::string Expression::toLatex() const {
    SymEngine::LatexPrinter printer;
    return printer.apply(*get_basic());
}

void Expression::collectSymbols(
    const SymEngine::RCP<const SymEngine::Basic> &b,
    std::set<SymEngine::RCP<const SymEngine::Symbol>, SymEngine::RCPBasicKeyLess> &symbols) const {
    if (SymEngine::is_a<SymEngine::Symbol>(*b)) {
        symbols.insert(SymEngine::rcp_static_cast<const SymEngine::Symbol>(b));
    }
    for (auto &arg : b->get_args()) {
        collectSymbols(arg, symbols);
    }
}

Symbol::Symbol(std::string name, Type type)
    : Expression(SymEngine::symbol(utils::format("{}_{}", name, enumToString(type).unwrap()))),
      sym_name_(std::move(name)), type_(type) {}

Symbol::Id Symbol::getId() const {
    const auto &basic = get_basic();
    if (SymEngine::is_a<SymEngine::Symbol>(*basic)) {
        auto sym = SymEngine::rcp_static_cast<const SymEngine::Symbol>(basic);
        return sym->get_name();
    }
    return "";
}

std::tuple<std::string, Symbol::Type> Symbol::parseFromId(const Symbol::Id &sym_id) {
    auto pos = sym_id.find_last_of("_");
    std::string name = sym_id.substr(0, pos);
    Symbol::Type type = stringToEnum(sym_id.substr(pos + 1)).unwrap();
    return {name, type};
}

Expression pow(const Expression &base, const Expression &power) {
    return SymEngine::pow(base.get_basic(), power.get_basic());
}

Expression log(const Expression &anti) { return SymEngine::log(anti.get_basic()); }

Expression sin(const Expression &e) { return SymEngine::sin(e.get_basic()); }

Expression cos(const Expression &e) { return SymEngine::cos(e.get_basic()); }

Expression sinh(const Expression &e) { return SymEngine::sinh(e.get_basic()); }

Expression cosh(const Expression &e) { return SymEngine::cosh(e.get_basic()); }

Expression exp(const Expression &e) { return SymEngine::exp(e.get_basic()); }

Expression sqrt(const Expression &e) { return SymEngine::sqrt(e.get_basic()); }

} // namespace vernon::symbolic

// namespace std {
// vernon::symbolic::Expression pow(const vernon::symbolic::Expression &base, const vernon::symbolic::Expression &power)
// {
//     return vernon::symbolic::pow(base, power);
// }

// vernon::symbolic::Expression log(const vernon::symbolic::Expression &anti) { return vernon::symbolic::log(anti); }

// vernon::symbolic::Expression sin(const vernon::symbolic::Expression &e) { return vernon::symbolic::sin(e); }

// vernon::symbolic::Expression cos(const vernon::symbolic::Expression &e) { return vernon::symbolic::cos(e); }

// vernon::symbolic::Expression sinh(const vernon::symbolic::Expression &e) { return vernon::symbolic::sinh(e); }

// vernon::symbolic::Expression cosh(const vernon::symbolic::Expression &e) { return vernon::symbolic::cosh(e); }

// vernon::symbolic::Expression exp(const vernon::symbolic::Expression &e) { return vernon::symbolic::exp(e); }

// vernon::symbolic::Expression sqrt(const vernon::symbolic::Expression &e) { return vernon::symbolic::sqrt(e); }

// } // namespace std