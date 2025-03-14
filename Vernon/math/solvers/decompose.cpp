//
// Created by teh on 11/9/2024.
//
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

#include "decompose.h"
#include "math/eigen_type.h"
using std::ostringstream;
using std::runtime_error;
using std::string;

namespace vernon {

std::pair<VectorX<Symbol>, std::unordered_map<size_t, int>> ExtractVariablesFromExpression(const Expression &e) {
    int var_count = 0;
    const std::vector<Symbol> var_set = e.free_symbols();
    VectorX<Symbol> vars(var_set.size());
    std::unordered_map<Symbol::Id, int> map_var_to_index{};
    map_var_to_index.reserve(var_set.size());
    for (const Symbol &var : var_set) {
        map_var_to_index.emplace(var.get_id(), var_count);
        vars(var_count++) = var;
    }
    return make_pair(vars, map_var_to_index);
}

std::pair<VectorX<Symbol>, std::unordered_map<Symbol::Id, int>>
ExtractVariablesFromExpression(const Eigen::Ref<const VectorX<Expression>> &expressions) {
    std::vector<Symbol> var_vec;
    std::unordered_map<Symbol::Id, int> map_var_to_index{};
    for (int i = 0; i < expressions.rows(); ++i) {
        for (const Symbol &var : expressions(i).free_symbols()) {
            if (map_var_to_index.find(var.get_id()) == map_var_to_index.end()) {
                map_var_to_index.emplace(var.get_id(), var_vec.size());
                var_vec.push_back(var);
            }
        }
    }
    VectorX<Symbol> vars = Eigen::Map<VectorX<Symbol>>(var_vec.data(), var_vec.size());
    return make_pair(std::move(vars), std::move(map_var_to_index));
}

void DecomposeAffineExpressions(const Eigen::Ref<const VectorX<Expression>> &v, Eigen::MatrixXd *A, Eigen::VectorXd *b,
                                VectorX<Symbol> *vars) {
    // 0. Setup map_var_to_index and var_vec.
    std::unordered_map<Symbol::Id, int> map_var_to_index;
    std::tie(*vars, map_var_to_index) = ExtractVariablesFromExpression(v);

    // 1. Construct decompose v as
    // v = A * vars + b
    *A = Eigen::MatrixXd::Zero(v.rows(), vars->rows());
    *b = Eigen::VectorXd::Zero(v.rows());
    Eigen::RowVectorXd Ai(A->cols());
    for (int i{0}; i < v.size(); ++i) {
        const Expression &e_i{v(i)};
        DecomposeAffineExpression(e_i, map_var_to_index, &Ai, b->data() + i);
        A->row(i) = Ai;
    }
}

int DecomposeAffineExpression(const Expression &e, const std::unordered_map<Symbol::Id, int> &map_var_to_index,
                              EigenPtr<Eigen::RowVectorXd> coeffs, double *constant_term) {
    // assert(coeffs->cols() == static_cast<int>(map_var_to_index.size()));
    coeffs->setZero();
    *constant_term = 0;
    int num_variable = 0;

    if (!e.is_polynomial()) {
        std::ostringstream oss;
        oss << "Expression " << e << " is not a polynomial.\n";
        throw std::runtime_error(oss.str());
    }

    // Get the terms and coefficients as a dictionary
    py::object terms_dict = e.as_coefficients_dict();

    for (auto term : terms_dict) {
        py::tuple term_tuple = term.cast<py::tuple>();
        Expression monomial(term_tuple[0]);            // term[0] is the monomial
        double p_coeff = term_tuple[1].cast<double>(); // term[1] is the coefficient

        // Determine the degree of the monomial
        int degree = monomial.expression.attr("as_poly")().attr("total_degree")().cast<int>();
        if (degree > 1) {
            throw std::runtime_error("Expression is non-linear.");
        }

        // Handle linear coefficient (degree == 1)
        if (degree == 1) {
            // py::object free_symbols = monomial.expression.attr("free_symbols");
            const std::vector<Symbol> free_symbols = monomial.free_symbols();
            if (free_symbols.size() != 1) {
                throw std::runtime_error("Expected a single variable in linear term.");
            }

            // Get the variable ID
            const Symbol::Id var_id = free_symbols.begin()->get_id();
            (*coeffs)(map_var_to_index.at(var_id)) = p_coeff;
            if (p_coeff != 0) {
                ++num_variable;
            }
        }
        // Handle constant term (degree == 0)
        else if (degree == 0) {
            *constant_term = p_coeff;
        }
    }

    return num_variable;
}

} // namespace vernon
