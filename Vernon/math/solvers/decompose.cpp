//
// Created by teh on 11/9/2024.
//
#include "decompose.h"
#include "math/eigen_type.h"
#include "utils/format.hpp"
#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>
using std::ostringstream;
using std::runtime_error;
using std::string;

namespace vernon {

std::pair<VectorX<Symbol>, std::unordered_map<Symbol::Id, int>> extractVariablesFromExpression(const Expression &e) {
    int var_count = 0;
    std::vector<Symbol> var_set = e.freeSymbols();
    VectorX<Symbol> vars(var_set.size());
    std::unordered_map<Symbol::Id, int> map_var_to_index{};
    map_var_to_index.reserve(var_set.size());
    for (const Symbol &var : var_set) {
        map_var_to_index.emplace(var.getId(), var_count);
        vars(var_count++) = var;
    }
    return make_pair(vars, map_var_to_index);
}

std::pair<VectorX<Symbol>, std::unordered_map<Symbol::Id, int>>
extractVariablesFromExpression(const Eigen::Ref<const VectorX<Expression>> &expressions) {
    std::vector<Symbol> var_vec;
    std::unordered_map<Symbol::Id, int> map_var_to_index{};
    for (int i = 0; i < expressions.rows(); ++i) {
        for (const auto &var : expressions(i).freeSymbols()) {
            if (map_var_to_index.find(var.getId()) == map_var_to_index.end()) {
                map_var_to_index.emplace(var.getId(), var_vec.size());
                var_vec.push_back(var);
            }
        }
    }
    Eigen::VectorX<Symbol> vars = Eigen::Map<Eigen::VectorX<Symbol>>(var_vec.data(), var_vec.size());
    return make_pair(std::move(vars), std::move(map_var_to_index));
}

void decomposeAffineExpressions(const Eigen::Ref<const VectorX<Expression>> &v, Eigen::MatrixXd *A, Eigen::VectorXd *b,
                                VectorX<Symbol> *vars) {
    // 0. Setup map_var_to_index and var_vec.
    std::unordered_map<Symbol::Id, int> map_var_to_index;
    std::tie(*vars, map_var_to_index) = extractVariablesFromExpression(v);

    // 1. Construct decompose v as
    // v = A * vars + b
    *A = Eigen::MatrixXd::Zero(v.rows(), vars->rows());
    *b = Eigen::VectorXd::Zero(v.rows());
    Eigen::RowVectorXd Ai(A->cols());
    for (int i{0}; i < v.size(); ++i) {
        const Expression &e_i{v(i)};
        decomposeAffineExpression(e_i, map_var_to_index, &Ai, b->data() + i);
        A->row(i) = Ai;
    }
}

int decomposeAffineExpression(const Expression &e, const std::unordered_map<Symbol::Id, int> &map_var_to_index,
                              EigenPtr<Eigen::RowVectorXd> coeffs, double *constant_term) {
    // assert(coeffs->cols() == static_cast<int>(map_var_to_index.size()));
    coeffs->setZero();
    *constant_term = 0;
    int num_variable = 0;
    // make sure polynomial expression
    VERNON_EXPECT(e.isPolynomial(), "Expression {} is not a polynomial.", e);
    // Get the terms and coefficients as a dictionary
    for (const auto &term : e.getCoefficientsDict()) {
        const Expression &monomial = term.first; // term[0] is the monomial
        double p_coeff = term.second;            // term[1] is the coefficient
        // Determine the degree of the monomial
        int degree = monomial.totalDegree();
        // degree of linear expression should <= 1
        VERNON_EXPECT(degree <= 1, "Expression is non-linear.");

        // Handle linear coefficient (degree == 1)
        if (degree == 1) {
            std::vector<Symbol> free_symbols = monomial.freeSymbols();
            // linear term should only have single variable
            VERNON_EXPECT(free_symbols.size() == 1, "Expected a single variable in linear term.");

            // Get the variable ID
            Symbol::Id var_id = free_symbols.begin()->getId();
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
