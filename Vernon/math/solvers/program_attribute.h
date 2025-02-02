//
// Created by teh on 11/7/2024.
//

#ifndef VERNON_PROGRAM_ATTRIBUTE_H
#define VERNON_PROGRAM_ATTRIBUTE_H

#pragma once

#include <ostream>
#include <string>
#include <unordered_set>

enum class ProgramAttribute {
    kGenericCost, ///< A generic cost, doesn't belong to any specific cost type
    /// below.
    kGenericConstraint, ///< A generic constraint, doesn't belong to any specific
    /// constraint type below.

    kQuadraticCost,       ///< A quadratic function as the cost.
    kQuadraticConstraint, ///< A constraint on a quadratic function.

    kLinearCost,               ///< A linear function as the cost.
    kLinearConstraint,         ///< A constraint on a linear function.
    kLinearEqualityConstraint, ///< An equality constraint on a linear function.

    kLinearComplementarityConstraint, ///< A linear complementarity constraint in
    /// the form 0 ≤ z ⊥ Mz+q ≥ 0.

    kLorentzConeConstraint,        ///< A Lorentz cone constraint.
    kRotatedLorentzConeConstraint, ///< A rotated Lorentz cone constraint.

    kPositiveSemidefiniteConstraint, ///< A positive semidefinite constraint.

    kExponentialConeConstraint, ///< An exponential cone constraint.

    kL2NormCost, ///< An L2 norm |Ax+b|

    kBinaryVariable, ///< Variable taking binary value {0, 1}.

    kCallback, ///< Supports callback during solving the problem.
};

///// The FNV1a hash algorithm, used for @ref hash_append.
///// https://en.wikipedia.org/wiki/Fowler%E2%80%93Noll%E2%80%93Vo_hash_function
// class FNV1aHasher {
// public:
//    using result_type = size_t;
//
//    /// Feeds a block of memory into this hash.
//    void operator()(const void* data, size_t length) noexcept {
//        const uint8_t* const begin = static_cast<const uint8_t*>(data);
//        const uint8_t* const end = begin + length;
//        for (const uint8_t* iter = begin; iter < end; ++iter) {
//            hash_ = (hash_ ^ *iter) * kFnvPrime;
//        }
//    }
//
//    /// Feeds a single byte into this hash.
//    constexpr void add_byte(uint8_t byte) noexcept {
//        hash_ = (hash_ ^ byte) * kFnvPrime;
//    }
//
//    /// Returns the hash.
//    explicit constexpr operator size_t() noexcept { return hash_; }
//
// private:
//    static_assert(sizeof(result_type) == (64 / 8), "We require a 64-bit size_t");
//    result_type hash_{0xcbf29ce484222325u};
//    static constexpr size_t kFnvPrime = 1099511628211u;
//};
//
///// The default HashAlgorithm concept implementation across Drake.  This is
///// guaranteed to have a result_type of size_t to be compatible with std::hash.
// using DefaultHasher = FNV1aHasher;
//
///// The default hashing functor, akin to std::hash.
// using DefaultHash = drake::uhash<DefaultHasher>;
// using ProgramAttributes = std::unordered_set<ProgramAttribute, DefaultHash>;

using ProgramAttributes = std::unordered_set<ProgramAttribute>;

/** Returns true iff @p required is a subset of @p supported.

@param[out] unsupported_message (Optional) When provided, if this function
returns false, the message will be set to a phrase describing the unsupported
attributes; or if this function returns true, the message will be set to the
empty string.
*/
bool AreRequiredAttributesSupported(const ProgramAttributes &required, const ProgramAttributes &supported,
                                    std::string *unsupported_message = nullptr);

std::string to_string(const ProgramAttribute &);
std::ostream &operator<<(std::ostream &, const ProgramAttribute &);
std::string to_string(const ProgramAttributes &);
std::ostream &operator<<(std::ostream &, const ProgramAttributes &);

/**
 * A coarse categorization of the optimization problem based on the type of
 * constraints/costs/variables.
 * Notice that Drake chooses the solver based on a finer category; for example
 * we have a specific solver for equality-constrained convex QP.
 */
enum class ProgramType {
    kLP, ///< Linear Programming, with a linear cost and linear constraints.
    kQP, ///< Quadratic Programming, with a convex quadratic cost and linear
    ///< constraints.
    kSOCP, ///< Second-order Cone Programming, with a linear cost and
    ///< second-order cone constraints.
    kSDP, ///< Semidefinite Programming, with a linear cost and positive
    ///< semidefinite matrix constraints.
    kGP, ///< Geometric Programming, with a linear cost and exponential cone
    ///< constraints.
    kCGP, ///< Conic Geometric Programming, this is a superset that unifies
    ///< GP and SDP. Refer to
    ///< http://people.lids.mit.edu/pari/cgp_preprint.pdf for more
    ///< details.
    kMILP, ///< Mixed-integer Linear Programming. LP with some variables
    ///< taking binary values.
    kMIQP, ///< Mixed-integer Quadratic Programming. QP with some variables
    ///< taking binary values.
    kMISOCP, ///< Mixed-integer Second-order Cone Programming. SOCP with some
    ///< variables taking binary values.
    kMISDP, ///< Mixed-integer Semidefinite Programming. SDP with some
    ///< variables taking binary values.
    kQuadraticCostConicConstraint, ///< convex quadratic cost with nonlinear
    ///< conic constraints.
    kNLP, ///< nonlinear programming. Programs with generic costs or
    ///< constraints.
    kLCP, ///< Linear Complementarity Programs. Programs with linear
    ///< complementary constraints and no cost.
    kUnknown, ///< Does not fall into any of the types above.
};

std::string to_string(const ProgramType &);
std::ostream &operator<<(std::ostream &, const ProgramType &);

#endif // VERNON_PROGRAM_ATTRIBUTE_H
