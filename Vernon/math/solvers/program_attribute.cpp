//
// Created by teh on 11/7/2024.
//
#include "program_attribute.h"

#include <algorithm>
#include <deque>
#include <sstream>
#include <vector>

namespace vernon {

bool AreRequiredAttributesSupported(const ProgramAttributes &required, const ProgramAttributes &supported,
                                    std::string *unsupported_message) {
    // Quick short-circuit if we're guaranteed to fail.
    if ((required.size() > supported.size()) && (unsupported_message == nullptr)) {
        return false;
    }

    // Check required vs supported.  If a mismatch is found and we don't need to
    // produce a descriptive message, then we can bail immediately.  Otherwise,
    // tally any unsupported attributes to populate the message at the end.
    std::vector<ProgramAttribute> unsupported_enums;
    for (const auto &attribute : required) {
        if (supported.find(attribute) == supported.end()) {
            if (unsupported_message == nullptr) {
                return false;
            } else {
                unsupported_enums.push_back(attribute);
            }
        }
    }

    // If nothing was missing, then we're all done.
    if (unsupported_enums.empty()) {
        if (unsupported_message != nullptr) {
            unsupported_message->clear();
        }
        return true;
    }

    // We need to produce an error message, i.e.,
    // "a FooCost was declared but is not supported" or
    // "a FooCost and BarCost were declared but are not supported" or
    // "a FooCost, BarCost, and QuuxCost were declared but are not supported".
    std::sort(unsupported_enums.begin(), unsupported_enums.end());
    const int size = unsupported_enums.size();
    std::string noun_phrase;
    for (int i = 0; i < size; ++i) {
        if (i >= 1) {
            if (size == 2) {
                noun_phrase += " and ";
            } else if (i == (size - 1)) {
                noun_phrase += ", and ";
            } else {
                noun_phrase += ", ";
            }
        }
        noun_phrase += to_string(unsupported_enums[i]);
    }
    std::ostringstream oss;
    oss << "a " << noun_phrase << " " << ((size == 1) ? "was" : "were") << " declared but "
        << ((size == 1) ? "is" : "are") << " not supported";
    *unsupported_message = oss.str();

    return false;
}

std::string to_string(const ProgramAttribute &attr) {
    switch (attr) {
    case ProgramAttribute::GenericCost:
        return "GenericCost";
    case ProgramAttribute::GenericConstraint:
        return "GenericConstraint";
    case ProgramAttribute::QuadraticCost:
        return "QuadraticCost";
    case ProgramAttribute::QuadraticConstraint:
        return "QuadraticConstraint";
    case ProgramAttribute::LinearCost:
        return "LinearCost";
    case ProgramAttribute::LinearConstraint:
        return "LinearConstraint";
    case ProgramAttribute::LinearEqualityConstraint:
        return "LinearEqualityConstraint";
    case ProgramAttribute::LinearComplementarityConstraint:
        return "LinearComplementarityConstraint";
    case ProgramAttribute::LorentzConeConstraint:
        return "LorentzConeConstraint";
    case ProgramAttribute::RotatedLorentzConeConstraint:
        return "RotatedLorentzConeConstraint";
    case ProgramAttribute::PositiveSemidefiniteConstraint:
        return "PositiveSemidefiniteConstraint";
    case ProgramAttribute::ExponentialConeConstraint:
        return "ExponentialConeConstraint";
    case ProgramAttribute::L2NormCost:
        return "L2NormCost";
    case ProgramAttribute::BinaryVariable:
        return "BinaryVariable";
    case ProgramAttribute::Callback:
        return "Callback";
    }
}

std::ostream &operator<<(std::ostream &os, const ProgramAttribute &attr) {
    os << to_string(attr);
    return os;
}

std::string to_string(const ProgramAttributes &attrs) {
    std::ostringstream result;
    result << attrs;
    return result.str();
}

std::ostream &operator<<(std::ostream &os, const ProgramAttributes &attrs) {
    std::deque<ProgramAttribute> sorted(attrs.begin(), attrs.end());
    std::sort(sorted.begin(), sorted.end());
    os << "{ProgramAttributes: ";
    if (sorted.empty()) {
        os << "empty";
    } else {
        os << sorted.front();
        sorted.pop_front();
        for (const auto &attr : sorted) {
            os << ", " << attr;
        }
    }
    os << "}";
    return os;
}

std::string to_string(const ProgramType &program_type) {
    switch (program_type) {
    case ProgramType::LP:
        return "linear programming";
    case ProgramType::QP:
        return "quadratic programming";
    case ProgramType::SOCP:
        return "second order cone programming";
    case ProgramType::SDP:
        return "semidefinite programming";
    case ProgramType::GP:
        return "geometric programming";
    case ProgramType::CGP:
        return "conic geometric programming";
    case ProgramType::MILP:
        return "mixed-integer linear programming";
    case ProgramType::MIQP:
        return "mixed-integer quadratic programming";
    case ProgramType::MISOCP:
        return "mixed-integer second order cone programming";
    case ProgramType::MISDP:
        return "mixed-integer semidefinite programming";
    case ProgramType::QuadraticCostConicConstraint:
        return "conic-constrained quadratic programming";
    case ProgramType::NLP:
        return "nonlinear programming";
    case ProgramType::LCP:
        return "linear complementarity programming";
    case ProgramType::Unknown:
        return "uncategorized mathematical programming type";
    }
}

std::ostream &operator<<(std::ostream &os, const ProgramType &program_type) {
    os << to_string(program_type);
    return os;
}
} // namespace vernon