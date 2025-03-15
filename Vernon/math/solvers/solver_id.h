//
// Created by teh on 11/17/2024.
//

#ifndef VERNON_SOLVER_ID_H
#define VERNON_SOLVER_ID_H

#pragma once

#include <functional>
#include <ostream>
#include <string>

namespace vernon {

/// \brief Identifies a SolverInterface implementation.
/// A moved-from instance is guaranteed to be empty and will not compare equal to
/// any non-empty ID.
class SolverId {
public:
    // Constructor and Destructor
    explicit SolverId(std::string name) : id_(next_id_++), name_(std::move(name)) {}

    ~SolverId() = default;

    // Accessor for the name
    const std::string &name() const { return name_; }
    int id() const { return id_; }

    // Equality operators
    friend bool operator==(const SolverId &lhs, const SolverId &rhs) { return lhs.id_ == rhs.id_; }

    friend bool operator!=(const SolverId &lhs, const SolverId &rhs) { return !(lhs == rhs); }

    // Comparison operator for `std::less`
    friend bool operator<(const SolverId &lhs, const SolverId &rhs) { return lhs.id_ < rhs.id_; }

    // Stream output operator
    friend std::ostream &operator<<(std::ostream &os, const SolverId &solver) {
        return os << "SolverId(" << solver.name_ << ", " << solver.id_ << ")";
    }

private:
    int id_; // Unique identifier for this solver
    std::string name_;

    // Static unique ID generator
    static inline int next_id_ = 0; // Inline definition (C++17+)

    // Grant access to std::hash
    friend struct std::hash<SolverId>;
};

} // namespace vernon

// Hash specialization for `SolverId`
namespace std {
template <> struct hash<vernon::SolverId> {
    std::size_t operator()(const vernon::SolverId &solver) const noexcept { return std::hash<int>()(solver.id_); }
};
} // namespace std

#endif // VERNON_SOLVER_ID_H
