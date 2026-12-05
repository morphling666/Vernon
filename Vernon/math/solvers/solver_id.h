#ifndef VERNON_SOLVER_ID_H
#define VERNON_SOLVER_ID_H

#pragma once

#include <functional>
#include <ostream>
#include <string>
#include <utility>

namespace vernon {

/// Identifies a solver. Every construction draws a fresh id, so two ids with the same name are still distinct;
/// solvers keep a single static instance.
class SolverId {
public:
    explicit SolverId(std::string name) : id_(next_id_++), name_(std::move(name)) {}

    const std::string &name() const { return name_; }
    int id() const { return id_; }

    friend bool operator==(const SolverId &lhs, const SolverId &rhs) { return lhs.id_ == rhs.id_; }
    friend bool operator!=(const SolverId &lhs, const SolverId &rhs) { return !(lhs == rhs); }
    friend bool operator<(const SolverId &lhs, const SolverId &rhs) { return lhs.id_ < rhs.id_; }

    friend std::ostream &operator<<(std::ostream &os, const SolverId &solver) {
        return os << "SolverId(" << solver.name_ << ", " << solver.id_ << ")";
    }

private:
    int id_;
    std::string name_;
    static inline int next_id_ = 0;
};

} // namespace vernon

template <> struct std::hash<vernon::SolverId> {
    std::size_t operator()(const vernon::SolverId &solver) const noexcept { return std::hash<int>()(solver.id()); }
};

#endif // VERNON_SOLVER_ID_H
