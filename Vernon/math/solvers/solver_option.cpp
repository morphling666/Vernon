//
// Created by teh on 11/17/2024.
//
#include "solver_options.h"

#include <map>
#include <sstream>
#include <string>
#include <utility>

namespace vernon {

// A shorthand for our member field type, for options typed as T's, as in
// MapMap[SolverId][string] => T.
template <typename T> using MapMap = std::unordered_map<SolverId, std::unordered_map<std::string, T>>;

/** Sets a solver option (supports double, int, or string). */
void SolverOptions::SetOption(const SolverId &solver_id, const std::string &solver_option, OptionValue option_value) {
    solver_options_[solver_id][solver_option] = std::move(option_value);
}

/** Retrieves all options for a given solver. */
const std::unordered_map<std::string, SolverOptions::OptionValue> &
SolverOptions::GetOptions(const SolverId &solver_id) const {
    static const std::unordered_map<std::string, SolverOptions::OptionValue> empty_map;
    auto it = solver_options_.find(solver_id);
    return (it != solver_options_.end()) ? it->second : empty_map;
}

std::unordered_set<SolverId> SolverOptions::GetSolverIds() const {
    std::unordered_set<SolverId> result;
    for (const auto &pair : solver_options_) {
        result.insert(pair.first);
    }
    return result;
}

bool SolverOptions::operator==(const SolverOptions &other) const { return solver_options_ == other.solver_options_; }

bool SolverOptions::operator!=(const SolverOptions &other) const { return !(*this == other); }

template <typename T> void MergeHelper(const MapMap<T> &other, MapMap<T> *self) {
    for (const auto &other_id_keyvals : other) {
        const SolverId &id = other_id_keyvals.first;
        std::unordered_map<std::string, T> &self_keyvals = (*self)[id];
        for (const auto &other_keyval : other_id_keyvals.second) {
            // This is a no-op when the key already exists.
            self_keyvals.insert(other_keyval);
        }
    }
}

void SolverOptions::Merge(const SolverOptions &other) { MergeHelper(other.solver_options_, &solver_options_); }

namespace {
// Check if all the keys in key_value pair key_vals is a subset of
// allowable_keys, and throw an invalid argument if not.
template <typename T>
void CheckOptionKeysForSolverHelper(const std::unordered_map<std::string, T> &key_vals,
                                    const std::unordered_set<std::string> &allowable_keys,
                                    const std::string &solver_name) {
    for (const auto &key_val : key_vals) {
        if (allowable_keys.find(key_val.first) == allowable_keys.end()) {
            throw std::invalid_argument(key_val.first + " is not allowed in the SolverOptions for " + solver_name +
                                        ".");
        }
    }
}
} // namespace

void SolverOptions::CheckOptionKeysForSolver(const SolverId &solver_id,
                                             const std::unordered_set<std::string> &keys) const {
    CheckOptionKeysForSolverHelper(GetOptions(solver_id), keys, solver_id.name());
}

// std::string to_string(const SolverOptions &x) {
//    std::ostringstream result;
//    result << x;
//    return result.str();
//}

//** Converts a variant value (double, int, string) to a string correctly */
// std::string ToString(const SolverOptions::OptionValue &value) {
//    return std::visit([](const auto &v) -> std::string {
//        using T = std::decay_t<decltype(v)>;
//        if constexpr (std::is_same_v<T, std::string>) {
//            return v;  // If it's already a string, return it directly
//        } else {
//            return std::to_string(v);  // Convert int/double to string
//        }
//    }, value);
//}

// void Summarize(const SolverId &id, const std::unordered_map<std::string, SolverOptions::OptionValue> &keyvals,
//               std::map<std::string, std::string> *pairs) {
//    for (const auto &keyval : keyvals) {
//        std::ostringstream key_stream;
//        key_stream << id.name() << ":" << keyval.first;
//        (*pairs)[key_stream.str()] = ToString(keyval.second);
//    }
//}
//
// std::ostream &operator<<(std::ostream &os, const SolverOptions &x) {
//    os << "{SolverOptions";
//    const auto &ids = x.GetSolverIds();
//    if (ids.empty()) {
//        os << " empty";
//    } else {
//        // Map keyed on "solver_name:option_key" so our output is deterministic.
//        std::map<std::string, std::string> pairs;
//        for (const auto &id : ids) {
//            Summarize(id, x.GetOptions(id), &pairs);
//        }
//        for (const auto &pair : pairs) {
//            os << ", " << pair.first << "=" << pair.second;
//        }
//    }
//    os << "}";
//    return os;
//}

} // namespace vernon
