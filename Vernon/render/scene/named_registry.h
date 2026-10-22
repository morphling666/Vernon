#ifndef VERNON_RENDER_NAMED_REGISTRY_H
#define VERNON_RENDER_NAMED_REGISTRY_H

#include "utils/result.hpp"

#include <initializer_list>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace vernon::render {

/// Entries keyed by their `name()`, each name taken once. Entries are never removed, so the addresses handed out stay
/// valid for the registry's lifetime; a function-local static registry is the process's.
template <typename Entry> class NamedRegistry {
public:
    using Make = std::unique_ptr<const Entry> (*)();

    /// `noun` names an entry in errors; `builtins` are added first, so they are present before any lookup.
    NamedRegistry(std::string noun, std::initializer_list<Make> builtins) : noun_(std::move(noun)) {
        for (const Make make : builtins) {
            add(make()).expect("built-in entries have distinct names");
        }
    }

    Result<const Entry *, std::string> add(std::unique_ptr<const Entry> entry) {
        if (entry == nullptr) {
            return Err("a registered " + noun_ + " must not be null");
        }
        const std::lock_guard<std::mutex> lock(mutex_);
        const std::string &name = entry->name();
        if (entries_.count(name) != 0) {
            return Err(noun_ + " " + name + " is already registered");
        }
        const Entry *id = entry.get();
        entries_.emplace(name, std::move(entry));
        return Ok(id);
    }

    Result<const Entry *, std::string> find(std::string_view name) const {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto found = entries_.find(name);
        if (found == entries_.end()) {
            return Err(noun_ + " " + std::string(name) + " is not registered");
        }
        return Ok<const Entry *>(found->second.get());
    }

    std::vector<const Entry *> all() const {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<const Entry *> result;
        for (const auto &[name, entry] : entries_) {
            result.push_back(entry.get());
        }
        return result;
    }

private:
    std::string noun_;
    mutable std::mutex mutex_;
    std::map<std::string, std::unique_ptr<const Entry>, std::less<>> entries_;
};

} // namespace vernon::render

#endif
