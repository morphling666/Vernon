#ifndef VERNON_SCRIPT_RUNTIME_H
#define VERNON_SCRIPT_RUNTIME_H

#include "utils/option.hpp"
#include <sol/sol.hpp>
#include <utility>

namespace vernon {

class ScriptRuntime {
public:
    ScriptRuntime() { lua_.open_libraries(sol::lib::base); }
    void loadScript(const std::string &filename) { lua_.script_file(filename); }
    template <typename F> void setFuntion(const std::string &key, F &&func) {
        lua_.set_function(key, std::forward<F>(func));
    }
    template <typename Ret, typename... Args> Option<Ret> run(const char *entrypoint, Args &&...args) {
        sol::function entry = lua_[entrypoint];
        if (entry.valid()) {
            return entry(std::forward<Args>(args)...);
        }
        return std::nullopt;
    }
    template <typename... Args> bool run(const char *entrypoint, Args &&...args) {
        sol::function entry = lua_[entrypoint];
        if (entry.valid()) {
            entry(std::forward<Args>(args)...);
            return true;
        }
        return false;
    }

private:
    sol::state lua_;
};

} // namespace vernon

#endif