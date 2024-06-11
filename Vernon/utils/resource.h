#ifndef DYNAMIC_RESOURCE_H
#define DYNAMIC_RESOURCE_H

#include <any>
#include <unordered_map>

namespace Vernon {
namespace Utils {

class DynmaicResource {
public:
    template <typename T> void addResource(const std::string &name, T &&resource) {
        resources[name] = std::forward<T>(resource);
    }
    template <typename T> T &getResource(const std::string &name) { return std::any_cast<T>(resources[name]); }

protected:
    std::unordered_map<std::string, std::any> resources;
};

} // namespace Utils
} // namespace Vernon

#endif
