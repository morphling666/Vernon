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
    template <typename T> T &getResource(const std::string &name) { return std::any_cast<T &>(resources[name]); }

protected:
    std::unordered_map<std::string, std::any> resources;
};

/// \brief used for texture, renderbuffer, framebuffer and shader, it helps implement copy-on-write
template <typename T> class DeviceResource {
public:
    static DeviceResource &instance() {
        static DeviceResource resource;
        return resource;
    }
    void increaseRef(uint32_t resource_id) {
        if (!resource_refcount.count(resource_id))
            resource_refcount[resource_id] = 0;
        ++resource_refcount[resource_id];
    }
    void decreaseRef(uint32_t resource_id) {
        if (resource_refcount.count(resource_id)) {
            resource_refcount[resource_id] -= 1;
            if (!resource_refcount[resource_id]) {
                T::releaseResource(resource_id);
                resource_refcount.erase(resource_id);
            }
        }
    }
    void releaseAllResource() {
        for (auto it = resource_refcount.begin(); it != resource_refcount.end(); ++it) {
            T::releaseResource(it->first);
        }
    }
    ~DeviceResource() { releaseAllResource(); }

protected:
    std::unordered_map<uint32_t, int> resource_refcount;
};

} // namespace Utils
} // namespace Vernon

#endif
