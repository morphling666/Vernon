#include "sampler_cache.h"

#include "backends/hal_error.h"

#include <algorithm>

namespace vernon::render {

Result<std::shared_ptr<DeviceSamplerHandle>, std::string> SamplerCache::acquire(const SamplerDescriptor3D &sampler) {
    const auto cached =
        std::find_if(entries_.begin(), entries_.end(), [&](const Entry &entry) { return entry.descriptor == sampler; });
    if (cached != entries_.end()) {
        return Ok(cached->sampler);
    }
    if (!validSamplerDescriptor(sampler)) {
        return Err("Invalid sampler descriptor");
    }
    const VernonHalSamplerDescriptor descriptor = halSamplerDescriptor(sampler);
    DeviceSamplerHandle handle = nullptr;
    if (vernonHalCreateSampler(device_, &descriptor, &handle) != VERNON_HAL_OK) {
        return Err(backend::halLastError("VernonHal failed to create a sampler"));
    }
    std::shared_ptr<DeviceSamplerHandle> owned(new DeviceSamplerHandle(handle), [](DeviceSamplerHandle *released) {
        vernonHalDestroySampler(*released);
        delete released;
    });
    entries_.push_back({sampler, owned});
    return Ok(std::move(owned));
}

} // namespace vernon::render
