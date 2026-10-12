#include "sampler_cache.h"

#include <algorithm>

namespace vernon::render {

Result<std::shared_ptr<DeviceSamplerHandle>, std::string> SamplerCache::acquire(const SamplerDescriptor2D &sampler) {
    const auto cached =
        std::find_if(entries_.begin(), entries_.end(), [&](const Entry &entry) { return entry.descriptor == sampler; });
    if (cached != entries_.end()) {
        return Ok(cached->sampler);
    }
    if (!validSamplerDescriptor(sampler)) {
        return Err("Invalid sampler descriptor");
    }
    const VernonRhiSamplerDescriptor descriptor = rhiSamplerDescriptor(sampler);
    DeviceSamplerHandle handle{};
    if (vernonRhiDeviceCreateSampler(device_, &descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        const VernonStringView error = vernonRhiDeviceGetLastError(device_);
        return Err(error.data != nullptr && error.size != 0 ? std::string(error.data, error.size)
                                                            : "VernonRHI failed to create a sampler");
    }
    const VernonRhiDevice device = device_;
    std::shared_ptr<DeviceSamplerHandle> owned(new DeviceSamplerHandle(handle),
                                               [device](DeviceSamplerHandle *released) {
                                                   vernonRhiDeviceDestroySampler(device, *released);
                                                   delete released;
                                               });
    entries_.push_back({sampler, owned});
    return Ok(std::move(owned));
}

} // namespace vernon::render
