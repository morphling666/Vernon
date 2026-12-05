#ifndef VERNON_RENDER_SAMPLER_CACHE_H
#define VERNON_RENDER_SAMPLER_CACHE_H

#include "render/texture/texture_storage.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// Shares one HAL sampler per distinct descriptor. An acquired sampler stays alive while any holder keeps it, even
/// after `clear()`; the HAL device must outlive every holder.
class SamplerCache {
public:
    explicit SamplerCache(VernonHalDevice *device) : device_(device) {}
    SamplerCache(const SamplerCache &) = delete;
    SamplerCache &operator=(const SamplerCache &) = delete;

    /// A 2D sampler is its `samplerDescriptor3D`, so it shares the HAL sampler of the 3D one that wraps in w.
    Result<std::shared_ptr<DeviceSamplerHandle>, std::string> acquire(const SamplerDescriptor3D &sampler);
    Result<std::shared_ptr<DeviceSamplerHandle>, std::string> acquire(const SamplerDescriptor2D &sampler) {
        return acquire(samplerDescriptor3D(sampler));
    }
    void clear() { entries_.clear(); }
    usize size() const { return entries_.size(); }

private:
    struct Entry {
        SamplerDescriptor3D descriptor;
        std::shared_ptr<DeviceSamplerHandle> sampler;
    };

    VernonHalDevice *device_;
    std::vector<Entry> entries_;
};

} // namespace vernon::render

#endif
