#ifndef VERNON_RENDER_SAMPLER_CACHE_H
#define VERNON_RENDER_SAMPLER_CACHE_H

#include "render/texture/texture_storage.h"

#include <memory>
#include <string>
#include <vector>

namespace vernon::render {

/// Shares one RHI sampler per distinct descriptor. An acquired sampler stays alive while any holder keeps it, even
/// after `clear()`; the RHI device must outlive every holder.
class SamplerCache {
public:
    explicit SamplerCache(VernonRhiDevice device) : device_(device) {}
    SamplerCache(const SamplerCache &) = delete;
    SamplerCache &operator=(const SamplerCache &) = delete;

    Result<std::shared_ptr<DeviceSamplerHandle>, std::string> acquire(const SamplerDescriptor2D &sampler);
    void clear() { entries_.clear(); }
    usize size() const { return entries_.size(); }

private:
    struct Entry {
        SamplerDescriptor2D descriptor;
        std::shared_ptr<DeviceSamplerHandle> sampler;
    };

    VernonRhiDevice device_;
    std::vector<Entry> entries_;
};

} // namespace vernon::render

#endif
