#include "render/scene/render_scene.h"

#include "render/scene/geometry_kind.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace vernon::render {
namespace {

constexpr usize min_section_compaction = 64;

bool finite(const ProxyTransform &transform) {
    return transform.translation.allFinite() && transform.rotation.coeffs().allFinite() && transform.scale.allFinite();
}

Result<Unit, std::string> validateTransform(const ProxyTransform &transform) {
    if (!finite(transform)) {
        return Err("Render proxy transform must be finite");
    }
    if (std::abs(transform.rotation.squaredNorm() - 1.0F) > 1e-3F) {
        return Err("Render proxy rotation must be a unit quaternion");
    }
    // Normals are mapped by rotation * scale^-1.
    if ((transform.scale.array() == 0.0F).any()) {
        return Err("Render proxy scale must be non-zero");
    }
    return Ok(unit);
}

Result<Unit, std::string> validateBounds(const geometry::AxisAlignedBound3f &bounds) {
    if (!bounds.valid() || !bounds.minVertex().allFinite() || !bounds.maxVertex().allFinite()) {
        return Err("Render proxy local bounds must be finite and non-empty");
    }
    return Ok(unit);
}

Result<Unit, std::string> validateKindData(const std::shared_ptr<const GeometryKindData> &kind_data) {
    if (kind_data == nullptr) {
        return Ok(unit);
    }
    return kind_data->validate();
}

Result<Unit, std::string> validateInstances(const std::vector<ProxyTransform> &instances) {
    for (const ProxyTransform &instance : instances) {
        auto valid = validateTransform(instance);
        if (!valid) {
            return Err("Render proxy instance: " + valid.unwrap_err());
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> validateFlags(ProxyFlags flags) {
    if ((flags & all_proxy_flags) != flags) {
        return Err("Render proxy flags contain unknown bits");
    }
    return Ok(unit);
}

Result<Unit, std::string> validateGeometry(GeometryHandle geometry,
                                           const std::vector<MaterialInstanceHandle> &section_materials) {
    if (!geometry.valid()) {
        return Err("Render proxy requires a geometry handle");
    }
    if (section_materials.empty()) {
        return Err("Render proxy requires at least one section");
    }
    if (std::any_of(section_materials.begin(), section_materials.end(),
                    [](MaterialInstanceHandle material) { return !material.valid(); })) {
        return Err("Every render proxy section requires a material instance");
    }
    return Ok(unit);
}

} // namespace

InstancePlacement placeInstance(const ProxyTransform &proxy, const ProxyTransform &relative) {
    const Eigen::Matrix3f proxy_linear = proxy.rotation.toRotationMatrix() * proxy.scale.asDiagonal();
    InstancePlacement placement;
    placement.translation = proxy.translation + (proxy_linear.cast<f64>() * relative.translation);
    placement.linear = proxy_linear * relative.rotation.toRotationMatrix() * relative.scale.asDiagonal();
    return placement;
}

geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const InstancePlacement &placement) {
    const Eigen::Vector3d center = placement.translation + (placement.linear * local_bounds.center()).cast<f64>();
    const Eigen::Vector3d half = (placement.linear.cwiseAbs() * local_bounds.halfExtent()).cast<f64>();
    return geometry::AxisAlignedBound3d::fromCenter(center, half);
}

geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const ProxyTransform &transform) {
    return computeWorldBounds(local_bounds, placeInstance(transform, ProxyTransform{}));
}

geometry::AxisAlignedBound3d computeWorldBounds(const geometry::AxisAlignedBound3f &local_bounds,
                                                const ProxyTransform &transform,
                                                const std::vector<ProxyTransform> &instances) {
    if (instances.empty()) {
        return computeWorldBounds(local_bounds, transform);
    }
    geometry::AxisAlignedBound3d bounds;
    for (const ProxyTransform &instance : instances) {
        bounds.Union(computeWorldBounds(local_bounds, placeInstance(transform, instance)));
    }
    return bounds;
}

Result<RenderProxyHandle, std::string> RenderScene::add(const RenderProxyDesc &desc) {
    for (auto valid : {validateGeometry(desc.geometry, desc.section_materials), validateKindData(desc.kind_data),
                       validateBounds(desc.local_bounds), validateTransform(desc.transform),
                       validateInstances(desc.instances), validateFlags(desc.flags)}) {
        if (!valid) {
            return Err(std::move(valid).unwrap_err());
        }
    }
    if (free_head_ == npos && slots_.size() >= npos) {
        return Err("Render scene slot table is full");
    }
    if (desc.instances.size() > max_pick_ids || !pickRoom(std::max<u32>(1, desc.instances.size()), 0)) {
        return Err("Render scene pick id space is full");
    }
    auto sections = appendSections(desc.section_materials);
    if (!sections) {
        return Err(std::move(sections).unwrap_err());
    }
    u32 slot = free_head_;
    if (slot != npos) {
        free_head_ = slots_[slot].next_free;
        slots_[slot].next_free = npos;
    } else {
        slot = static_cast<u32>(slots_.size());
        slots_.emplace_back();
    }
    RenderProxy proxy;
    proxy.handle = {slot, slots_[slot].generation};
    proxy.geometry = desc.geometry;
    proxy.sections = sections.unwrap();
    proxy.kind_data = desc.kind_data;
    proxy.previous_kind_data = desc.kind_data;
    proxy.local_bounds = desc.local_bounds;
    proxy.transform = desc.transform;
    proxy.previous_transform = desc.transform;
    proxy.instances = desc.instances;
    proxy.world_bounds = computeWorldBounds(desc.local_bounds, desc.transform, desc.instances);
    proxy.flags = desc.flags;
    proxy.layer_mask = desc.layer_mask;
    resizePicks(proxy, proxy.instanceCount());
    slots_[slot].dense = static_cast<u32>(proxies_.size());
    proxies_.push_back(proxy);
    markDirty(slot, ProxyDirty::Added);
    return Ok(proxy.handle);
}

Result<Unit, std::string> RenderScene::remove(RenderProxyHandle handle) {
    if (!contains(handle)) {
        return Err("Render proxy handle is stale or invalid");
    }
    Slot &slot = slots_[handle.index];
    // A proxy added since the last delta was never published, so no mirror row holds it.
    if (!hasDirty(slot.dirty, ProxyDirty::Added)) {
        removed_slots_.push_back(handle.index);
    }
    clearDirty(handle.index);
    const u32 dense = slot.dense;
    releaseSections(proxies_[dense].sections);
    resizePicks(proxies_[dense], 0);
    if (dense + 1 != proxies_.size()) {
        proxies_[dense] = std::move(proxies_.back());
        slots_[proxies_[dense].handle.index].dense = dense;
    }
    proxies_.pop_back();
    slot.dense = npos;
    // A slot whose generation would wrap is retired, so no stale handle can ever match a later proxy.
    if (slot.generation != npos) {
        ++slot.generation;
        slot.next_free = free_head_;
        free_head_ = handle.index;
    }
    if (dead_sections_ >= min_section_compaction && dead_sections_ > section_materials_.size() - dead_sections_) {
        compactSections();
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setTransform(RenderProxyHandle handle, const ProxyTransform &transform) {
    auto valid = validateTransform(transform);
    if (!valid) {
        return valid;
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    RenderProxy &proxy = found.unwrap().get();
    const ProxyDirty dirty = slots_[handle.index].dirty;
    if (hasDirty(dirty, ProxyDirty::Added)) {
        proxy.previous_transform = transform;
    } else if (!hasDirty(dirty, ProxyDirty::Transform)) {
        proxy.previous_transform = proxy.transform;
    }
    proxy.transform = transform;
    proxy.world_bounds = computeWorldBounds(proxy.local_bounds, transform, proxy.instances);
    markDirty(handle.index, ProxyDirty::Transform);
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setFlags(RenderProxyHandle handle, ProxyFlags flags) {
    auto valid = validateFlags(flags);
    if (!valid) {
        return valid;
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    found.unwrap().get().flags = flags;
    markDirty(handle.index, ProxyDirty::Flags);
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setLayerMask(RenderProxyHandle handle, u32 layer_mask) {
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    found.unwrap().get().layer_mask = layer_mask;
    markDirty(handle.index, ProxyDirty::Flags);
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setGeometry(RenderProxyHandle handle, GeometryHandle geometry,
                                                   const geometry::AxisAlignedBound3f &local_bounds,
                                                   const std::vector<MaterialInstanceHandle> &section_materials) {
    for (auto valid : {validateGeometry(geometry, section_materials), validateBounds(local_bounds)}) {
        if (!valid) {
            return valid;
        }
    }
    if (!contains(handle)) {
        return Err("Render proxy handle is stale or invalid");
    }
    SectionSpan span = proxies_[slots_[handle.index].dense].sections;
    if (span.count == section_materials.size()) {
        std::copy(section_materials.begin(), section_materials.end(), section_materials_.begin() + span.first);
    } else {
        auto appended = appendSections(section_materials);
        if (!appended) {
            return Err(std::move(appended).unwrap_err());
        }
        releaseSections(span);
        span = appended.unwrap();
    }
    RenderProxy &proxy = proxies_[slots_[handle.index].dense];
    proxy.geometry = geometry;
    proxy.sections = span;
    proxy.local_bounds = local_bounds;
    proxy.world_bounds = computeWorldBounds(local_bounds, proxy.transform, proxy.instances);
    markDirty(handle.index, ProxyDirty::Geometry | ProxyDirty::Materials);
    if (dead_sections_ >= min_section_compaction && dead_sections_ > section_materials_.size() - dead_sections_) {
        compactSections();
    }
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setSectionMaterial(RenderProxyHandle handle, u32 section,
                                                          MaterialInstanceHandle material) {
    if (!material.valid()) {
        return Err("Every render proxy section requires a material instance");
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    const SectionSpan span = found.unwrap().get().sections;
    if (section >= span.count) {
        return Err("Render proxy section index is out of range");
    }
    section_materials_[span.first + section] = material;
    markDirty(handle.index, ProxyDirty::Materials);
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setKindData(RenderProxyHandle handle,
                                                   std::shared_ptr<const GeometryKindData> kind_data,
                                                   const geometry::AxisAlignedBound3f &local_bounds) {
    for (auto valid : {validateKindData(kind_data), validateBounds(local_bounds)}) {
        if (!valid) {
            return valid;
        }
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    RenderProxy &proxy = found.unwrap().get();
    const ProxyDirty dirty = slots_[handle.index].dirty;
    if (hasDirty(dirty, ProxyDirty::Added)) {
        proxy.previous_kind_data = kind_data;
    } else if (!hasDirty(dirty, ProxyDirty::KindData)) {
        proxy.previous_kind_data = proxy.kind_data;
    }
    proxy.kind_data = std::move(kind_data);
    proxy.local_bounds = local_bounds;
    proxy.world_bounds = computeWorldBounds(local_bounds, proxy.transform, proxy.instances);
    markDirty(handle.index, ProxyDirty::KindData);
    return Ok(unit);
}

Result<Unit, std::string> RenderScene::setInstances(RenderProxyHandle handle, std::vector<ProxyTransform> instances) {
    auto valid = validateInstances(instances);
    if (!valid) {
        return valid;
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    RenderProxy &proxy = found.unwrap().get();
    if (instances.size() > max_pick_ids || !pickRoom(std::max<u32>(1, instances.size()), proxy.instanceCount())) {
        return Err("Render scene pick id space is full");
    }
    proxy.instances = std::move(instances);
    proxy.world_bounds = computeWorldBounds(proxy.local_bounds, proxy.transform, proxy.instances);
    resizePicks(proxy, proxy.instanceCount());
    markDirty(handle.index, ProxyDirty::Instances);
    return Ok(unit);
}

Option<std::pair<RenderProxyHandle, u32>> RenderScene::resolvePick(u32 pick_id) const {
    if (pick_id >= picks_.size() || picks_[pick_id].slot == npos) {
        return none;
    }
    const Pick &pick = picks_[pick_id];
    return std::make_pair(proxies_[slots_[pick.slot].dense].handle, pick.instance);
}

bool RenderScene::pickRoom(u32 count, u32 released) const {
    return static_cast<u64>(live_picks_) - released + count <= max_pick_ids;
}

void RenderScene::resizePicks(RenderProxy &proxy, u32 count) {
    while (proxy.pick_ids.size() > count) {
        Pick &pick = picks_[proxy.pick_ids.back()];
        pick = {npos, 0, free_pick_};
        free_pick_ = proxy.pick_ids.back();
        proxy.pick_ids.pop_back();
        --live_picks_;
    }
    while (proxy.pick_ids.size() < count) {
        u32 id = free_pick_;
        if (id != npos) {
            free_pick_ = picks_[id].next_free;
        } else {
            id = static_cast<u32>(picks_.size());
            picks_.emplace_back();
        }
        picks_[id] = {proxy.handle.index, static_cast<u32>(proxy.pick_ids.size()), npos};
        proxy.pick_ids.push_back(id);
        ++live_picks_;
    }
}

bool RenderScene::contains(RenderProxyHandle handle) const {
    return handle.valid() && handle.index < slots_.size() && slots_[handle.index].dense != npos &&
           slots_[handle.index].generation == handle.generation;
}

ConstOptionRef<RenderProxy> RenderScene::find(RenderProxyHandle handle) const {
    if (!contains(handle)) {
        return none;
    }
    return std::cref(proxies_[slots_[handle.index].dense]);
}

Option<MaterialInstanceHandle> RenderScene::sectionMaterial(RenderProxyHandle handle, u32 section) const {
    if (!contains(handle)) {
        return none;
    }
    const SectionSpan span = proxies_[slots_[handle.index].dense].sections;
    if (section >= span.count) {
        return none;
    }
    return section_materials_[span.first + section];
}

RenderSceneDelta RenderScene::consumeDelta() {
    // Settling must run before the dirty list is drained: it adds Transform updates for proxies that stopped moving.
    for (RenderProxyHandle handle : settling_) {
        if (!contains(handle)) {
            continue;
        }
        RenderProxy &proxy = proxies_[slots_[handle.index].dense];
        const ProxyDirty dirty = slots_[handle.index].dirty;
        if (!hasDirty(dirty, ProxyDirty::Transform) && proxy.previous_transform != proxy.transform) {
            proxy.previous_transform = proxy.transform;
            markDirty(handle.index, ProxyDirty::Transform);
        }
        if (!hasDirty(dirty, ProxyDirty::KindData) && proxy.previous_kind_data != proxy.kind_data) {
            proxy.previous_kind_data = proxy.kind_data;
            markDirty(handle.index, ProxyDirty::KindData);
        }
    }
    settling_.clear();

    RenderSceneDelta delta;
    delta.removed_slots = std::move(removed_slots_);
    removed_slots_.clear();
    delta.updated.reserve(dirty_slots_.size());
    for (u32 slot_index : dirty_slots_) {
        Slot &slot = slots_[slot_index];
        const RenderProxy &proxy = proxies_[slot.dense];
        delta.updated.push_back({proxy.handle, slot.dirty});
        if ((hasDirty(slot.dirty, ProxyDirty::Transform) && proxy.previous_transform != proxy.transform) ||
            (hasDirty(slot.dirty, ProxyDirty::KindData) && proxy.previous_kind_data != proxy.kind_data)) {
            settling_.push_back(proxy.handle);
        }
        slot.dirty = ProxyDirty::None;
        slot.dirty_position = npos;
    }
    dirty_slots_.clear();
    return delta;
}

Result<std::reference_wrapper<RenderProxy>, std::string> RenderScene::live(RenderProxyHandle handle) {
    if (!contains(handle)) {
        return Err("Render proxy handle is stale or invalid");
    }
    return Ok(std::ref(proxies_[slots_[handle.index].dense]));
}

Result<SectionSpan, std::string> RenderScene::appendSections(const std::vector<MaterialInstanceHandle> &materials) {
    if (materials.size() > npos - section_materials_.size()) {
        return Err("Render scene section table is full");
    }
    const SectionSpan span{static_cast<u32>(section_materials_.size()), static_cast<u32>(materials.size())};
    section_materials_.insert(section_materials_.end(), materials.begin(), materials.end());
    return Ok(span);
}

void RenderScene::markDirty(u32 slot, ProxyDirty bits) {
    Slot &entry = slots_[slot];
    if (entry.dirty == ProxyDirty::None) {
        entry.dirty_position = static_cast<u32>(dirty_slots_.size());
        dirty_slots_.push_back(slot);
    }
    entry.dirty = entry.dirty | bits;
}

void RenderScene::clearDirty(u32 slot) {
    Slot &entry = slots_[slot];
    if (entry.dirty == ProxyDirty::None) {
        return;
    }
    const u32 position = entry.dirty_position;
    dirty_slots_[position] = dirty_slots_.back();
    slots_[dirty_slots_[position]].dirty_position = position;
    dirty_slots_.pop_back();
    entry.dirty = ProxyDirty::None;
    entry.dirty_position = npos;
}

void RenderScene::releaseSections(SectionSpan span) { dead_sections_ += span.count; }

void RenderScene::compactSections() {
    std::vector<MaterialInstanceHandle> compacted;
    compacted.reserve(section_materials_.size() - dead_sections_);
    for (RenderProxy &proxy : proxies_) {
        const auto first = section_materials_.begin() + proxy.sections.first;
        const auto moved_first = static_cast<u32>(compacted.size());
        compacted.insert(compacted.end(), first, first + proxy.sections.count);
        // A mirror stores spans, so a proxy whose span moved must re-upload its section rows.
        if (moved_first != proxy.sections.first) {
            proxy.sections.first = moved_first;
            markDirty(proxy.handle.index, ProxyDirty::Materials);
        }
    }
    section_materials_ = std::move(compacted);
    dead_sections_ = 0;
}

Result<Unit, std::string> RenderScene::validate() const {
    usize free_count = 0;
    for (u32 slot = free_head_; slot != npos; slot = slots_[slot].next_free) {
        if (slot >= slots_.size() || ++free_count > slots_.size()) {
            return Err("Render scene free list is corrupt");
        }
        if (slots_[slot].dense != npos || slots_[slot].generation == npos) {
            return Err("Render scene free list holds a live or retired slot");
        }
    }
    usize dead_slots = 0;
    usize dirty_count = 0;
    for (const Slot &slot : slots_) {
        if (slot.generation == 0) {
            return Err("Render scene slot has generation 0");
        }
        if (slot.dense == npos) {
            ++dead_slots;
            if (slot.dirty != ProxyDirty::None) {
                return Err("Render scene dead slot is dirty");
            }
        } else if (slot.dense >= proxies_.size()) {
            return Err("Render scene slot points past the dense proxies");
        }
        if (slot.dirty != ProxyDirty::None) {
            ++dirty_count;
        }
    }
    const usize retired_slots = static_cast<usize>(std::count_if(
        slots_.begin(), slots_.end(), [](const Slot &slot) { return slot.dense == npos && slot.generation == npos; }));
    if (dead_slots != free_count + retired_slots || proxies_.size() + dead_slots != slots_.size()) {
        return Err("Render scene slot accounting is inconsistent");
    }

    usize held_picks = 0;
    std::vector<SectionSpan> spans;
    spans.reserve(proxies_.size());
    for (usize dense = 0; dense < proxies_.size(); ++dense) {
        const RenderProxy &proxy = proxies_[dense];
        if (proxy.handle.index >= slots_.size() || slots_[proxy.handle.index].dense != dense ||
            slots_[proxy.handle.index].generation != proxy.handle.generation) {
            return Err("Render proxy handle does not round-trip through its slot");
        }
        for (auto valid : {validateKindData(proxy.kind_data), validateKindData(proxy.previous_kind_data),
                           validateBounds(proxy.local_bounds), validateTransform(proxy.transform),
                           validateTransform(proxy.previous_transform), validateInstances(proxy.instances),
                           validateFlags(proxy.flags)}) {
            if (!valid) {
                return valid;
            }
        }
        if (!proxy.geometry.valid() || proxy.sections.count == 0 || proxy.sections.first > section_materials_.size() ||
            proxy.sections.count > section_materials_.size() - proxy.sections.first) {
            return Err("Render proxy geometry or section span is invalid");
        }
        for (u32 section = 0; section < proxy.sections.count; ++section) {
            if (!section_materials_[proxy.sections.first + section].valid()) {
                return Err("Render proxy section has no material instance");
            }
        }
        const geometry::AxisAlignedBound3d bounds =
            computeWorldBounds(proxy.local_bounds, proxy.transform, proxy.instances);
        if (bounds != proxy.world_bounds) {
            return Err("Render proxy world bounds are stale");
        }
        if (proxy.pick_ids.size() != proxy.instanceCount()) {
            return Err("Render proxy must hold one pick id per instance");
        }
        for (u32 instance = 0; instance < proxy.pick_ids.size(); ++instance) {
            const u32 id = proxy.pick_ids[instance];
            if (id >= picks_.size() || picks_[id].slot != proxy.handle.index || picks_[id].instance != instance) {
                return Err("Render proxy pick id must resolve to its instance");
            }
        }
        held_picks += proxy.pick_ids.size();
        const ProxyDirty dirty = slots_[proxy.handle.index].dirty;
        if (hasDirty(dirty, ProxyDirty::Added) &&
            (proxy.previous_transform != proxy.transform || proxy.previous_kind_data != proxy.kind_data)) {
            return Err("Unpublished render proxy has a previous transform or kind data");
        }
        spans.push_back(proxy.sections);
    }
    std::sort(spans.begin(), spans.end(), [](SectionSpan left, SectionSpan right) { return left.first < right.first; });
    usize live_sections = 0;
    for (usize index = 0; index < spans.size(); ++index) {
        if (index > 0 && spans[index - 1].first + spans[index - 1].count > spans[index].first) {
            return Err("Render proxy section spans overlap");
        }
        live_sections += spans[index].count;
    }
    if (live_sections + dead_sections_ != section_materials_.size()) {
        return Err("Render scene section accounting is inconsistent");
    }
    usize free_picks = 0;
    for (u32 id = free_pick_; id != npos; id = picks_[id].next_free) {
        if (id >= picks_.size() || picks_[id].slot != npos || ++free_picks > picks_.size()) {
            return Err("Render scene pick id free list is corrupt");
        }
    }
    if (held_picks != live_picks_ || live_picks_ + free_picks != picks_.size() || live_picks_ > max_pick_ids) {
        return Err("Render scene pick id accounting is inconsistent");
    }

    if (dirty_slots_.size() != dirty_count) {
        return Err("Render scene dirty list does not cover every dirty slot");
    }
    for (usize position = 0; position < dirty_slots_.size(); ++position) {
        const u32 slot = dirty_slots_[position];
        if (slot >= slots_.size() || slots_[slot].dirty == ProxyDirty::None ||
            slots_[slot].dirty_position != position) {
            return Err("Render scene dirty list entry is inconsistent");
        }
    }
    std::vector<u32> removed = removed_slots_;
    std::sort(removed.begin(), removed.end());
    if (std::adjacent_find(removed.begin(), removed.end()) != removed.end()) {
        return Err("Render scene reports a slot removed twice");
    }
    for (u32 slot : removed) {
        if (slot >= slots_.size() || (slots_[slot].dense != npos && !hasDirty(slots_[slot].dirty, ProxyDirty::Added))) {
            return Err("Removed render scene slot holds a published proxy");
        }
    }
    return Ok(unit);
}

} // namespace vernon::render
