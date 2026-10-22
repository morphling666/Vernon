#include "render/scene/render_scene.h"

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

Result<Unit, std::string> validateBounds(const Eigen::AlignedBox3f &bounds) {
    if (bounds.isEmpty() || !bounds.min().allFinite() || !bounds.max().allFinite()) {
        return Err("Render proxy local bounds must be finite and non-empty");
    }
    return Ok(unit);
}

Result<Unit, std::string> validatePose(const std::shared_ptr<const SkinPose> &pose) {
    if (pose == nullptr) {
        return Ok(unit);
    }
    if (pose->bones.empty() || pose->bones.size() % 16 != 0 ||
        !std::all_of(pose->bones.begin(), pose->bones.end(), [](f32 value) { return std::isfinite(value); })) {
        return Err("Render proxy pose must be finite 4x4 joint matrices");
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

ProxyBounds computeWorldBounds(const Eigen::AlignedBox3f &local_bounds, const ProxyTransform &transform) {
    const Eigen::Matrix3f linear = transform.rotation.toRotationMatrix() * transform.scale.asDiagonal();
    const Eigen::Vector3f local_center = local_bounds.center();
    const Eigen::Vector3f half_size = local_bounds.sizes() * 0.5F;
    ProxyBounds bounds;
    bounds.center = transform.translation + (linear * local_center).cast<f64>();
    bounds.extent = linear.cwiseAbs() * half_size;
    return bounds;
}

Result<RenderProxyHandle, std::string> RenderScene::add(const RenderProxyDesc &desc) {
    for (auto valid :
         {validateGeometry(desc.geometry, desc.section_materials), validatePose(desc.pose),
          validateBounds(desc.local_bounds), validateTransform(desc.transform), validateFlags(desc.flags)}) {
        if (!valid) {
            return Err(std::move(valid).unwrap_err());
        }
    }
    if (free_head_ == npos && slots_.size() >= npos) {
        return Err("Render scene slot table is full");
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
    proxy.pose = desc.pose;
    proxy.local_bounds = desc.local_bounds;
    proxy.transform = desc.transform;
    proxy.previous_transform = desc.transform;
    proxy.world_bounds = computeWorldBounds(desc.local_bounds, desc.transform);
    proxy.flags = desc.flags;
    proxy.layer_mask = desc.layer_mask;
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
    proxy.world_bounds = computeWorldBounds(proxy.local_bounds, transform);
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
                                                   const Eigen::AlignedBox3f &local_bounds,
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
    proxy.world_bounds = computeWorldBounds(local_bounds, proxy.transform);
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

Result<Unit, std::string> RenderScene::setPose(RenderProxyHandle handle, std::shared_ptr<const SkinPose> pose,
                                               const Eigen::AlignedBox3f &local_bounds) {
    for (auto valid : {validatePose(pose), validateBounds(local_bounds)}) {
        if (!valid) {
            return valid;
        }
    }
    auto found = live(handle);
    if (!found) {
        return Err(std::move(found).unwrap_err());
    }
    RenderProxy &proxy = found.unwrap().get();
    proxy.pose = std::move(pose);
    proxy.local_bounds = local_bounds;
    proxy.world_bounds = computeWorldBounds(local_bounds, proxy.transform);
    markDirty(handle.index, ProxyDirty::Pose);
    return Ok(unit);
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
        if (!contains(handle) || hasDirty(slots_[handle.index].dirty, ProxyDirty::Transform)) {
            continue;
        }
        RenderProxy &proxy = proxies_[slots_[handle.index].dense];
        proxy.previous_transform = proxy.transform;
        markDirty(handle.index, ProxyDirty::Transform);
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
        if (hasDirty(slot.dirty, ProxyDirty::Transform) && proxy.previous_transform != proxy.transform) {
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

    std::vector<SectionSpan> spans;
    spans.reserve(proxies_.size());
    for (usize dense = 0; dense < proxies_.size(); ++dense) {
        const RenderProxy &proxy = proxies_[dense];
        if (proxy.handle.index >= slots_.size() || slots_[proxy.handle.index].dense != dense ||
            slots_[proxy.handle.index].generation != proxy.handle.generation) {
            return Err("Render proxy handle does not round-trip through its slot");
        }
        for (auto valid :
             {validatePose(proxy.pose), validateBounds(proxy.local_bounds), validateTransform(proxy.transform),
              validateTransform(proxy.previous_transform), validateFlags(proxy.flags)}) {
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
        const ProxyBounds bounds = computeWorldBounds(proxy.local_bounds, proxy.transform);
        if (bounds.center != proxy.world_bounds.center || bounds.extent != proxy.world_bounds.extent) {
            return Err("Render proxy world bounds are stale");
        }
        const ProxyDirty dirty = slots_[proxy.handle.index].dirty;
        if (hasDirty(dirty, ProxyDirty::Added) && proxy.previous_transform != proxy.transform) {
            return Err("Unpublished render proxy has a previous transform");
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
