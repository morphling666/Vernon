#ifndef VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H
#define VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H

#include "render/scene/render_scene.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render::testing {

class ByteReader {
public:
    ByteReader(const u8 *data, usize size) : data_(data), size_(size) {}

    bool empty() const { return position_ >= size_; }
    u8 byte() { return empty() ? 0 : data_[position_++]; }
    u32 word() {
        u32 value = 0;
        for (u32 index = 0; index < 4; ++index) {
            value |= static_cast<u32>(byte()) << (8U * index);
        }
        return value;
    }
    /// Maps one byte to [-1, 1].
    f32 unit() { return static_cast<f32>(byte()) / 127.5F - 1.0F; }

private:
    const u8 *data_;
    usize size_;
    usize position_{};
};

/// Replays a byte stream as RenderScene operations against a model of the documented semantics.
class RenderSceneOpRunner {
public:
    Result<Unit, std::string> run(const u8 *data, usize size) {
        ByteReader reader(data, size);
        while (!reader.empty()) {
            auto step = apply(reader);
            if (!step) {
                return step;
            }
            auto checked = check();
            if (!checked) {
                return checked;
            }
        }
        return consumeAndCheck();
    }

private:
    struct ModelProxy {
        RenderProxyHandle handle;
        GeometryHandle geometry;
        std::vector<MaterialInstanceHandle> sections;
        Eigen::AlignedBox3f local_bounds;
        ProxyTransform transform;
        ProxyTransform previous;
        ProxyFlags flags{};
        u32 layer_mask{};
        ProxyDirty dirty{ProxyDirty::None};
        bool moved{};
        bool needs_settle{};
        u32 section_first{};
    };

    enum class Op : u8 {
        Add,
        Remove,
        SetTransform,
        SetFlags,
        SetLayerMask,
        SetGeometry,
        SetSectionMaterial,
        Consume,
        Stale,
        Invalid,
        Count,
    };

    static constexpr usize max_proxies = 192;

    static Result<Unit, std::string> fail(const std::string &message) { return Err("RenderScene oracle: " + message); }

    static GeometryHandle geometry(ByteReader &reader) { return {reader.byte(), 1U + reader.byte()}; }
    static MaterialInstanceHandle material(ByteReader &reader) { return {reader.byte(), 1U + reader.byte()}; }

    static std::vector<MaterialInstanceHandle> sections(ByteReader &reader) {
        std::vector<MaterialInstanceHandle> materials(1U + reader.byte() % 6U);
        for (MaterialInstanceHandle &handle : materials) {
            handle = material(reader);
        }
        return materials;
    }

    static Eigen::AlignedBox3f bounds(ByteReader &reader) {
        const Eigen::Vector3f min(reader.unit() * 10.0F, reader.unit() * 10.0F, reader.unit() * 10.0F);
        const Eigen::Vector3f size(0.01F + static_cast<f32>(reader.byte()) * 0.1F,
                                   0.01F + static_cast<f32>(reader.byte()) * 0.1F,
                                   0.01F + static_cast<f32>(reader.byte()) * 0.1F);
        return {min, min + size};
    }

    static ProxyTransform transform(ByteReader &reader) {
        ProxyTransform result;
        // Planet-scale translations exercise the f64 world-bounds center.
        const f64 range = (reader.byte() & 1U) != 0U ? 6.4e6 : 100.0;
        result.translation = Eigen::Vector3d(reader.unit(), reader.unit(), reader.unit()) * range;
        Eigen::Quaternionf rotation(reader.unit(), reader.unit(), reader.unit(), reader.unit());
        result.rotation = rotation.squaredNorm() < 1e-4F ? Eigen::Quaternionf::Identity() : rotation.normalized();
        result.scale = Eigen::Vector3f(reader.unit(), reader.unit(), reader.unit()) * 4.0F;
        for (u32 axis = 0; axis < 3; ++axis) {
            if (std::abs(result.scale[axis]) < 0.05F) {
                result.scale[axis] = 1.0F;
            }
        }
        return result;
    }

    static ProxyFlags flags(ByteReader &reader) { return static_cast<ProxyFlags>(reader.byte() & 0x3FU); }

    Option<usize> pick(ByteReader &reader) const {
        if (model_.empty()) {
            return none;
        }
        return static_cast<usize>(reader.word() % model_.size());
    }

    void mark(ModelProxy &proxy, ProxyDirty bits) { proxy.dirty = proxy.dirty | bits; }

    Result<Unit, std::string> apply(ByteReader &reader) {
        switch (static_cast<Op>(reader.byte() % static_cast<u8>(Op::Count))) {
        case Op::Add:
            return add(reader);
        case Op::Remove:
            return remove(reader);
        case Op::SetTransform: {
            const auto index = pick(reader);
            const ProxyTransform next = transform(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setTransform(proxy.handle, next)) {
                return fail("setTransform rejected a live proxy");
            }
            if (hasDirty(proxy.dirty, ProxyDirty::Added)) {
                proxy.previous = next;
            } else if (!proxy.moved) {
                proxy.previous = proxy.transform;
            }
            proxy.moved = !hasDirty(proxy.dirty, ProxyDirty::Added) || proxy.moved;
            proxy.transform = next;
            mark(proxy, ProxyDirty::Transform);
            return Ok(unit);
        }
        case Op::SetFlags: {
            const auto index = pick(reader);
            const ProxyFlags next = flags(reader);
            if (!index) {
                return Ok(unit);
            }
            if (!scene_.setFlags(model_[*index].handle, next)) {
                return fail("setFlags rejected valid flags");
            }
            model_[*index].flags = next;
            mark(model_[*index], ProxyDirty::Flags);
            return Ok(unit);
        }
        case Op::SetLayerMask: {
            const auto index = pick(reader);
            const u32 next = reader.word();
            if (!index) {
                return Ok(unit);
            }
            if (!scene_.setLayerMask(model_[*index].handle, next)) {
                return fail("setLayerMask rejected a live proxy");
            }
            model_[*index].layer_mask = next;
            mark(model_[*index], ProxyDirty::Flags);
            return Ok(unit);
        }
        case Op::SetGeometry: {
            const auto index = pick(reader);
            const GeometryHandle next_geometry = geometry(reader);
            const Eigen::AlignedBox3f next_bounds = bounds(reader);
            const std::vector<MaterialInstanceHandle> next_sections = sections(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setGeometry(proxy.handle, next_geometry, next_bounds, next_sections)) {
                return fail("setGeometry rejected valid geometry");
            }
            proxy.geometry = next_geometry;
            proxy.local_bounds = next_bounds;
            proxy.sections = next_sections;
            mark(proxy, ProxyDirty::Geometry | ProxyDirty::Materials);
            return Ok(unit);
        }
        case Op::SetSectionMaterial: {
            const auto index = pick(reader);
            const u8 section = reader.byte();
            const MaterialInstanceHandle next = material(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            const auto result = scene_.setSectionMaterial(proxy.handle, section % 8U, next);
            if ((section % 8U < proxy.sections.size()) != result.is_ok()) {
                return fail("setSectionMaterial range check disagrees with the section count");
            }
            if (result) {
                proxy.sections[section % 8U] = next;
                mark(proxy, ProxyDirty::Materials);
            }
            return Ok(unit);
        }
        case Op::Consume:
            return consumeAndCheck();
        case Op::Stale:
            return stale(reader);
        case Op::Invalid:
            return invalid(reader);
        case Op::Count:
            break;
        }
        return Ok(unit);
    }

    Result<Unit, std::string> add(ByteReader &reader) {
        RenderProxyDesc desc;
        desc.geometry = geometry(reader);
        desc.local_bounds = bounds(reader);
        desc.section_materials = sections(reader);
        desc.transform = transform(reader);
        desc.flags = flags(reader);
        desc.layer_mask = reader.word();
        if (model_.size() >= max_proxies) {
            return Ok(unit);
        }
        auto handle = scene_.add(desc);
        if (!handle) {
            return fail("add rejected a valid description: " + handle.unwrap_err());
        }
        const RenderProxyHandle added = handle.unwrap();
        if (std::find(stale_.begin(), stale_.end(), added) != stale_.end()) {
            return fail("add reissued a stale handle");
        }
        ModelProxy proxy;
        proxy.handle = added;
        proxy.geometry = desc.geometry;
        proxy.sections = desc.section_materials;
        proxy.local_bounds = desc.local_bounds;
        proxy.transform = desc.transform;
        proxy.previous = desc.transform;
        proxy.flags = desc.flags;
        proxy.layer_mask = desc.layer_mask;
        proxy.dirty = ProxyDirty::Added;
        proxy.section_first = scene_.find(added).unwrap().get().sections.first;
        model_.push_back(proxy);
        return Ok(unit);
    }

    Result<Unit, std::string> remove(ByteReader &reader) {
        const auto index = pick(reader);
        if (!index) {
            return Ok(unit);
        }
        const ModelProxy proxy = model_[*index];
        if (!scene_.remove(proxy.handle)) {
            return fail("remove rejected a live proxy");
        }
        if (!hasDirty(proxy.dirty, ProxyDirty::Added)) {
            expected_removed_.push_back(proxy.handle.index);
        }
        model_[*index] = model_.back();
        model_.pop_back();
        stale_.push_back(proxy.handle);
        return Ok(unit);
    }

    Result<Unit, std::string> stale(ByteReader &reader) {
        if (stale_.empty()) {
            return Ok(unit);
        }
        const RenderProxyHandle handle = stale_[reader.word() % stale_.size()];
        if (scene_.contains(handle) || scene_.find(handle) || scene_.sectionMaterial(handle, 0) ||
            scene_.remove(handle) || scene_.setTransform(handle, ProxyTransform{}) ||
            scene_.setFlags(handle, ProxyFlags::None) || scene_.setLayerMask(handle, 0) ||
            scene_.setSectionMaterial(handle, 0, {0, 1})) {
            return fail("a stale handle reached a live proxy");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invalid(ByteReader &reader) {
        RenderProxyDesc desc;
        desc.geometry = {0, 1};
        desc.section_materials = {{0, 1}};
        desc.local_bounds = Eigen::AlignedBox3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones());
        const u8 kind = reader.byte() % 7U;
        switch (kind) {
        case 0:
            desc.geometry = {};
            break;
        case 1:
            desc.section_materials.clear();
            break;
        case 2:
            desc.section_materials.push_back({});
            break;
        case 3:
            desc.local_bounds = Eigen::AlignedBox3f();
            break;
        case 4:
            desc.transform.translation.x() = std::numeric_limits<f64>::quiet_NaN();
            break;
        case 5:
            desc.transform.rotation = Eigen::Quaternionf(2.0F, 0.0F, 0.0F, 0.0F);
            break;
        default:
            desc.flags = static_cast<ProxyFlags>(1U << 31U);
            break;
        }
        const usize before = scene_.size();
        if (scene_.add(desc) || scene_.size() != before) {
            return fail("add accepted an invalid description");
        }
        if (const auto index = pick(reader)) {
            const RenderProxyHandle handle = model_[*index].handle;
            if ((kind == 4 || kind == 5) && scene_.setTransform(handle, desc.transform)) {
                return fail("setTransform accepted an invalid transform");
            }
            if (kind == 6 && scene_.setFlags(handle, desc.flags)) {
                return fail("setFlags accepted unknown bits");
            }
            if (kind <= 3 && scene_.setGeometry(handle, desc.geometry, desc.local_bounds, desc.section_materials)) {
                return fail("setGeometry accepted invalid geometry");
            }
            if (scene_.setSectionMaterial(handle, 0, {})) {
                return fail("setSectionMaterial accepted an invalid material");
            }
        }
        return Ok(unit);
    }

    static bool contains(const ProxyBounds &bounds, const Eigen::Vector3d &point) {
        const Eigen::Vector3d offset = (point - bounds.center).cwiseAbs();
        const Eigen::Vector3d slack = bounds.extent.cast<f64>() * (1.0 + 1e-5) + Eigen::Vector3d::Constant(1e-3);
        return (offset.array() <= slack.array()).all();
    }

    static bool tight(const ProxyBounds &bounds, const Eigen::AlignedBox3f &local, const ProxyTransform &transform) {
        const Eigen::Matrix3d linear =
            transform.rotation.toRotationMatrix().cast<f64>() * transform.scale.cast<f64>().asDiagonal();
        Eigen::Vector3d max_offset = Eigen::Vector3d::Zero();
        for (u32 corner = 0; corner < 8; ++corner) {
            const Eigen::Vector3d point =
                transform.translation +
                linear * local.corner(static_cast<Eigen::AlignedBox3f::CornerType>(corner)).cast<f64>();
            if (!contains(bounds, point)) {
                return false;
            }
            max_offset = max_offset.cwiseMax((point - bounds.center).cwiseAbs());
        }
        const Eigen::Vector3d slack = bounds.extent.cast<f64>() * 1e-4 + Eigen::Vector3d::Constant(1e-3);
        return ((bounds.extent.cast<f64>() - max_offset).array() <= slack.array()).all();
    }

    Result<Unit, std::string> check() {
        auto valid = scene_.validate();
        if (!valid) {
            return fail("validate: " + valid.unwrap_err());
        }
        if (scene_.size() != model_.size()) {
            return fail("proxy count differs from the model");
        }
        for (ModelProxy &expected : model_) {
            const auto found = scene_.find(expected.handle);
            if (!found) {
                return fail("a live handle is not found");
            }
            const RenderProxy &proxy = found.unwrap().get();
            if (proxy.handle != expected.handle || proxy.geometry != expected.geometry ||
                proxy.local_bounds.min() != expected.local_bounds.min() ||
                proxy.local_bounds.max() != expected.local_bounds.max() || proxy.transform != expected.transform ||
                proxy.previous_transform != expected.previous || proxy.flags != expected.flags ||
                proxy.layer_mask != expected.layer_mask || proxy.sections.count != expected.sections.size()) {
                return fail("proxy state differs from the model");
            }
            for (u32 section = 0; section < expected.sections.size(); ++section) {
                const auto material = scene_.sectionMaterial(expected.handle, section);
                if (!material || *material != expected.sections[section]) {
                    return fail("section material differs from the model");
                }
            }
            if (scene_.sectionMaterial(expected.handle, proxy.sections.count)) {
                return fail("section lookup past the end succeeded");
            }
            if (!tight(proxy.world_bounds, proxy.local_bounds, proxy.transform)) {
                return fail("world bounds do not tightly enclose the transformed local bounds");
            }
            // Section compaction moves spans; a moved span must be re-published.
            if (proxy.sections.first != expected.section_first) {
                expected.section_first = proxy.sections.first;
                mark(expected, ProxyDirty::Materials);
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> consumeAndCheck() {
        for (ModelProxy &proxy : model_) {
            if (!proxy.moved && proxy.needs_settle) {
                proxy.previous = proxy.transform;
                mark(proxy, ProxyDirty::Transform);
            }
        }
        RenderSceneDelta delta = scene_.consumeDelta();

        std::sort(delta.removed_slots.begin(), delta.removed_slots.end());
        std::sort(expected_removed_.begin(), expected_removed_.end());
        if (delta.removed_slots != expected_removed_) {
            return fail("removed slots differ from the model");
        }
        expected_removed_.clear();

        std::unordered_map<u64, ProxyDirty> updates;
        for (const ProxyUpdate &update : delta.updated) {
            const u64 key = (static_cast<u64>(update.handle.index) << 32U) | update.handle.generation;
            if (update.dirty == ProxyDirty::None || !updates.emplace(key, update.dirty).second) {
                return fail("delta reports an empty or duplicated update");
            }
        }
        usize expected_updates = 0;
        for (ModelProxy &proxy : model_) {
            if (proxy.dirty == ProxyDirty::None) {
                continue;
            }
            ++expected_updates;
            const u64 key = (static_cast<u64>(proxy.handle.index) << 32U) | proxy.handle.generation;
            const auto update = updates.find(key);
            if (update == updates.end() || update->second != proxy.dirty) {
                return fail("delta dirty bits differ from the model");
            }
            proxy.needs_settle = hasDirty(proxy.dirty, ProxyDirty::Transform) && proxy.previous != proxy.transform;
            proxy.dirty = ProxyDirty::None;
            proxy.moved = false;
        }
        if (expected_updates != updates.size()) {
            return fail("delta reports updates the model does not expect");
        }
        return check();
    }

    RenderScene scene_;
    std::vector<ModelProxy> model_;
    std::vector<RenderProxyHandle> stale_;
    std::vector<u32> expected_removed_;
};

} // namespace vernon::render::testing

#endif
