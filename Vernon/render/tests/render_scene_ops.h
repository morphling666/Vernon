#ifndef VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H
#define VERNON_RENDER_TESTS_RENDER_SCENE_OPS_H

#include "render/scene/geometry_table.h"
#include "render/scene/render_scene.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <memory>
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
        std::shared_ptr<const SkinPose> pose;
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
        SetPose,
        Consume,
        Stale,
        Invalid,
        AddGeometry,
        RemoveGeometry,
        SetGeometryRow,
        StaleGeometry,
        InvalidGeometry,
        Count,
    };

    struct ModelGeometry {
        GeometryHandle handle;
        u64 revision{};
        usize sections{};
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

    /// Null, as for a static proxy, in one draw of five; else one to four joint matrices.
    static std::shared_ptr<const SkinPose> pose(ByteReader &reader) {
        const u32 joints = reader.byte() % 5U;
        if (joints == 0) {
            return nullptr;
        }
        auto result = std::make_shared<SkinPose>();
        for (u32 value = 0; value < joints * 16; ++value) {
            result->bones.push_back(reader.unit());
        }
        return result;
    }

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
        case Op::SetPose: {
            const auto index = pick(reader);
            std::shared_ptr<const SkinPose> next = pose(reader);
            const Eigen::AlignedBox3f next_bounds = bounds(reader);
            if (!index) {
                return Ok(unit);
            }
            ModelProxy &proxy = model_[*index];
            if (!scene_.setPose(proxy.handle, next, next_bounds)) {
                return fail("setPose rejected a valid pose");
            }
            proxy.pose = std::move(next);
            proxy.local_bounds = next_bounds;
            mark(proxy, ProxyDirty::Pose);
            return Ok(unit);
        }
        case Op::Consume:
            return consumeAndCheck();
        case Op::Stale:
            return stale(reader);
        case Op::Invalid:
            return invalid(reader);
        case Op::AddGeometry:
            return addGeometry(reader);
        case Op::RemoveGeometry:
            return removeGeometry(reader);
        case Op::SetGeometryRow:
            return setGeometryRow(reader);
        case Op::StaleGeometry:
            return staleGeometry(reader);
        case Op::InvalidGeometry:
            return invalidGeometry(reader);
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
        desc.pose = pose(reader);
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
        proxy.pose = desc.pose;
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
            scene_.setSectionMaterial(handle, 0, {0, 1}) ||
            scene_.setPose(handle, nullptr, Eigen::AlignedBox3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones()))) {
            return fail("a stale handle reached a live proxy");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invalid(ByteReader &reader) {
        RenderProxyDesc desc;
        desc.geometry = {0, 1};
        desc.section_materials = {{0, 1}};
        desc.local_bounds = Eigen::AlignedBox3f(Eigen::Vector3f::Zero(), Eigen::Vector3f::Ones());
        const u8 kind = reader.byte() % 8U;
        auto broken_pose = std::make_shared<SkinPose>();
        broken_pose->bones.assign(16, 0.0F);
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
        case 6:
            desc.flags = static_cast<ProxyFlags>(1U << 31U);
            break;
        default:
            // Either a partial matrix or a non-finite element.
            if ((reader.byte() & 1U) != 0U) {
                broken_pose->bones.pop_back();
            } else {
                broken_pose->bones[5] = std::numeric_limits<f32>::quiet_NaN();
            }
            desc.pose = broken_pose;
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
            if (kind == 7 && scene_.setPose(handle, desc.pose, desc.local_bounds)) {
                return fail("setPose accepted an invalid pose");
            }
        }
        return Ok(unit);
    }

    static GeometryDesc geometryDesc(ByteReader &reader) {
        auto mesh = std::make_shared<StaticMeshData>();
        const u32 vertices = 1U + reader.byte() % 8U;
        for (u32 vertex = 0; vertex < vertices; ++vertex) {
            mesh->positions.insert(mesh->positions.end(), {reader.unit(), reader.unit(), reader.unit()});
            mesh->normals.insert(mesh->normals.end(), {0.0F, 0.0F, 1.0F});
            mesh->uvs.insert(mesh->uvs.end(), {reader.unit(), reader.unit()});
        }
        const u32 triangles = 1U + reader.byte() % 4U;
        for (u32 corner = 0; corner < triangles * 3; ++corner) {
            mesh->indices.push_back(reader.byte() % vertices);
        }
        GeometryDesc desc;
        const u32 sections = 1U + reader.byte() % 3U;
        for (u32 section = 0; section < sections; ++section) {
            const u32 first = reader.byte() % triangles;
            const u32 count = 1U + reader.byte() % (triangles - first);
            desc.sections.push_back({first * 3, count * 3, 0});
        }
        // A failure leaves the tangents empty, so adding this valid description fails and reports it.
        (void)generateTangents(*mesh, desc.sections);
        if ((reader.byte() & 1U) != 0U) {
            desc.kind = GeometryKind::SkinnedMesh;
            desc.skin = skinStreams(reader, vertices);
        }
        desc.mesh = std::move(mesh);
        return desc;
    }

    /// Weights drawn per vertex and divided by their sum, as producers do.
    static std::shared_ptr<SkinStreams> skinStreams(ByteReader &reader, u32 vertices) {
        auto skin = std::make_shared<SkinStreams>();
        for (u32 vertex = 0; vertex < vertices; ++vertex) {
            std::array<f32, 4> weights{};
            f32 sum = 0.0F;
            for (f32 &weight : weights) {
                weight = static_cast<f32>(reader.byte() % 4U);
                sum += weight;
            }
            if (sum == 0.0F) {
                weights[0] = sum = 1.0F;
            }
            for (const f32 weight : weights) {
                skin->joints.push_back(reader.byte() % 6U);
                skin->weights.push_back(weight / sum);
            }
        }
        return skin;
    }

    Option<usize> pickGeometry(ByteReader &reader) const {
        if (geometries_.empty()) {
            return none;
        }
        return static_cast<usize>(reader.word() % geometries_.size());
    }

    Result<Unit, std::string> addGeometry(ByteReader &reader) {
        const GeometryDesc desc = geometryDesc(reader);
        if (geometries_.size() >= max_proxies) {
            return Ok(unit);
        }
        auto handle = geometry_.add(desc);
        if (!handle) {
            return fail("GeometryTable::add rejected a valid description: " + handle.unwrap_err());
        }
        if (std::find(stale_geometries_.begin(), stale_geometries_.end(), handle.unwrap()) != stale_geometries_.end()) {
            return fail("GeometryTable::add reissued a stale handle");
        }
        geometries_.push_back(
            {handle.unwrap(), geometry_.find(handle.unwrap()).unwrap().get().revision, desc.sections.size()});
        return Ok(unit);
    }

    Result<Unit, std::string> removeGeometry(ByteReader &reader) {
        const auto index = pickGeometry(reader);
        if (!index) {
            return Ok(unit);
        }
        if (!geometry_.remove(geometries_[*index].handle)) {
            return fail("GeometryTable::remove rejected a live handle");
        }
        stale_geometries_.push_back(geometries_[*index].handle);
        geometries_[*index] = geometries_.back();
        geometries_.pop_back();
        return Ok(unit);
    }

    Result<Unit, std::string> setGeometryRow(ByteReader &reader) {
        const auto index = pickGeometry(reader);
        const GeometryDesc desc = geometryDesc(reader);
        if (!index) {
            return Ok(unit);
        }
        ModelGeometry &model = geometries_[*index];
        if (!geometry_.set(model.handle, desc)) {
            return fail("GeometryTable::set rejected a valid description");
        }
        const u64 revision = geometry_.find(model.handle).unwrap().get().revision;
        if (revision <= model.revision) {
            return fail("GeometryTable::set did not advance the row revision");
        }
        model.revision = revision;
        model.sections = desc.sections.size();
        return Ok(unit);
    }

    Result<Unit, std::string> staleGeometry(ByteReader &reader) {
        if (stale_geometries_.empty()) {
            return Ok(unit);
        }
        const GeometryHandle handle = stale_geometries_[reader.word() % stale_geometries_.size()];
        if (geometry_.contains(handle) || geometry_.find(handle) || geometry_.remove(handle) ||
            geometry_.set(handle, geometryDesc(reader))) {
            return fail("a stale geometry handle reached a live row");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> invalidGeometry(ByteReader &reader) {
        GeometryDesc desc = geometryDesc(reader);
        auto mesh = std::make_shared<StaticMeshData>(*desc.mesh);
        auto skin = std::make_shared<SkinStreams>(desc.skin != nullptr ? *desc.skin
                                                                       : *skinStreams(reader, mesh->vertexCount()));
        switch (reader.byte() % 12U) {
        case 0:
            desc.mesh = nullptr;
            break;
        case 1:
            desc.sections.clear();
            break;
        case 2:
            desc.sections.front().index_count = 2;
            break;
        case 3:
            desc.sections.front().first_index = static_cast<u32>(mesh->indices.size());
            break;
        case 4:
            desc.sections.front().base_vertex = mesh->vertexCount();
            break;
        case 5:
            mesh->positions.front() = std::numeric_limits<f32>::infinity();
            break;
        case 6:
            mesh->normals.pop_back();
            break;
        case 7:
            mesh->tangents.assign(mesh->tangents.size(), 0.0F);
            break;
        case 8:
            mesh->indices.front() = mesh->vertexCount();
            desc.sections = {{0, static_cast<u32>(mesh->indices.size()), 0}};
            break;
        case 9:
            // Skin streams on a kind that has none, or a skinned kind without them.
            if (desc.kind == GeometryKind::SkinnedMesh) {
                desc.skin = nullptr;
            } else {
                desc.skin = skin;
            }
            break;
        case 10:
            skin->weights.front() += 0.5F;
            desc.kind = GeometryKind::SkinnedMesh;
            desc.skin = skin;
            break;
        default:
            skin->joints.pop_back();
            desc.kind = GeometryKind::SkinnedMesh;
            desc.skin = skin;
            break;
        }
        if (desc.mesh != nullptr) {
            desc.mesh = std::move(mesh);
        }
        const usize before = geometry_.size();
        if (geometry_.add(desc) || geometry_.size() != before) {
            return fail("GeometryTable::add accepted an invalid description");
        }
        if (const auto index = pickGeometry(reader)) {
            const ModelGeometry &model = geometries_[*index];
            if (geometry_.set(model.handle, desc) ||
                geometry_.find(model.handle).unwrap().get().revision != model.revision) {
                return fail("GeometryTable::set accepted an invalid description");
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> checkGeometry() const {
        auto valid = geometry_.validate();
        if (!valid) {
            return fail("GeometryTable::validate: " + valid.unwrap_err());
        }
        if (geometry_.size() != geometries_.size()) {
            return fail("geometry row count differs from the model");
        }
        for (const ModelGeometry &model : geometries_) {
            const auto row = geometry_.find(model.handle);
            if (!row || row.unwrap().get().revision != model.revision ||
                row.unwrap().get().value.sections.size() != model.sections) {
                return fail("geometry row differs from the model");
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
        auto geometry = checkGeometry();
        if (!geometry) {
            return geometry;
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
                proxy.layer_mask != expected.layer_mask || proxy.sections.count != expected.sections.size() ||
                proxy.pose != expected.pose) {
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
    GeometryTable geometry_;
    std::vector<ModelGeometry> geometries_;
    std::vector<GeometryHandle> stale_geometries_;
};

} // namespace vernon::render::testing

#endif
