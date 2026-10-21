#ifndef VERNON_SCENE_TESTS_MESH_REGISTRY_OPS_H
#define VERNON_SCENE_TESTS_MESH_REGISTRY_OPS_H

#include "render/tests/render_scene_ops.h"
#include "scene/mesh_registry.h"

#include <algorithm>
#include <map>
#include <set>
#include <vector>

namespace vernon::testing {

using render::testing::ByteReader;

/// Replays a byte stream as MeshRegistry and MeshHandle operations against a model of the live resources: a resource
/// lives exactly while a handle names it, `set` advances its revision and `write` counts itself on Dynamic ones.
class MeshRegistryOpRunner {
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
        handles_.clear();
        auto released = check();
        if (released && registry_.size() != 0) {
            return fail("resources outlive their last handle");
        }
        return released;
    }

private:
    enum class Op : u8 { Add, Copy, Assign, Move, Drop, Set, Write, Invalid, Foreign, Count };

    struct ModelResource {
        u64 revision{};
        u64 writes{};
        render::GeometryUsage usage{};
    };

    static constexpr usize max_handles = 64;

    static Result<Unit, std::string> fail(const std::string &message) { return Err("MeshRegistry oracle: " + message); }

    static u64 key(MeshId id) { return (static_cast<u64>(id.index) << 32U) | id.generation; }

    Option<usize> pick(ByteReader &reader) const {
        if (handles_.empty()) {
            return none;
        }
        return static_cast<usize>(reader.word() % handles_.size());
    }

    const MeshRegistry::Row &row(const MeshHandle &handle) const { return registry_.find(handle).unwrap().get(); }

    Result<Unit, std::string> apply(ByteReader &reader) {
        switch (static_cast<Op>(reader.byte() % static_cast<u8>(Op::Count))) {
        case Op::Add:
            return add(reader);
        case Op::Copy: {
            const auto index = pick(reader);
            if (index && handles_.size() < max_handles) {
                MeshHandle copy(handles_[*index]);
                handles_.push_back(std::move(copy));
            }
            return Ok(unit);
        }
        case Op::Assign: {
            const auto from = pick(reader);
            const auto to = pick(reader);
            if (from) {
                handles_[*to] = handles_[*from];
            }
            return Ok(unit);
        }
        case Op::Move: {
            const auto from = pick(reader);
            const auto to = pick(reader);
            if (!from) {
                return Ok(unit);
            }
            MeshHandle &target = handles_[*to];
            target = std::move(handles_[*from]);
            if (*from == *to) {
                return target.valid() ? Ok(unit) : fail("a self-move emptied the handle");
            }
            if (handles_[*from].valid()) {
                return fail("a moved-from handle still names a resource");
            }
            handles_.erase(handles_.begin() + static_cast<std::ptrdiff_t>(*from));
            return Ok(unit);
        }
        case Op::Drop: {
            const auto index = pick(reader);
            if (index) {
                handles_.erase(handles_.begin() + static_cast<std::ptrdiff_t>(*index));
            }
            return Ok(unit);
        }
        case Op::Set:
            return set(reader);
        case Op::Write:
            return write(reader);
        case Op::Invalid:
            return invalid(reader);
        case Op::Foreign:
            return foreign(reader);
        case Op::Count:
            break;
        }
        return Ok(unit);
    }

    Result<Unit, std::string> add(ByteReader &reader) {
        const render::GeometryDesc added = render::testing::geometryDesc(reader);
        if (handles_.size() >= max_handles) {
            return Ok(unit);
        }
        auto handle = registry_.add(added);
        if (!handle) {
            return fail("add rejected valid content: " + handle.unwrap_err());
        }
        const MeshHandle &added_handle = handle.unwrap();
        if (!issued_.insert(key(added_handle.id())).second) {
            return fail("add reissued the id of a live or released resource");
        }
        model_.emplace(key(added_handle.id()), ModelResource{row(added_handle).revision, 0, added.usage});
        handles_.push_back(added_handle);
        return Ok(unit);
    }

    Result<Unit, std::string> set(ByteReader &reader) {
        const auto index = pick(reader);
        const render::GeometryDesc next = render::testing::geometryDesc(reader);
        if (!index) {
            return Ok(unit);
        }
        const MeshHandle &handle = handles_[*index];
        ModelResource &model = model_.at(key(handle.id()));
        const bool set = registry_.set(handle, next).is_ok();
        if (set != (next.usage == model.usage)) {
            return fail("set must succeed exactly when the usage stays");
        }
        if (set) {
            if (row(handle).revision <= model.revision) {
                return fail("set did not advance the revision");
            }
            model.revision = row(handle).revision;
            model.writes = 0;
        }
        return Ok(unit);
    }

    Result<Unit, std::string> write(ByteReader &reader) {
        const auto index = pick(reader);
        if (!index) {
            return Ok(unit);
        }
        const MeshHandle &handle = handles_[*index];
        ModelResource &model = model_.at(key(handle.id()));
        std::shared_ptr<const geometry::SurfaceMesh> rewritten =
            render::testing::rewrittenMesh(reader, row(handle).value);
        if (registry_.write(handle, render::testing::regrownMesh(*rewritten))) {
            return fail("write accepted a topology change");
        }
        const bool written = registry_.write(handle, std::move(rewritten)).is_ok();
        if (written != (model.usage == render::GeometryUsage::Dynamic)) {
            return fail("write must succeed exactly on a Dynamic resource");
        }
        model.writes += written ? 1U : 0U;
        return Ok(unit);
    }

    Result<Unit, std::string> invalid(ByteReader &reader) {
        render::GeometryDesc broken = render::testing::geometryDesc(reader);
        if ((reader.byte() & 1U) != 0U) {
            broken.mesh = nullptr;
        } else {
            geometry::SurfaceMesh mesh = *broken.mesh;
            mesh.attributes().remove(geometry::attributes::normal.name).expect("the mesh has normals");
            broken.mesh = std::make_shared<const geometry::SurfaceMesh>(std::move(mesh));
        }
        const usize before = registry_.size();
        if (registry_.add(broken) || registry_.size() != before) {
            return fail("add accepted a description its geometry rejects");
        }
        if (const auto index = pick(reader)) {
            const u64 revision = row(handles_[*index]).revision;
            if (registry_.set(handles_[*index], broken) || row(handles_[*index]).revision != revision) {
                return fail("set accepted a description its geometry rejects");
            }
        }
        return Ok(unit);
    }

    Result<Unit, std::string> foreign(ByteReader &reader) {
        MeshRegistry other;
        const render::GeometryDesc added = render::testing::geometryDesc(reader);
        const MeshHandle handle = other.add(added).unwrap();
        if (registry_.find(handle) || registry_.find(MeshHandle()) || registry_.set(handle, added) ||
            registry_.write(handle, added.mesh)) {
            return fail("a handle of another registry or an empty one reached a resource");
        }
        return Ok(unit);
    }

    Result<Unit, std::string> check() {
        auto valid = registry_.validate();
        if (!valid) {
            return fail("validate: " + valid.unwrap_err());
        }
        std::set<u64> live;
        for (const MeshHandle &handle : handles_) {
            if (!handle.valid()) {
                return fail("a held handle is empty");
            }
            live.insert(key(handle.id()));
        }
        for (auto entry = model_.begin(); entry != model_.end();) {
            entry = live.count(entry->first) != 0 ? std::next(entry) : model_.erase(entry);
        }
        if (registry_.size() != model_.size()) {
            return fail("the registry holds resources no handle names, or lost one a handle names");
        }
        for (const MeshHandle &handle : handles_) {
            const auto found = registry_.find(handle);
            const ModelResource &model = model_.at(key(handle.id()));
            if (!found || found.unwrap().get().revision != model.revision ||
                found.unwrap().get().value.writes != model.writes || found.unwrap().get().value.usage != model.usage) {
                return fail("a resource differs from the model");
            }
        }
        return Ok(unit);
    }

    MeshRegistry registry_;
    std::vector<MeshHandle> handles_;
    // By id: every resource some handle named since its add; pruned once none does.
    std::map<u64, ModelResource> model_;
    std::set<u64> issued_;
};

} // namespace vernon::testing

#endif
