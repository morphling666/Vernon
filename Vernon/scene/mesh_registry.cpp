#include "scene/mesh_registry.h"

#include "utils/common.hpp"

namespace vernon {
namespace detail {

struct MeshRegistryState {
    render::GenerationalTable<MeshTag, render::Geometry> rows;
    // By slot: the handles naming the slot's resource, 0 for a dead slot.
    std::vector<usize> references;
};

} // namespace detail

MeshHandle::MeshHandle(std::shared_ptr<detail::MeshRegistryState> state, MeshId id)
    : state_(std::move(state)), id_(id) {
    ++state_->references[id_.index];
}

MeshHandle::MeshHandle(const MeshHandle &other) : state_(other.state_), id_(other.id_) {
    if (state_ != nullptr) {
        ++state_->references[id_.index];
    }
}

MeshHandle::MeshHandle(MeshHandle &&other) noexcept : state_(std::move(other.state_)), id_(other.id_) {
    other.id_ = {};
}

MeshHandle &MeshHandle::operator=(const MeshHandle &other) {
    if (this != &other) {
        MeshHandle copy(other);
        *this = std::move(copy);
    }
    return *this;
}

MeshHandle &MeshHandle::operator=(MeshHandle &&other) noexcept {
    if (this != &other) {
        release();
        state_ = std::move(other.state_);
        id_ = other.id_;
        other.id_ = {};
    }
    return *this;
}

MeshHandle::~MeshHandle() { release(); }

ConstOptionRef<MeshRow> MeshHandle::row() const {
    if (state_ == nullptr) {
        return none;
    }
    return state_->rows.find(id_);
}

void MeshHandle::release() {
    if (state_ == nullptr) {
        return;
    }
    if (--state_->references[id_.index] == 0) {
        state_->rows.remove(id_).expect("a referenced mesh resource is live");
    }
    state_.reset();
    id_ = {};
}

MeshRegistry::MeshRegistry() : state_(std::make_shared<detail::MeshRegistryState>()) {}

MeshRegistry::~MeshRegistry() = default;

MeshRegistry &MeshRegistry::global() {
    static MeshRegistry registry;
    return registry;
}

Result<MeshHandle, std::string> MeshRegistry::add(const render::GeometryDesc &desc) {
    auto geometry = render::makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    auto id = state_->rows.add(std::move(geometry).unwrap());
    if (!id) {
        return Err(std::move(id).unwrap_err());
    }
    if (state_->references.size() <= id.unwrap().index) {
        state_->references.resize(id.unwrap().index + 1);
    }
    return Ok(MeshHandle(state_, id.unwrap()));
}

Result<Unit, std::string> MeshRegistry::set(const MeshHandle &mesh, const render::GeometryDesc &desc) {
    const ConstOptionRef<Row> row = find(mesh);
    if (!row) {
        return Err("Mesh handle is empty or names another registry's resource");
    }
    if (desc.usage != row->get().value.usage) {
        return Err("A mesh resource revision must keep the resource's usage");
    }
    auto geometry = render::makeGeometry(desc);
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return state_->rows.replace(mesh.id_, std::move(geometry).unwrap());
}

Result<Unit, std::string> MeshRegistry::write(const MeshHandle &mesh,
                                              std::shared_ptr<const geometry::SurfaceMesh> replacement) {
    const ConstOptionRef<Row> row = find(mesh);
    if (!row) {
        return Err("Mesh handle is empty or names another registry's resource");
    }
    auto geometry = render::writeGeometry(row->get().value, std::move(replacement));
    if (!geometry) {
        return Err(std::move(geometry).unwrap_err());
    }
    return state_->rows.overwrite(mesh.id_, std::move(geometry).unwrap());
}

ConstOptionRef<MeshRegistry::Row> MeshRegistry::find(const MeshHandle &mesh) const {
    if (mesh.state_ != state_) {
        return none;
    }
    return state_->rows.find(mesh.id_);
}

usize MeshRegistry::size() const { return state_->rows.size(); }

Result<Unit, std::string> MeshRegistry::validate() const {
    auto table = state_->rows.validate();
    if (!table) {
        return table;
    }
    std::vector<bool> live(state_->references.size(), false);
    for (const Row &row : state_->rows.rows()) {
        if (row.handle.index >= live.size()) {
            return Err("Mesh resource slot has no reference count");
        }
        live[row.handle.index] = true;
        auto geometry = render::validateGeometry(row.value);
        if (!geometry) {
            return Err("Mesh resource is invalid: " + geometry.unwrap_err());
        }
    }
    for (usize slot = 0; slot < live.size(); ++slot) {
        if (live[slot] != (state_->references[slot] != 0)) {
            return Err("Mesh resource slot " + std::to_string(slot) +
                       (live[slot] ? " is live without a handle" : " is referenced but dead"));
        }
    }
    return Ok(unit);
}

} // namespace vernon

vernon::usize std::hash<vernon::MeshHandle>::operator()(const vernon::MeshHandle &mesh) const {
    vernon::usize seed = 0;
    vernon::hashCombine(seed, mesh.state_.get());
    vernon::hashCombine(seed, mesh.id_.index);
    vernon::hashCombine(seed, mesh.id_.generation);
    return seed;
}
