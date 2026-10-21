#ifndef VERNON_SCENE_MESH_REGISTRY_H
#define VERNON_SCENE_MESH_REGISTRY_H

#include "render/scene/generational_table.h"
#include "render/scene/geometry_table.h"

#include <memory>
#include <string>

namespace vernon {

struct MeshTag {};
using MeshId = render::TableHandle<MeshTag>;
/// A mesh resource is the geometry it draws as; its sections name their material slots, and the mesh's
/// `material_slot_names` name those.
using MeshRow = render::GenerationalTable<MeshTag, render::Geometry>::Row;

namespace detail {
struct MeshRegistryState;
}

/// A counted reference to a mesh resource: the resource lives while any handle to it does, so a consumer mirroring it
/// keeps it alive by holding a copy. Empty when default-constructed or moved from.
class MeshHandle {
public:
    MeshHandle() = default;
    MeshHandle(const MeshHandle &other);
    MeshHandle(MeshHandle &&other) noexcept;
    MeshHandle &operator=(const MeshHandle &other);
    MeshHandle &operator=(MeshHandle &&other) noexcept;
    ~MeshHandle();

    bool valid() const { return state_ != nullptr; }
    MeshId id() const { return id_; }
    /// The resource's row, none for an empty handle. The reference lasts until its registry next changes.
    ConstOptionRef<MeshRow> row() const;

    friend bool operator==(const MeshHandle &left, const MeshHandle &right) {
        return left.state_ == right.state_ && left.id_ == right.id_;
    }
    friend bool operator!=(const MeshHandle &left, const MeshHandle &right) { return !(left == right); }

private:
    friend class MeshRegistry;
    friend struct std::hash<MeshHandle>;
    MeshHandle(std::shared_ptr<detail::MeshRegistryState> state, MeshId id);
    void release();

    std::shared_ptr<detail::MeshRegistryState> state_;
    MeshId id_;
};

/// Mesh resources behind counted `MeshHandle`s, whether loaded or built at runtime. Each `set` is a new immutable
/// revision; a Dynamic resource also takes `write`, which replaces its mesh in place with the same topology. Handles
/// share the registry's state, so they may outlive the registry object. Not thread-safe: handles are copied and
/// dropped on the thread that uses the registry.
class MeshRegistry {
public:
    using Row = MeshRow;

    MeshRegistry();
    MeshRegistry(const MeshRegistry &) = delete;
    MeshRegistry &operator=(const MeshRegistry &) = delete;
    ~MeshRegistry();

    /// The registry of the meshes scene components draw, created on first use.
    static MeshRegistry &global();

    Result<MeshHandle, std::string> add(const render::GeometryDesc &desc);
    /// A new revision, topology included; the usage must stay.
    Result<Unit, std::string> set(const MeshHandle &mesh, const render::GeometryDesc &desc);
    /// Replaces a Dynamic resource's mesh with one of the same topology (`render::writeGeometry`).
    Result<Unit, std::string> write(const MeshHandle &mesh, std::shared_ptr<const geometry::SurfaceMesh> replacement);

    /// None for a handle of another registry or an empty one.
    ConstOptionRef<Row> find(const MeshHandle &mesh) const;
    usize size() const;

    /// Checks every resource and that exactly the live ones are referenced.
    Result<Unit, std::string> validate() const;

private:
    std::shared_ptr<detail::MeshRegistryState> state_;
};

} // namespace vernon

template <> struct std::hash<vernon::MeshHandle> {
    vernon::usize operator()(const vernon::MeshHandle &mesh) const;
};

#endif
