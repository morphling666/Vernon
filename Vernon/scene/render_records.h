#ifndef VERNON_SCENE_RENDER_RECORDS_H
#define VERNON_SCENE_RENDER_RECORDS_H

#include "scene/render_components.h"
#include "world/trait.h"

#include <string>

namespace vernon {

/// A mesh record, an entity with a `MeshResource`. Its writers keep the geometry what `render::makeGeometry` makes.
class Mesh : public world::Trait<Mesh, world::Reads<MeshResource>> {
public:
    using Trait::Trait;

    /// A record named `name` holding `geometry`, owned by `owner` (`world::OwnedBy`) when one is given, which must be
    /// alive.
    static Result<Mesh, std::string> spawn(world::World &world, std::string name, world::Entity owner,
                                           render::Geometry geometry);

    const render::Geometry &geometry() const { return get<MeshResource>().geometry; }
    /// Replaces the geometry, topology included; the usage must stay.
    Result<Unit, std::string> set(render::Geometry geometry) const;
    /// Replaces the input of a Dynamic geometry with one its kind writes in place (`render::writeGeometry`), such as a
    /// mesh of the same topology.
    Result<Unit, std::string> write(std::shared_ptr<const render::GeometryInput> input) const;
};

/// A material record, an entity with a `MaterialResource`.
class Material : public world::Trait<Material, world::Reads<MaterialResource>> {
public:
    using Trait::Trait;

    /// A record named `name` holding `instance`, which must not be null, owned by `owner` when one is given.
    static Result<Material, std::string> spawn(world::World &world, std::string name, world::Entity owner,
                                               MaterialRef instance);

    const MaterialRef &instance() const { return get<MaterialResource>().instance; }
    Result<Unit, std::string> set(MaterialRef instance) const;
};

} // namespace vernon

#endif
