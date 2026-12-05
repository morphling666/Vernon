#include "api/components.h"

#include "api/access.h"
#include "api/c_values.h"
#include "api/generated/vernon_engine_api_impl.h"
#include "api/scene_file.h"
#include "model/prefab_instance.h"
#include "model/procedural_mesh.h"
#include "physics/physics_components.h"
#include "scene/render_components.h"
#include "terrain/landscape_terrain.h"
#include "terrain/planet_terrain.h"
#include "utils/format.hpp"
#include "world/name.h"
#include "world/owned_by.h"
#include "world/schedule.h"
#include "world/transform_hierarchy.h"

#include <algorithm>
#include <cstring>
#include <functional>
#include <map>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

namespace vernon::api {
namespace {

using world::Entity;
using world::World;

/// A field of the component's schema Struct: a member of the component and of the Struct's C layout. An enum field
/// names its schema enum, whose members are the values it takes.
template <typename Row, typename Value, typename CRow, typename CValue> struct Fixed {
    std::string_view name;
    Value Row::*member;
    CValue CRow::*c_member;
    std::string_view enum_type{};
};

/// A field only the component has, which its own externs read and write and scene files save. A `Path` field is
/// saved relative to the scene file.
template <typename Row, typename Value, bool Path> struct Variable {
    std::string_view name;
    Value Row::*member;
};

template <typename Row, typename Value, typename CRow, typename CValue>
constexpr Fixed<Row, Value, CRow, CValue> fixed(std::string_view name, Value Row::*member, CValue CRow::*c_member,
                                                std::string_view enum_type = {}) {
    return {name, member, c_member, enum_type};
}

template <typename Row, typename Value>
constexpr Variable<Row, Value, false> variable(std::string_view name, Value Row::*member) {
    return {name, member};
}

template <typename Row>
constexpr Variable<Row, std::string, true> path(std::string_view name, std::string Row::*member) {
    return {name, member};
}

template <typename Field> struct IsFixed : std::false_type {};
template <typename Row, typename Value, typename CRow, typename CValue>
struct IsFixed<Fixed<Row, Value, CRow, CValue>> : std::true_type {};

template <typename Field> struct IsPath : std::false_type {};
template <typename Row, typename Value> struct IsPath<Variable<Row, Value, true>> : std::true_type {};

/// Each component the API names: its schema Struct, the C layout of the Struct, and its fields in schema order, the
/// Struct's fields first. A scene file saves a component as an object of these fields in this order.
template <typename Row> struct Schema;

template <> struct Schema<world::Name> {
    using C = VernonEngineName;
    static constexpr std::string_view name = "Name";
    static constexpr auto fields = std::make_tuple(variable("value", &world::Name::value));
};

template <> struct Schema<world::OwnedBy> {
    using C = VernonEngineOwnedBy;
    static constexpr std::string_view name = "OwnedBy";
    static constexpr auto fields = std::make_tuple(fixed("owner", &world::OwnedBy::owner, &C::owner));
};

template <> struct Schema<ParentFromLocal> {
    using C = VernonEngineParentFromLocal;
    static constexpr std::string_view name = "ParentFromLocal";
    static constexpr auto fields = std::make_tuple(fixed("parent", &ParentFromLocal::parent, &C::parent),
                                                   fixed("transform", &ParentFromLocal::transform, &C::transform));
};

template <> struct Schema<WorldFromLocal> {
    using C = VernonEngineWorldFromLocal;
    static constexpr std::string_view name = "WorldFromLocal";
    static constexpr auto fields = std::make_tuple(fixed("transform", &WorldFromLocal::transform, &C::transform));
};

template <> struct Schema<CameraLens> {
    using C = VernonEngineCameraLens;
    static constexpr std::string_view name = "CameraLens";
    static constexpr auto fields = std::make_tuple(fixed("vertical_fov", &CameraLens::vertical_fov, &C::vertical_fov),
                                                   fixed("z_near", &CameraLens::z_near, &C::z_near),
                                                   fixed("z_far", &CameraLens::z_far, &C::z_far));
};

template <> struct Schema<Sunlight> {
    using C = VernonEngineSunlight;
    static constexpr std::string_view name = "Sunlight";
    static constexpr auto fields = std::make_tuple(fixed("radiance", &Sunlight::radiance, &C::radiance));
};

template <> struct Schema<MeshRenderer> {
    using C = VernonEngineMeshRenderer;
    static constexpr std::string_view name = "MeshRenderer";
    static constexpr auto fields =
        std::make_tuple(fixed("mesh", &MeshRenderer::mesh, &C::mesh), variable("materials", &MeshRenderer::materials));
};

template <> struct Schema<ProceduralMesh> {
    using C = VernonEngineProceduralMesh;
    static constexpr std::string_view name = "ProceduralMesh";
    static constexpr auto fields = std::make_tuple(fixed("shape", &ProceduralMesh::shape, &C::shape, "MeshShape"),
                                                   variable("parameters", &ProceduralMesh::parameters));
};

template <> struct Schema<MeshInstances> {
    using C = VernonEngineMeshInstances;
    static constexpr std::string_view name = "MeshInstances";
    static constexpr auto fields = std::make_tuple(variable("transforms", &MeshInstances::transforms));
};

template <> struct Schema<world::TimeControl> {
    using C = VernonEngineTimeControl;
    static constexpr std::string_view name = "TimeControl";
    static constexpr auto fields = std::make_tuple(fixed("scale", &world::TimeControl::scale, &C::scale),
                                                   fixed("paused", &world::TimeControl::paused, &C::paused));
};

template <> struct Schema<PrefabInstance> {
    using C = VernonEnginePrefabInstance;
    static constexpr std::string_view name = "PrefabInstance";
    static constexpr auto fields =
        std::make_tuple(fixed("fixed_base", &PrefabInstance::fixed_base, &C::fixed_base),
                        variable("asset", &PrefabInstance::asset), path("path", &PrefabInstance::path));
};

template <> struct Schema<PlanetTerrain> {
    using C = VernonEnginePlanetTerrain;
    static constexpr std::string_view name = "PlanetTerrain";
    static constexpr auto fields =
        std::make_tuple(fixed("radius", &PlanetTerrain::radius, &C::radius),
                        fixed("lod_count", &PlanetTerrain::lod_count, &C::lod_count),
                        fixed("resolution_power", &PlanetTerrain::resolution_power, &C::resolution_power),
                        fixed("latitude", &PlanetTerrain::latitude, &C::latitude),
                        fixed("longitude", &PlanetTerrain::longitude, &C::longitude),
                        fixed("altitude", &PlanetTerrain::altitude, &C::altitude),
                        path("storage", &PlanetTerrain::storage), path("props", &PlanetTerrain::props));
};

template <> struct Schema<LandscapeTerrain> {
    using C = VernonEngineLandscape;
    static constexpr std::string_view name = "Landscape";
    static constexpr auto fields =
        std::make_tuple(fixed("length", &LandscapeTerrain::length, &C::length),
                        fixed("lod_count", &LandscapeTerrain::lod_count, &C::lod_count),
                        fixed("resolution_power", &LandscapeTerrain::resolution_power, &C::resolution_power),
                        path("storage", &LandscapeTerrain::storage), path("props", &LandscapeTerrain::props));
};

template <> struct Schema<physics::PhysicsSettings> {
    using C = VernonEnginePhysicsSettings;
    using Row = physics::PhysicsSettings;
    static constexpr std::string_view name = "PhysicsSettings";
    static constexpr auto fields = std::make_tuple(
        fixed("gravity", &Row::gravity, &C::gravity), fixed("still_speed", &Row::still_speed, &C::still_speed),
        fixed("still_spin", &Row::still_spin, &C::still_spin), fixed("rest_time", &Row::rest_time, &C::rest_time),
        fixed("deformable_step", &Row::deformable_step, &C::deformable_step),
        fixed("continuum_step", &Row::continuum_step, &C::continuum_step),
        fixed("continuum_spacing", &Row::continuum_spacing, &C::continuum_spacing),
        fixed("continuum_per_axis", &Row::continuum_per_axis, &C::continuum_per_axis));
};

template <typename Row, typename Visit> void forEachField(Visit &&visit) {
    std::apply([&visit](const auto &...fields) { (visit(fields), ...); }, Schema<Row>::fields);
}

template <typename Row> constexpr bool hasFixedFields() {
    return std::apply([](const auto &...fields) { return (IsFixed<std::decay_t<decltype(fields)>>::value || ...); },
                      Schema<Row>::fields);
}

/// How errors name the component: its world type name, or the schema's for a type without one.
template <typename Row> std::string label() {
    if constexpr (world::detail::HasTypeName<Row>::value) {
        return std::string(Row::type_name);
    } else {
        return std::string(Schema<Row>::name);
    }
}

template <typename Value, typename CValue> void fieldToC(const Value &value, CValue &out) {
    if constexpr (std::is_same_v<Value, Entity>) {
        out = impl::convert(value);
    } else if constexpr (std::is_same_v<Value, SpaceTransform>) {
        out = toC(value);
    } else if constexpr (std::is_enum_v<Value>) {
        out = static_cast<CValue>(value);
    } else if constexpr (std::is_array_v<CValue>) {
        toC(value, out);
    } else {
        out = value;
    }
}

template <typename Value, typename CValue>
Result<Unit, std::string> fieldFromC(const CValue &value, std::string_view enum_type, Value &out) {
    if constexpr (std::is_same_v<Value, Entity>) {
        out = impl::convert(value);
    } else if constexpr (std::is_same_v<Value, SpaceTransform>) {
        auto converted = fromC(value);
        if (!converted) {
            return Err(std::move(converted).unwrap_err());
        }
        out = std::move(converted).unwrap();
    } else if constexpr (std::is_enum_v<Value>) {
        const VhType *type = libraryType(enum_type);
        if (type == nullptr || !enumeratorName(*type, value)) {
            return Err(utils::format("{} is no {}", static_cast<i64>(value), enum_type));
        }
        out = static_cast<Value>(value);
    } else if constexpr (std::is_array_v<CValue>) {
        out = fromC(value);
    } else {
        out = value;
    }
    return Ok(unit);
}

template <typename Row> vh::Error missing(const World &world, Entity entity) {
    if (!world.alive(entity)) {
        return vh::fail(utils::format("{} is not alive", world::describe(entity)));
    }
    return vh::fail(utils::format("{} has no {}", world::describe(entity), label<Row>()));
}

template <typename Row> vh::Result<std::reference_wrapper<const Row>> readRow(const World &world, Entity entity) {
    if (auto allowed = world::checkRead(world, world::typeName<Row>()); !allowed) {
        return vh::fail(std::move(allowed).unwrap_err());
    }
    auto found = world.get<Row>(entity);
    if (!found) {
        return missing<Row>(world, entity);
    }
    return std::cref(found->get());
}

/// Applies `edit` to the entity's component, or to a default one it then gets; a failed edit changes nothing.
template <typename Row, typename Edit> vh::Status editRow(World &world, Entity entity, Edit &&edit) {
    if (auto allowed = world::checkWrite(world, world::typeName<Row>()); !allowed) {
        return vh::fail(std::move(allowed).unwrap_err());
    }
    auto existing = world.get<Row>(entity);
    Row row = existing ? existing->get() : Row{};
    vh::Status edited = edit(row);
    if (!edited.ok()) {
        return edited;
    }
    return toVh(world.set(entity, std::move(row)));
}

template <typename Row> vh::Status getFixed(const World &world, Entity entity, void *out) {
    auto row = readRow<Row>(world, entity);
    if (!row.ok()) {
        return std::move(row.error());
    }
    typename Schema<Row>::C result{};
    forEachField<Row>([&](const auto &field) {
        if constexpr (IsFixed<std::decay_t<decltype(field)>>::value) {
            fieldToC(row.value().get().*field.member, result.*field.c_member);
        }
    });
    std::memcpy(out, &result, sizeof(result));
    return {};
}

template <typename Row> vh::Status setFixed(World &world, Entity entity, const void *value) {
    typename Schema<Row>::C fields{};
    std::memcpy(&fields, value, sizeof(fields));
    return editRow<Row>(world, entity, [&fields](Row &row) {
        vh::Status status;
        forEachField<Row>([&](const auto &field) {
            if constexpr (IsFixed<std::decay_t<decltype(field)>>::value) {
                if (!status.ok()) {
                    return;
                }
                auto read = fieldFromC(fields.*field.c_member, field.enum_type, row.*field.member);
                if (!read) {
                    status = vh::fail(utils::format("value.{}: {}", field.name, read.unwrap_err()));
                }
            }
        });
        return status;
    });
}

template <typename Row> vh::Result<bool> hasRow(const World &world, Entity entity) {
    if (auto allowed = world::checkRead(world, world::typeName<Row>()); !allowed) {
        return vh::fail(std::move(allowed).unwrap_err());
    }
    return world.has<Row>(entity);
}

template <typename Row> vh::Status removeRow(World &world, Entity entity) {
    if (auto allowed = world::checkWrite(world, world::typeName<Row>()); !allowed) {
        return vh::fail(std::move(allowed).unwrap_err());
    }
    return toVh(world.remove<Row>(entity));
}

template <typename Row> void saveRow(SceneWriter &out, const World &world, Entity entity) {
    const Row &row = world.get<Row>(entity)->get();
    out.beginObject();
    forEachField<Row>([&](const auto &field) {
        out.field(field.name);
        if constexpr (IsPath<std::decay_t<decltype(field)>>::value) {
            writePath(out, row.*field.member);
        } else {
            writeValue(out, row.*field.member);
        }
    });
    out.end();
}

template <typename Row>
Result<Unit, std::string> loadRow(SceneReader &in, const nlohmann::json &value, World &world, Entity entity) {
    auto fields =
        std::apply([&](const auto &...field) { return in.expectFields(value, {field.name...}); }, Schema<Row>::fields);
    if (!fields) {
        return fields;
    }
    Row row{};
    Result<Unit, std::string> read = Ok(unit);
    forEachField<Row>([&](const auto &field) {
        if (!read) {
            return;
        }
        if constexpr (IsPath<std::decay_t<decltype(field)>>::value) {
            read = readPathField(in, value, field.name, row.*field.member);
        } else {
            read = readField(in, value, field.name, row.*field.member);
        }
    });
    if (!read) {
        return read;
    }
    return in.set(world, entity, std::move(row));
}

/// A component the generic externs reach. A component without Struct fields has no `get` or `set`; a derived one has
/// no `set` or `remove`, and scene files do not save it.
struct Registered {
    std::string_view schema;
    std::string type;
    bool derived;
    vh::Status (*get)(const World &, Entity, void *);
    vh::Status (*set)(World &, Entity, const void *);
    vh::Result<bool> (*has)(const World &, Entity);
    vh::Status (*remove)(World &, Entity);
    Option<SceneComponent> scene;
};

template <typename Row> Registered registered() {
    Registered entry{Schema<Row>::name,
                     world::typeName<Row>(),
                     world::is_derived_v<Row>,
                     nullptr,
                     nullptr,
                     &hasRow<Row>,
                     nullptr,
                     none};
    if constexpr (hasFixedFields<Row>()) {
        entry.get = &getFixed<Row>;
    }
    if constexpr (!world::is_derived_v<Row>) {
        if constexpr (hasFixedFields<Row>()) {
            entry.set = &setFixed<Row>;
        }
        entry.remove = &removeRow<Row>;
        entry.scene = SceneComponent{
            Row::type_name, [](const World &world, Entity entity) { return world.has<Row>(entity); }, &saveRow<Row>,
            &loadRow<Row>,  [](World &world, Entity entity) { return world.remove<Row>(entity); },
        };
    }
    return entry;
}

/// In schema order, which scene files save components in.
const std::vector<Registered> &registry() {
    static const std::vector<Registered> components{
        registered<world::Name>(),      registered<world::OwnedBy>(),
        registered<ParentFromLocal>(),  registered<WorldFromLocal>(),
        registered<CameraLens>(),       registered<Sunlight>(),
        registered<MeshRenderer>(),     registered<ProceduralMesh>(),
        registered<MeshInstances>(),    registered<world::TimeControl>(),
        registered<PrefabInstance>(),   registered<PlanetTerrain>(),
        registered<LandscapeTerrain>(), registered<physics::PhysicsSettings>(),
    };
    return components;
}

/// The component a generic call's descriptor names: a schema Struct of the engine's layout.
const Registered *lookup(const VhType &type) {
    if (type.name == nullptr) {
        return nullptr;
    }
    for (const Registered &entry : registry()) {
        if (entry.schema == type.name) {
            const VhType *own = libraryType(entry.schema);
            return own != nullptr && own->layout_hash == type.layout_hash ? &entry : nullptr;
        }
    }
    return nullptr;
}

vh::Error notComponent(const VhType &type, std::string_view verb) {
    return vh::fail(utils::format("type: {} of {} bytes is no component to {}", type.name == nullptr ? "" : type.name,
                                  type.size, verb));
}

template <typename Row, typename Value>
vh::Result<Value> readVariable(const World &world, Entity entity, Value Row::*member) {
    auto row = readRow<Row>(world, entity);
    if (!row.ok()) {
        return std::move(row.error());
    }
    return row.value().get().*member;
}

template <typename Row, typename Value>
vh::Status writeVariable(World &world, Entity entity, Value Row::*member, Value value) {
    return editRow<Row>(world, entity, [&](Row &row) {
        row.*member = std::move(value);
        return vh::Status{};
    });
}

/// `visit` of the world `access` reaches, or why it reaches none here.
template <typename Visit>
auto reach(VernonEngineAccess access, Visit &&visit) -> decltype(visit(std::declval<World &>())) {
    auto world = accessedWorld(access);
    if (!world.ok()) {
        return std::move(world.error());
    }
    return visit(world.value().get());
}

template <typename Row, typename Value>
vh::Result<Value> readVariable(VernonEngineAccess access, Entity entity, Value Row::*member) {
    return reach(access, [&](const World &world) { return readVariable(world, entity, member); });
}

template <typename Row, typename Value>
vh::Status writeVariable(VernonEngineAccess access, Entity entity, Value Row::*member, Value value) {
    return reach(access, [&](World &world) { return writeVariable(world, entity, member, std::move(value)); });
}

} // namespace

Option<BoundComponent> boundComponent(std::string_view name) {
    for (const Registered &entry : registry()) {
        if (entry.schema == name) {
            return BoundComponent{entry.type, entry.derived};
        }
    }
    return none;
}

std::vector<std::string_view> componentSchemas() {
    std::vector<std::string_view> names;
    for (const Registered &entry : registry()) {
        names.push_back(entry.schema);
    }
    return names;
}

Result<Unit, std::string> declareComponents(world::SystemDeclaration &declaration,
                                            const std::vector<std::string> &reads,
                                            const std::vector<std::string> &writes) {
    const auto declareRead = [&declaration](const std::string &type) {
        if (std::find(declaration.reads.begin(), declaration.reads.end(), type) == declaration.reads.end()) {
            declaration.reads.push_back(type);
        }
    };
    for (const std::string &name : writes) {
        const auto bound = boundComponent(name);
        if (!bound) {
            return Err(declaration.name + " writes " + name + ", which no component of the API is named");
        }
        if (bound->derived) {
            return Err(declaration.name + " writes " + name + ", which only the derivation deriving it writes");
        }
        if (std::find(declaration.writes.begin(), declaration.writes.end(), bound->type) == declaration.writes.end()) {
            declaration.writes.push_back(bound->type);
        }
        declareRead(bound->type);
    }
    for (const std::string &name : reads) {
        const auto bound = boundComponent(name);
        if (!bound) {
            return Err(declaration.name + " reads " + name + ", which no component of the API is named");
        }
        if (std::find(declaration.reads.begin(), declaration.reads.end(), bound->type) != declaration.reads.end()) {
            continue;
        }
        declaration.reads.push_back(bound->type);
        if (bound->derived) {
            declaration.derived.push_back(bound->type);
        }
    }
    return Ok(unit);
}

const std::vector<SceneComponent> &sceneComponents() {
    static const std::vector<SceneComponent> components = [] {
        std::vector<SceneComponent> saved;
        for (const Registered &entry : registry()) {
            if (entry.scene) {
                saved.push_back(*entry.scene);
            }
        }
        return saved;
    }();
    return components;
}

namespace impl {

vh::Status access_get(VernonEngineAccess access, Entity entity, const VhType &type, void *out) {
    const Registered *entry = lookup(type);
    if (entry == nullptr || entry->get == nullptr) {
        return notComponent(type, "get");
    }
    return reach(access, [&](const World &world) { return entry->get(world, entity, out); });
}

vh::Status access_set(VernonEngineAccess access, Entity entity, const VhType &type, const void *value) {
    const Registered *entry = lookup(type);
    if (entry == nullptr || entry->set == nullptr) {
        return notComponent(type, "set");
    }
    return reach(access, [&](World &world) { return entry->set(world, entity, value); });
}

vh::Result<bool> access_has(VernonEngineAccess access, Entity entity, const VhType &type) {
    const Registered *entry = lookup(type);
    if (entry == nullptr) {
        return notComponent(type, "query");
    }
    return reach(access, [&](const World &world) { return entry->has(world, entity); });
}

vh::Result<std::vector<Entity>> access_entities(VernonEngineAccess access, const VhType &type) {
    const Registered *entry = lookup(type);
    if (entry == nullptr) {
        return notComponent(type, "query");
    }
    return reach(access, [&](const World &world) -> vh::Result<std::vector<Entity>> {
        std::vector<Entity> found;
        for (const Entity entity : world.entities()) {
            auto has = entry->has(world, entity);
            if (!has.ok()) {
                return std::move(has.error());
            }
            if (has.value()) {
                found.push_back(entity);
            }
        }
        return found;
    });
}

vh::Status access_remove(VernonEngineAccess access, Entity entity, const VhType &type) {
    const Registered *entry = lookup(type);
    if (entry == nullptr || entry->remove == nullptr) {
        return notComponent(type, "remove");
    }
    return reach(access, [&](World &world) { return entry->remove(world, entity); });
}

vh::Result<bool> access_alive(VernonEngineAccess access, Entity entity) {
    return reach(access, [&](const World &world) -> vh::Result<bool> { return world.alive(entity); });
}

vh::Result<u64> access_id(VernonEngineAccess access, Entity entity) {
    return reach(access, [&](const World &world) -> vh::Result<u64> {
        const Option<world::StableId> id = world.id(entity);
        if (!id) {
            return vh::fail(utils::format("entity: {} is not alive", world::describe(entity)));
        }
        return static_cast<u64>(*id);
    });
}

vh::Result<Entity> access_find(VernonEngineAccess access, u64 id) {
    return reach(access, [&](const World &world) -> vh::Result<Entity> { return world.find(id).value_or(Entity{}); });
}

vh::Result<std::string> name_get_value(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &world::Name::value);
}

vh::Status name_set_value(VernonEngineAccess access, Entity entity, std::string_view value) {
    return writeVariable(access, entity, &world::Name::value, std::string(value));
}

vh::Result<std::vector<vh::Entry<u32, Entity>>> mesh_renderer_get_materials(VernonEngineAccess access, Entity entity) {
    auto materials = readVariable(access, entity, &MeshRenderer::materials);
    if (!materials.ok()) {
        return std::move(materials.error());
    }
    std::vector<vh::Entry<u32, Entity>> entries;
    for (const auto &[slot, material] : materials.value()) {
        entries.push_back({slot, material});
    }
    return entries;
}

vh::Status mesh_renderer_set_materials(VernonEngineAccess access, Entity entity,
                                       vh::Span<vh::Entry<u32, Entity>> materials) {
    std::map<u32, Entity> slots;
    for (usize index = 0; index < materials.size(); ++index) {
        if (!slots.emplace(materials[index].key, materials[index].value).second) {
            return vh::fail(utils::format("materials: entry {} repeats key {}", index, materials[index].key));
        }
    }
    return writeVariable(access, entity, &MeshRenderer::materials, std::move(slots));
}

vh::Result<std::vector<f32>> procedural_mesh_get_parameters(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &ProceduralMesh::parameters);
}

vh::Status procedural_mesh_set_parameters(VernonEngineAccess access, Entity entity, vh::Span<f32> parameters) {
    return writeVariable(access, entity, &ProceduralMesh::parameters,
                         std::vector<f32>(parameters.begin(), parameters.end()));
}

vh::Result<std::vector<VernonEngineTransform>> mesh_instances_get_transforms(VernonEngineAccess access, Entity entity) {
    auto transforms = readVariable(access, entity, &MeshInstances::transforms);
    if (!transforms.ok()) {
        return std::move(transforms.error());
    }
    std::vector<VernonEngineTransform> result;
    result.reserve(transforms.value().size());
    for (const SpaceTransform &transform : transforms.value()) {
        result.push_back(toC(transform));
    }
    return result;
}

vh::Status mesh_instances_set_transforms(VernonEngineAccess access, Entity entity,
                                         vh::Span<VernonEngineTransform> transforms) {
    std::vector<SpaceTransform> values;
    values.reserve(transforms.size());
    for (usize index = 0; index < transforms.size(); ++index) {
        auto value = fromC(transforms[index]);
        if (!value) {
            return vh::fail(utils::format("transforms: element {}: {}", index, value.unwrap_err()));
        }
        values.push_back(std::move(value).unwrap());
    }
    return writeVariable(access, entity, &MeshInstances::transforms, std::move(values));
}

vh::Result<std::string> prefab_instance_get_asset(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &PrefabInstance::asset);
}

vh::Status prefab_instance_set_asset(VernonEngineAccess access, Entity entity, std::string_view asset) {
    return writeVariable(access, entity, &PrefabInstance::asset, std::string(asset));
}

vh::Result<std::string> prefab_instance_get_path(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &PrefabInstance::path);
}

vh::Status prefab_instance_set_path(VernonEngineAccess access, Entity entity, std::string_view path) {
    return writeVariable(access, entity, &PrefabInstance::path, std::string(path));
}

vh::Result<std::string> planet_terrain_get_storage(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &PlanetTerrain::storage);
}

vh::Status planet_terrain_set_storage(VernonEngineAccess access, Entity entity, std::string_view storage) {
    return writeVariable(access, entity, &PlanetTerrain::storage, std::string(storage));
}

vh::Result<std::string> planet_terrain_get_props(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &PlanetTerrain::props);
}

vh::Status planet_terrain_set_props(VernonEngineAccess access, Entity entity, std::string_view props) {
    return writeVariable(access, entity, &PlanetTerrain::props, std::string(props));
}

vh::Result<std::string> landscape_get_storage(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &LandscapeTerrain::storage);
}

vh::Status landscape_set_storage(VernonEngineAccess access, Entity entity, std::string_view storage) {
    return writeVariable(access, entity, &LandscapeTerrain::storage, std::string(storage));
}

vh::Result<std::string> landscape_get_props(VernonEngineAccess access, Entity entity) {
    return readVariable(access, entity, &LandscapeTerrain::props);
}

vh::Status landscape_set_props(VernonEngineAccess access, Entity entity, std::string_view props) {
    return writeVariable(access, entity, &LandscapeTerrain::props, std::string(props));
}

} // namespace impl
} // namespace vernon::api
