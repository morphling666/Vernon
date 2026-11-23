#include "api/scene_file.h"

#include "api/c_values.h"
#include "api/prefab_instance.h"
#include "model/procedural_mesh.h"
#include "scene/render_components.h"
#include "utils/format.hpp"
#include "world/owned_by.h"
#include "world/transform_hierarchy.h"
#include "world/transient.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_set>

namespace vernon::api {
namespace {

constexpr std::string_view scene_format = "vernon.scene";
constexpr u64 scene_version = 1;

template <typename T> std::string token(T value) {
    std::array<char, 32> buffer{};
    const auto written = std::to_chars(buffer.data(), buffer.data() + buffer.size(), value);
    return std::string(buffer.data(), written.ptr);
}

template <typename Vector> void writeInline(SceneWriter &out, const Vector &value) {
    out.beginArray(true);
    for (Eigen::Index index = 0; index < value.size(); ++index) {
        writeValue(out, value[index]);
    }
    out.end();
}

template <typename Float> void writeFloat(SceneWriter &out, Float value) {
    if (!std::isfinite(value)) {
        out.fail(utils::format("{} is not finite", value));
        out.literal("0");
        return;
    }
    out.literal(token(value));
}

template <typename Integer>
Result<Unit, std::string> readInteger(SceneReader &in, const nlohmann::json &value, Integer &out) {
    bool fits = false;
    if (value.is_number_unsigned()) {
        fits = value.get<u64>() <= static_cast<u64>(std::numeric_limits<Integer>::max());
    } else if (value.is_number_integer()) {
        const i64 number = value.get<i64>();
        fits =
            std::numeric_limits<Integer>::is_signed && number >= static_cast<i64>(std::numeric_limits<Integer>::min());
    } else {
        return Err(in.error("expected an integer"));
    }
    if (!fits) {
        return Err(in.error(utils::format("{} is out of range", value.dump())));
    }
    out = value.get<Integer>();
    return Ok(unit);
}

template <typename Vector>
Result<Unit, std::string> readInline(SceneReader &in, const nlohmann::json &value, Vector &out) {
    if (!value.is_array() || value.size() != static_cast<usize>(out.size())) {
        return Err(in.error(utils::format("expected an array of {} numbers", out.size())));
    }
    for (Eigen::Index index = 0; index < out.size(); ++index) {
        in.push("[" + std::to_string(index) + "]");
        auto read = readValue(in, value[static_cast<usize>(index)], out[index]);
        if (!read) {
            return read;
        }
        in.pop();
    }
    return Ok(unit);
}

const SceneComponent *findComponent(std::string_view type_name) {
    for (const SceneComponent &component : sceneComponents()) {
        if (component.type_name == type_name) {
            return &component;
        }
    }
    return nullptr;
}

} // namespace

void JsonWriter::separate() {
    if (after_key_) {
        after_key_ = false;
        return;
    }
    if (frames_.empty()) {
        return;
    }
    Frame &frame = frames_.back();
    if (!frame.empty) {
        text_ += frame.inline_elements ? ", " : ",";
    }
    if (!frame.inline_elements) {
        text_ += '\n';
        text_.append(2 * frames_.size(), ' ');
    }
    frame.empty = false;
}

void JsonWriter::beginObject() {
    separate();
    text_ += '{';
    const bool inline_elements = !frames_.empty() && frames_.back().inline_elements;
    frames_.push_back(Frame{'}', inline_elements});
}

void JsonWriter::beginArray(bool inline_elements) {
    separate();
    text_ += '[';
    inline_elements = inline_elements || (!frames_.empty() && frames_.back().inline_elements);
    frames_.push_back(Frame{']', inline_elements});
}

void JsonWriter::end() {
    const Frame frame = frames_.back();
    frames_.pop_back();
    if (!frame.empty && !frame.inline_elements) {
        text_ += '\n';
        text_.append(2 * frames_.size(), ' ');
    }
    text_ += frame.closer;
}

void JsonWriter::key(std::string_view name) {
    string(name);
    text_ += ": ";
    after_key_ = true;
}

void JsonWriter::literal(std::string_view token) {
    separate();
    text_ += token;
}

void JsonWriter::string(std::string_view text) {
    separate();
    text_ += '"';
    for (const char c : text) {
        switch (c) {
        case '"':
            text_ += "\\\"";
            break;
        case '\\':
            text_ += "\\\\";
            break;
        case '\n':
            text_ += "\\n";
            break;
        case '\r':
            text_ += "\\r";
            break;
        case '\t':
            text_ += "\\t";
            break;
        default:
            if (static_cast<unsigned char>(c) < 0x20) {
                constexpr std::string_view hex = "0123456789abcdef";
                text_ += "\\u00";
                text_ += hex[static_cast<unsigned char>(c) >> 4];
                text_ += hex[static_cast<unsigned char>(c) & 0xF];
            } else {
                text_ += c;
            }
        }
    }
    text_ += '"';
}

std::string JsonWriter::finish() {
    text_ += '\n';
    return std::move(text_);
}

void SceneWriter::beginObject() {
    json_.beginObject();
    path_.emplace_back();
}

void SceneWriter::beginArray(bool inline_elements) {
    json_.beginArray(inline_elements);
    path_.emplace_back();
}

void SceneWriter::end() {
    json_.end();
    path_.pop_back();
}

void SceneWriter::field(std::string_view name) {
    json_.key(name);
    path_.back() = (path_.size() == component_depth_ ? "" : ".") + std::string(name);
}

void SceneWriter::element(usize index) { path_.back() = "[" + std::to_string(index) + "]"; }

void SceneWriter::beginComponents(world::StableId entity) {
    entity_ = entity;
    component_depth_ = path_.size();
}

world::StableId SceneWriter::idOf(world::Entity target) {
    if (!target.valid()) {
        return 0;
    }
    const auto found = saved_.find(target);
    if (found != saved_.end()) {
        return found->second;
    }
    const Option<world::StableId> id = world_.id(target);
    fail(id ? utils::format("refers to entity {}, which is not saved", *id)
            : utils::format("refers to {}, which is not alive", world::describe(target)));
    return 0;
}

void SceneWriter::fail(std::string_view why) {
    if (error_) {
        return;
    }
    std::string path;
    for (usize index = component_depth_ == 0 ? 0 : component_depth_ - 1; index < path_.size(); ++index) {
        path += path_[index];
    }
    error_ = utils::format("entity {}: {}: {}", entity_, path, why);
}

std::string SceneReader::error(std::string_view why) const {
    std::string path;
    for (const std::string &label : path_) {
        path += label;
    }
    if (entity_ == 0) {
        return path.empty() ? std::string(why) : utils::format("{}: {}", path, why);
    }
    return path.empty() ? utils::format("entity {}: {}", entity_, why)
                        : utils::format("entity {}: {}: {}", entity_, path, why);
}

Result<Unit, std::string> SceneReader::expectFields(const nlohmann::json &value,
                                                    std::initializer_list<std::string_view> names) {
    if (!value.is_object()) {
        return Err(error("expected an object"));
    }
    for (const auto &item : value.items()) {
        if (std::find(names.begin(), names.end(), item.key()) == names.end()) {
            return Err(error(utils::format("unknown field \"{}\"", item.key())));
        }
    }
    for (const std::string_view name : names) {
        if (!value.contains(std::string(name))) {
            return Err(error(utils::format("missing field \"{}\"", name)));
        }
    }
    return Ok(unit);
}

Result<world::Entity, std::string> SceneReader::entity(world::StableId id) {
    if (id == 0) {
        return Ok(world::Entity{});
    }
    const auto found = loaded_.find(id);
    if (found == loaded_.end()) {
        unresolved_ = true;
        return Err(error(utils::format("refers to entity {}, which the file does not hold", id)));
    }
    return Ok(found->second);
}

void writeValue(SceneWriter &out, bool value) { out.literal(value ? "true" : "false"); }
void writeValue(SceneWriter &out, i32 value) { out.literal(token(value)); }
void writeValue(SceneWriter &out, u32 value) { out.literal(token(value)); }
void writeValue(SceneWriter &out, i64 value) { out.literal(token(value)); }
void writeValue(SceneWriter &out, u64 value) { out.literal(token(value)); }
void writeValue(SceneWriter &out, f32 value) { writeFloat(out, value); }
void writeValue(SceneWriter &out, f64 value) { writeFloat(out, value); }
void writeValue(SceneWriter &out, const std::string &value) { out.string(value); }

void writePath(SceneWriter &out, const std::string &path) {
    if (path.empty() || out.directory().empty()) {
        out.string(path);
        return;
    }
    std::error_code error;
    const std::filesystem::path relative = std::filesystem::relative(path, out.directory(), error);
    out.string(
        (error || relative.empty() ? std::filesystem::absolute(path).lexically_normal() : relative).generic_string());
}
void writeValue(SceneWriter &out, const Eigen::Vector3f &value) { writeInline(out, value); }
void writeValue(SceneWriter &out, const Eigen::Vector3d &value) { writeInline(out, value); }

void writeValue(SceneWriter &out, const Eigen::Matrix3d &value) {
    out.beginArray(true);
    for (Eigen::Index row = 0; row < 3; ++row) {
        writeInline(out, Eigen::Vector3d(value.row(row).transpose()));
    }
    out.end();
}

void writeValue(SceneWriter &out, world::Entity value) { out.literal(token(out.idOf(value))); }

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, bool &out) {
    if (!value.is_boolean()) {
        return Err(in.error("expected true or false"));
    }
    out = value.get<bool>();
    return Ok(unit);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, i32 &out) {
    return readInteger(in, value, out);
}
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, u32 &out) {
    return readInteger(in, value, out);
}
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, i64 &out) {
    return readInteger(in, value, out);
}
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, u64 &out) {
    return readInteger(in, value, out);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, f32 &out) {
    f64 number = 0.0;
    auto read = readValue(in, value, number);
    if (!read) {
        return read;
    }
    if (std::abs(number) > static_cast<f64>(std::numeric_limits<f32>::max())) {
        return Err(in.error(utils::format("{} is out of range", value.dump())));
    }
    out = static_cast<f32>(number);
    return Ok(unit);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, f64 &out) {
    if (!value.is_number()) {
        return Err(in.error("expected a number"));
    }
    out = value.get<f64>();
    return Ok(unit);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, std::string &out) {
    if (!value.is_string()) {
        return Err(in.error("expected a string"));
    }
    out = value.get<std::string>();
    return Ok(unit);
}

Result<Unit, std::string> readPathField(SceneReader &in, const nlohmann::json &object, std::string_view name,
                                        std::string &out) {
    auto read = readField(in, object, name, out);
    if (read && !out.empty() && !in.directory().empty() && std::filesystem::path(out).is_relative()) {
        out = (in.directory() / out).lexically_normal().generic_string();
    }
    return read;
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Vector3f &out) {
    return readInline(in, value, out);
}
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Vector3d &out) {
    return readInline(in, value, out);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Matrix3d &out) {
    if (!value.is_array() || value.size() != 3) {
        return Err(in.error("expected an array of 3 rows"));
    }
    for (usize row = 0; row < 3; ++row) {
        in.push("[" + std::to_string(row) + "]");
        Eigen::Vector3d values;
        auto read = readInline(in, value[row], values);
        if (!read) {
            return read;
        }
        in.pop();
        out.row(static_cast<Eigen::Index>(row)) = values.transpose();
    }
    return Ok(unit);
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, world::Entity &out) {
    u64 id = 0;
    auto read = readValue(in, value, id);
    if (!read) {
        return read;
    }
    auto entity = in.entity(id);
    if (!entity) {
        return Err(std::move(entity).unwrap_err());
    }
    out = entity.unwrap();
    return Ok(unit);
}

namespace {

void writeEnum(SceneWriter &out, std::string_view type_name, i64 value) {
    const VhType *type = libraryType(type_name);
    const Option<std::string_view> name = type == nullptr ? none : enumeratorName(*type, value);
    if (!name) {
        out.fail(utils::format("{} is no {}", value, type_name));
        return;
    }
    out.string(*name);
}

Result<i64, std::string> readEnum(SceneReader &in, const nlohmann::json &value, std::string_view type_name) {
    const VhType *type = libraryType(type_name);
    if (type == nullptr) {
        return Err(in.error(utils::format("the API has no enum {}", type_name)));
    }
    if (value.is_string()) {
        if (auto member = enumeratorValue(*type, value.get_ref<const std::string &>())) {
            return Ok(*member);
        }
    }
    std::string names;
    for (u32 index = 0; index < type->enumerator_count; ++index) {
        names += utils::format("{}\"{}\"", index == 0 ? "" : ", ", type->enumerators[index].name);
    }
    return Err(in.error("expected one of " + names));
}

} // namespace

void writeValue(SceneWriter &out, const SpaceTransform &value) {
    const VernonEngineTransform fields = toC(value);
    out.beginObject();
    out.field("kind");
    writeEnum(out, "TransformKind", fields.kind);
    out.field("rotation");
    writeValue(out, fromC(fields.rotation));
    out.field("uniform_scale");
    writeValue(out, fields.uniform_scale);
    out.field("scale");
    writeValue(out, fromC(fields.scale));
    out.field("linear");
    writeValue(out, fromC(fields.linear));
    out.field("translation");
    writeValue(out, fromC(fields.translation));
    out.end();
}

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, SpaceTransform &out) {
    auto checked = in.expectFields(value, {"kind", "rotation", "uniform_scale", "scale", "linear", "translation"});
    if (!checked) {
        return checked;
    }
    VernonEngineTransform fields{};
    in.push(".kind");
    auto kind = readEnum(in, value.at("kind"), "TransformKind");
    if (!kind) {
        return Err(std::move(kind).unwrap_err());
    }
    in.pop();
    fields.kind = static_cast<VernonEngineTransformKind>(kind.unwrap());
    Eigen::Matrix3d rotation;
    Eigen::Vector3d scale;
    Eigen::Matrix3d linear;
    Eigen::Vector3d translation;
    Result<Unit, std::string> read = readField(in, value, "rotation", rotation);
    read = read.and_then([&](Unit) { return readField(in, value, "uniform_scale", fields.uniform_scale); });
    read = read.and_then([&](Unit) { return readField(in, value, "scale", scale); });
    read = read.and_then([&](Unit) { return readField(in, value, "linear", linear); });
    read = read.and_then([&](Unit) { return readField(in, value, "translation", translation); });
    if (!read) {
        return read;
    }
    toC(rotation, fields.rotation);
    toC(scale, fields.scale);
    toC(linear, fields.linear);
    toC(translation, fields.translation);
    auto converted = fromC(fields);
    if (!converted) {
        return Err(in.error(converted.unwrap_err()));
    }
    out = std::move(converted).unwrap();
    return Ok(unit);
}

void writeValue(SceneWriter &out, MeshShape value) { writeEnum(out, "MeshShape", static_cast<i64>(value)); }

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, MeshShape &out) {
    return readEnum(in, value, "MeshShape").map([&out](i64 member) {
        out = static_cast<MeshShape>(member);
        return unit;
    });
}

namespace {

// Whether the entity or an entity owning it is tagged `Transient`.
bool transient(const world::World &world, world::Entity entity) {
    while (entity.valid()) {
        if (world.has<world::Transient>(entity)) {
            return true;
        }
        auto owned = world.get<world::OwnedBy>(entity);
        entity = owned ? owned->get().owner : world::Entity{};
    }
    return false;
}
// The parts of each instance in `world`, by path.
std::unordered_map<world::Entity, std::map<std::string, world::Entity>> partsByInstance(const world::World &world) {
    std::unordered_map<world::Entity, std::map<std::string, world::Entity>> parts;
    for (const world::Entity entity : world.entities()) {
        if (auto part = world.get<PrefabPart>(entity)) {
            parts[part->get().instance].emplace(part->get().path, entity);
        }
    }
    return parts;
}

// The text of `entity`'s `component`; none when it refers to an entity `ids` lacks.
Option<std::string> componentText(const world::World &world,
                                  const std::unordered_map<world::Entity, world::StableId> &ids,
                                  const SceneComponent &component, world::Entity entity) {
    SceneWriter out(world, ids);
    out.beginObject();
    out.field(component.type_name);
    component.save(out, world, entity);
    out.end();
    if (out.error()) {
        return none;
    }
    return out.finish();
}

// A part as the instance holds it: destroyed, or with the components that differ from a fresh spawn's, each written
// or, when the fresh part has it and this one not, removed.
struct PartEdit {
    std::string path;
    world::StableId id{0};
    world::Entity part;
    bool destroyed{false};
    std::vector<std::pair<const SceneComponent *, bool>> components;
};

Result<std::vector<PartEdit>, std::string> partEdits(const world::World &world,
                                                     const std::unordered_map<world::Entity, world::StableId> &ids,
                                                     world::Entity instance,
                                                     const std::map<std::string, world::Entity> &parts) {
    const world::StableId id = *world.id(instance);
    world::World fresh_world;
    fresh_world.addDerivation<TransformHierarchy>();
    const world::Entity fresh = fresh_world.create(id).expect("an empty world has every id unused");
    // Simulated parts leave the instance for world space where spawning finds them, so the fresh instance sits where
    // this one does.
    if (auto pose = world.get<WorldFromLocal>(instance)) {
        fresh_world.set(fresh, ParentFromLocal{world::Entity{}, pose->get().transform}).expect("fresh is alive");
    }
    fresh_world.set(fresh, world.get<PrefabInstance>(instance)->get()).expect("fresh is alive");
    auto spawned = spawnInstance(fresh_world, fresh);
    if (!spawned) {
        return Err(utils::format("entity {}: cannot spawn its prefab to compare its parts with: {}", id,
                                 spawned.unwrap_err()));
    }
    const std::map<std::string, world::Entity> &fresh_parts = spawned.unwrap();
    std::unordered_map<world::Entity, world::StableId> fresh_ids{{fresh, id}};
    for (const auto &[path, part] : fresh_parts) {
        fresh_ids.emplace(part, *fresh_world.id(part));
    }
    for (const auto &[path, part] : parts) {
        if (fresh_parts.count(path) == 0) {
            return Err(utils::format("entity {}: its part \"{}\" is not in its prefab", id, path));
        }
    }
    std::vector<PartEdit> edits;
    for (const auto &[path, fresh_part] : fresh_parts) {
        PartEdit edit{path, *fresh_world.id(fresh_part)};
        const auto found = parts.find(path);
        if (found == parts.end()) {
            // Destroying a part destroys what it owns, so only the outermost destroyed part is written.
            const world::Entity owner = fresh_world.get<world::OwnedBy>(fresh_part)->get().owner;
            if (owner == fresh || parts.count(fresh_world.get<PrefabPart>(owner)->get().path) != 0) {
                edit.destroyed = true;
                edits.push_back(std::move(edit));
            }
            continue;
        }
        edit.part = found->second;
        for (const SceneComponent &component : sceneComponents()) {
            const bool has = component.has(world, edit.part);
            const bool had = component.has(fresh_world, fresh_part);
            if (!has && !had) {
                continue;
            }
            if (has && had) {
                const Option<std::string> text = componentText(world, ids, component, edit.part);
                const Option<std::string> fresh_text = componentText(fresh_world, fresh_ids, component, fresh_part);
                if (text && fresh_text && *text == *fresh_text) {
                    continue;
                }
            }
            edit.components.emplace_back(&component, !has);
        }
        if (!edit.components.empty()) {
            edits.push_back(std::move(edit));
        }
    }
    return Ok(std::move(edits));
}

void writeEdits(SceneWriter &out, const world::World &world, const std::vector<PartEdit> &edits) {
    out.field("parts");
    out.beginObject();
    for (const PartEdit &edit : edits) {
        out.field(edit.path);
        if (edit.destroyed) {
            out.literal("null");
            continue;
        }
        out.beginObject();
        out.beginComponents(edit.id);
        for (const auto &[component, removed] : edit.components) {
            out.field(component->type_name);
            if (removed) {
                out.literal("null");
            } else {
                component->save(out, world, edit.part);
            }
        }
        out.end();
    }
    out.end();
}

// One component of one entity to load, or to remove when `value` is null.
struct PendingComponent {
    world::StableId entity;
    const SceneComponent *component;
    const nlohmann::json *value;
    std::string error;
};

struct PendingInstance {
    world::StableId id;
    const nlohmann::json *parts;
};

// Whether the component says where its entity is or what it spawns.
bool places(const PendingComponent &pending) {
    return pending.component->type_name == ParentFromLocal::type_name ||
           pending.component->type_name == PrefabInstance::type_name;
}

// Whether the instance and the entities whose space it is in have their place loaded, so spawning finds the instance
// where the file has it. `waiting` holds the entities with a pending component that `places`.
bool placed(const world::World &world, world::Entity instance, const std::unordered_set<world::Entity> &waiting) {
    for (world::Entity entity = instance; entity.valid();) {
        if (waiting.count(entity) != 0) {
            return false;
        }
        auto parent = world.get<ParentFromLocal>(entity);
        entity = parent ? parent->get().parent : world::Entity{};
    }
    return true;
}

// Spawns the instance's parts, adds them to `loaded` under the ids the file gives them (derived from the file's id of
// the instance, which a fresh load does not give the instance), destroys those the file destroyed, and queues the
// file's edits of the others.
Result<Unit, std::string> spawnLoaded(world::World &world, SceneReader &in, const PendingInstance &instance,
                                      std::unordered_map<world::StableId, world::Entity> &loaded,
                                      std::vector<PendingComponent> &pending,
                                      std::unordered_set<world::Entity> &waiting) {
    const world::Entity entity = loaded.at(instance.id);
    in.beginComponents(instance.id);

    auto spawned = spawnInstance(world, entity);
    if (!spawned) {
        return Err(in.error(spawned.unwrap_err()));
    }
    const std::map<std::string, world::Entity> &parts = spawned.unwrap();
    if (instance.parts != nullptr) {
        in.push("parts");
        if (!instance.parts->is_object()) {
            return Err(in.error("expected an object"));
        }
        for (const auto &[path, edit] : instance.parts->items()) {
            const auto found = parts.find(path);
            if (found == parts.end()) {
                return Err(in.error(utils::format("its prefab has no part \"{}\"", path)));
            }
            if (edit.is_null()) {
                world.destroy(found->second).expect("a spawned part is alive");
                continue;
            }
            in.push("." + path);
            if (!edit.is_object()) {
                return Err(in.error("expected an object or null"));
            }
            if (!world.alive(found->second)) {
                in.pop();
                continue;
            }
            for (const auto &item : edit.items()) {
                const SceneComponent *component = findComponent(item.key());
                if (component == nullptr) {
                    return Err(in.error(utils::format("unknown component type \"{}\"", item.key())));
                }
                pending.push_back({partId(instance.id, path), component, &item.value(), {}});
                if (places(pending.back())) {
                    waiting.insert(found->second);
                }
            }
            in.pop();
        }
        in.pop();
    }
    for (const auto &[path, part] : parts) {
        if (world.alive(part)) {
            loaded.emplace(partId(instance.id, path), part);
        }
    }
    return Ok(unit);
}

} // namespace

Result<std::string, std::string> saveScene(const world::World &world, const std::filesystem::path &directory) {
    const auto parts = partsByInstance(world);
    std::vector<std::pair<world::StableId, world::Entity>> saved;
    for (const world::Entity entity : world.entities()) {
        if (transient(world, entity) || world.has<PrefabPart>(entity)) {
            continue;
        }
        if (world.has<MeshResource>(entity) && !world.has<ProceduralMesh>(entity)) {
            return Err(utils::format("entity {}: a mesh record without a ProceduralMesh has no source to save",
                                     *world.id(entity)));
        }
        saved.emplace_back(*world.id(entity), entity);
    }
    std::sort(saved.begin(), saved.end(), [](const auto &left, const auto &right) { return left.first < right.first; });
    std::unordered_map<world::Entity, world::StableId> ids;
    for (const auto &[id, entity] : saved) {
        ids.emplace(entity, id);
        const auto found = parts.find(entity);
        if (found != parts.end()) {
            for (const auto &[path, part] : found->second) {
                ids.emplace(part, *world.id(part));
            }
        }
    }

    SceneWriter out(world, ids, directory);
    out.beginObject();
    out.field("format");
    out.string(scene_format);
    out.field("version");
    writeValue(out, scene_version);
    out.field("entities");
    out.beginArray(false);
    for (usize index = 0; index < saved.size(); ++index) {
        const auto &[id, entity] = saved[index];
        out.element(index);
        out.beginObject();
        out.field("id");
        writeValue(out, id);
        out.field("components");
        out.beginObject();
        out.beginComponents(id);
        for (const SceneComponent &component : sceneComponents()) {
            if (!component.has(world, entity)) {
                continue;
            }
            out.field(component.type_name);
            component.save(out, world, entity);
        }
        out.end();
        if (world.has<PrefabInstance>(entity)) {
            const auto found = parts.find(entity);
            static const std::map<std::string, world::Entity> no_parts;
            auto edits = partEdits(world, ids, entity, found != parts.end() ? found->second : no_parts);
            if (!edits) {
                return Err(std::move(edits).unwrap_err());
            }
            if (!edits.unwrap().empty()) {
                writeEdits(out, world, edits.unwrap());
            }
        }
        out.end();
    }
    out.end();
    out.end();
    if (out.error()) {
        return Err(*out.error());
    }
    return Ok(out.finish());
}

Result<Unit, std::string> loadScene(world::World &world, std::string_view text,
                                    const std::filesystem::path &directory) {
    auto loaded = loadScene(world, text, directory, SceneLoad{});
    if (!loaded) {
        return Err(std::move(loaded).unwrap_err());
    }
    return Ok(unit);
}

Result<std::unordered_map<world::StableId, world::Entity>, std::string>
loadScene(world::World &world, std::string_view text, const std::filesystem::path &directory, const SceneLoad &load) {
    using Loaded = std::unordered_map<world::StableId, world::Entity>;
    nlohmann::json file;
    try {
        file = nlohmann::json::parse(text.begin(), text.end());
    } catch (const nlohmann::json::parse_error &error) {
        return Err(utils::format("not JSON: {}", error.what()));
    }
    Loaded loaded = load.given;
    SceneReader in(loaded, directory);
    auto top = in.expectFields(file, {"format", "version", "entities"});
    if (!top) {
        return Err(std::move(top).unwrap_err());
    }
    if (file["format"] != std::string(scene_format)) {
        return Err(utils::format("format {} is not \"{}\"", file["format"].dump(), scene_format));
    }
    if (file["version"] != scene_version) {
        return Err(utils::format("version {} is not {}, the version this engine reads", file["version"].dump(),
                                 scene_version));
    }
    const nlohmann::json &entities = file["entities"];
    if (!entities.is_array()) {
        return Err("entities: expected an array");
    }
    // Every entity exists before any component is read, so references resolve in any order.
    std::vector<PendingComponent> pending;
    std::vector<PendingInstance> instances;
    std::unordered_set<world::StableId> read_ids;
    for (usize index = 0; index < entities.size(); ++index) {
        const nlohmann::json &entity = entities[index];
        in.beginComponents(0);
        in.push("entities[" + std::to_string(index) + "]");
        const bool edits = entity.is_object() && entity.contains("parts");
        auto fields = edits ? in.expectFields(entity, {"id", "components", "parts"})
                            : in.expectFields(entity, {"id", "components"});
        if (!fields) {
            return Err(std::move(fields).unwrap_err());
        }
        world::StableId id = 0;
        auto read = readField(in, entity, "id", id);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        if (id == 0 || !read_ids.insert(id).second) {
            return Err(in.error(id == 0 ? "id 0 names no entity" : utils::format("entity {} appears twice", id)));
        }
        if (load.given.count(id) != 0) {
            continue;
        }
        if (load.fresh_ids) {
            loaded.emplace(id, world.create());
        } else {
            auto created = world.create(id);
            if (!created) {
                return Err(in.error(created.unwrap_err()));
            }
            loaded.emplace(id, created.unwrap());
        }
        in.pop();
        in.beginComponents(id);
        const nlohmann::json &components = entity["components"];
        if (!components.is_object()) {
            return Err(in.error("components: expected an object"));
        }
        for (const auto &item : components.items()) {
            const SceneComponent *component = findComponent(item.key());
            if (component == nullptr) {
                return Err(in.error(utils::format("unknown component type \"{}\"", item.key())));
            }
            pending.push_back({id, component, &item.value(), {}});
        }
        if (components.contains(std::string(PrefabInstance::type_name))) {
            instances.push_back({id, edits ? &entity["parts"] : nullptr});
        } else if (edits) {
            return Err(in.error("parts: only a prefab instance has parts"));
        }
    }
    // An instance spawns once its place is loaded, as simulated parts take their world pose when spawned; a component
    // referring to a part waits until the part's instance spawns.
    while (!pending.empty() || !instances.empty()) {
        bool progressed = false;
        std::vector<PendingComponent> unresolved;
        for (PendingComponent &component : pending) {
            // Absent for a part the file destroys, with what it owns.
            const auto found = loaded.find(component.entity);
            if (found == loaded.end()) {
                continue;
            }
            const world::Entity entity = found->second;
            in.beginComponents(component.entity);
            in.push(std::string(component.component->type_name));
            auto read = component.value->is_null() ? component.component->remove(world, entity)
                                                   : component.component->load(in, *component.value, world, entity);
            if (!read) {
                if (!in.takeUnresolved()) {
                    return Err(std::move(read).unwrap_err());
                }
                component.error = std::move(read).unwrap_err();
                unresolved.push_back(std::move(component));
                continue;
            }
            progressed = true;
        }
        pending = std::move(unresolved);
        std::unordered_set<world::Entity> waiting;
        for (const PendingComponent &component : pending) {
            const auto found = loaded.find(component.entity);
            if (places(component) && found != loaded.end()) {
                waiting.insert(found->second);
            }
        }
        std::vector<PendingInstance> unspawned;
        for (const PendingInstance &instance : instances) {
            if (!placed(world, loaded.at(instance.id), waiting)) {
                unspawned.push_back(instance);
                continue;
            }
            auto spawned = spawnLoaded(world, in, instance, loaded, pending, waiting);
            if (!spawned) {
                return Err(std::move(spawned).unwrap_err());
            }
            progressed = true;
        }
        instances = std::move(unspawned);
        // Without progress something waits, and an instance waits only on a pending component.
        if (!progressed) {
            return Err(pending.front().error);
        }
    }
    if (auto built = buildProceduralMeshes(world); !built) {
        return Err(std::move(built).unwrap_err());
    }
    for (const auto &[id, entity] : load.given) {
        loaded.erase(id);
    }
    return Ok(std::move(loaded));
}
Result<Unit, std::string> writeSceneFile(const world::World &world, const std::filesystem::path &path) {
    auto text = saveScene(world, std::filesystem::absolute(path).parent_path());
    if (!text) {
        return Err(utils::format("cannot save {}: {}", path.string(), text.unwrap_err()));
    }
    std::ofstream file(path, std::ios::binary);
    file << text.unwrap();
    file.close();
    if (!file) {
        return Err(utils::format("cannot write {}", path.string()));
    }
    return Ok(unit);
}

Result<Unit, std::string> readSceneFile(world::World &world, const std::filesystem::path &path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        return Err(utils::format("cannot open {}", path.string()));
    }
    std::ostringstream text;
    text << file.rdbuf();
    auto loaded = loadScene(world, text.str(), std::filesystem::absolute(path).parent_path());
    if (!loaded) {
        return Err(utils::format("{}: {}", path.string(), loaded.unwrap_err()));
    }
    return Ok(unit);
}

} // namespace vernon::api
