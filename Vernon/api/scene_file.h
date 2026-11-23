#ifndef VERNON_API_SCENE_FILE_H
#define VERNON_API_SCENE_FILE_H

#include "model/procedural_mesh.h"
#include "utils/result.hpp"
#include "utils/types.h"
#include "world/entity.h"
#include "world/transform_hierarchy.h"
#include "world/world.h"

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include <charconv>
#include <filesystem>
#include <initializer_list>
#include <map>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::api {

/// JSON text as scene files write it: two-space indentation, LF line endings, keys in the order written, and a final
/// newline. An inline array, and everything inside it, stays on one line.
class JsonWriter {
public:
    void beginObject();
    void beginArray(bool inline_elements);
    void end();
    void key(std::string_view name);
    /// A number or `true`/`false`, written as given.
    void literal(std::string_view token);
    void string(std::string_view text);
    usize depth() const { return frames_.size(); }
    std::string finish();

private:
    struct Frame {
        char closer;
        bool inline_elements;
        bool empty{true};
    };

    void separate();

    std::string text_;
    std::vector<Frame> frames_;
    bool after_key_{false};
};

/// Writes one scene file. A value no file can hold is kept as the first error, naming the entity and the field.
class SceneWriter {
public:
    /// `directory` is the scene file's, which `Path` fields are written relative to; empty writes them as given.
    explicit SceneWriter(const world::World &world, const std::unordered_map<world::Entity, world::StableId> &saved,
                         std::filesystem::path directory = {})
        : world_(world), saved_(saved), directory_(std::move(directory)) {}

    void beginObject();
    void beginArray(bool inline_elements);
    void end();
    void field(std::string_view name);
    void element(usize index);
    void literal(std::string_view token) { json_.literal(token); }
    void string(std::string_view text) { json_.string(text); }

    /// Names the entity whose components follow, as an error's subject.
    void beginComponents(world::StableId entity);
    /// The id saved for `target`; 0 for none, and an error for an entity the file does not hold.
    world::StableId idOf(world::Entity target);
    void fail(std::string_view why);
    const Option<std::string> &error() const { return error_; }
    std::string finish() { return json_.finish(); }
    const std::filesystem::path &directory() const { return directory_; }

private:
    const world::World &world_;
    const std::unordered_map<world::Entity, world::StableId> &saved_;
    std::filesystem::path directory_;
    JsonWriter json_;
    // One per open container; the field or element being written in it.
    std::vector<std::string> path_;
    usize component_depth_{0};
    world::StableId entity_{0};
    Option<std::string> error_;
};

/// Reads one scene file, resolving saved ids to the entities loading made for them.
class SceneReader {
public:
    /// `directory` is the scene file's, which relative `Path` fields are resolved against; empty reads them as given.
    explicit SceneReader(const std::unordered_map<world::StableId, world::Entity> &loaded,
                         std::filesystem::path directory = {})
        : loaded_(loaded), directory_(std::move(directory)) {}

    /// Names the entity whose components follow, as an error's subject.
    void beginComponents(world::StableId entity) {
        entity_ = entity;
        path_.clear();
    }
    void push(std::string label) { path_.push_back(std::move(label)); }
    void pop() { path_.pop_back(); }
    /// `why`, naming the entity and the field being read.
    std::string error(std::string_view why) const;

    /// Checks that `value` is an object of exactly the fields `names`.
    Result<Unit, std::string> expectFields(const nlohmann::json &value, std::initializer_list<std::string_view> names);
    /// The entity loaded for `id`. An id loading has not made yet is an error that `takeUnresolved` then reports, as
    /// it may name a prefab part that a later step spawns.
    Result<world::Entity, std::string> entity(world::StableId id);
    /// Whether an id was unresolved since the last call.
    bool takeUnresolved() { return std::exchange(unresolved_, false); }
    const std::filesystem::path &directory() const { return directory_; }

    template <typename T> Result<Unit, std::string> set(world::World &world, world::Entity entity, T value) {
        auto set = world.set(entity, std::move(value));
        if (!set) {
            return Err(error(set.unwrap_err()));
        }
        return Ok(unit);
    }

private:
    const std::unordered_map<world::StableId, world::Entity> &loaded_;
    std::filesystem::path directory_;
    std::vector<std::string> path_;
    world::StableId entity_{0};
    bool unresolved_{false};
};

void writeValue(SceneWriter &out, bool value);
void writeValue(SceneWriter &out, i32 value);
void writeValue(SceneWriter &out, u32 value);
void writeValue(SceneWriter &out, i64 value);
void writeValue(SceneWriter &out, u64 value);
void writeValue(SceneWriter &out, f32 value);
void writeValue(SceneWriter &out, f64 value);
void writeValue(SceneWriter &out, const std::string &value);
void writeValue(SceneWriter &out, const Eigen::Vector3f &value);
void writeValue(SceneWriter &out, const Eigen::Vector3d &value);
/// Rows.
void writeValue(SceneWriter &out, const Eigen::Matrix3d &value);
void writeValue(SceneWriter &out, world::Entity value);
/// A `Path` field: relative to the writer's directory, relating canonical paths as Windows spells one place with
/// differently cased drive letters, and absolute on another root.
void writePath(SceneWriter &out, const std::string &path);

Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, bool &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, i32 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, u32 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, i64 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, u64 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, f32 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, f64 &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, std::string &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Vector3f &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Vector3d &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, Eigen::Matrix3d &out);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, world::Entity &out);

/// The fields of the API's Transform: an object of its kind's name and every field, those of other kinds zero.
void writeValue(SceneWriter &out, const SpaceTransform &value);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, SpaceTransform &out);
/// The name of the API's MeshShape member.
void writeValue(SceneWriter &out, MeshShape value);
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, MeshShape &out);

template <typename T> void writeValue(SceneWriter &out, const std::vector<T> &values) {
    out.beginArray(false);
    usize index = 0;
    for (const auto &value : values) {
        out.element(index++);
        writeValue(out, value);
    }
    out.end();
}

/// An object keyed by the decimal integers, in key order.
template <typename K, typename V> void writeValue(SceneWriter &out, const std::map<K, V> &entries) {
    out.beginObject();
    for (const auto &entry : entries) {
        out.field(std::to_string(entry.first));
        writeValue(out, entry.second);
    }
    out.end();
}

/// Reads field `name` of object `object`, which `expectFields` checked.
template <typename T>
Result<Unit, std::string> readField(SceneReader &in, const nlohmann::json &object, std::string_view name, T &out) {
    in.push("." + std::string(name));
    auto read = readValue(in, object.at(std::string(name)), out);
    if (read) {
        in.pop();
    }
    return read;
}

/// Reads `Path` field `name`, resolving a relative path against the reader's directory.
Result<Unit, std::string> readPathField(SceneReader &in, const nlohmann::json &object, std::string_view name,
                                        std::string &out);

template <typename T>
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, std::vector<T> &out) {
    if (!value.is_array()) {
        return Err(in.error("expected an array"));
    }
    out.clear();
    out.reserve(value.size());
    for (usize index = 0; index < value.size(); ++index) {
        in.push("[" + std::to_string(index) + "]");
        T element{};
        auto read = readValue(in, value[index], element);
        if (!read) {
            return read;
        }
        in.pop();
        out.push_back(std::move(element));
    }
    return Ok(unit);
}

template <typename K, typename V>
Result<Unit, std::string> readValue(SceneReader &in, const nlohmann::json &value, std::map<K, V> &out) {
    if (!value.is_object()) {
        return Err(in.error("expected an object"));
    }
    out.clear();
    for (const auto &[name, entry] : value.items()) {
        K key{};
        const auto parsed = std::from_chars(name.data(), name.data() + name.size(), key);
        if (parsed.ec != std::errc() || parsed.ptr != name.data() + name.size() || name != std::to_string(key)) {
            return Err(in.error("key \"" + name + "\" is not a decimal integer key"));
        }
        in.push("." + name);
        V element{};
        auto read = readValue(in, entry, element);
        if (!read) {
            return read;
        }
        in.pop();
        out.emplace(key, std::move(element));
    }
    return Ok(unit);
}

/// A component type a scene file saves, by its schema type name.
struct SceneComponent {
    std::string_view type_name;
    bool (*has)(const world::World &world, world::Entity entity);
    void (*save)(SceneWriter &out, const world::World &world, world::Entity entity);
    Result<Unit, std::string> (*load)(SceneReader &in, const nlohmann::json &value, world::World &world,
                                      world::Entity entity);
    Result<Unit, std::string> (*remove)(world::World &world, world::Entity entity);
};

/// The components the API names but the derived ones, in schema order (api/components.cpp).
const std::vector<SceneComponent> &sceneComponents();

/// The scene file of the world's entities but those tagged `Transient`, by id, with their saved components. A prefab
/// instance's parts are not written: the instance holds what differs from spawning its prefab afresh. A prefab
/// instance's file is written relative to `directory` unless it is empty.
Result<std::string, std::string> saveScene(const world::World &world, const std::filesystem::path &directory = {});
/// Adds the entities of scene file `text`, keeping their ids, with their components, spawning each prefab instance's
/// parts and applying its edits to them; a relative file of an instance is taken from `directory` unless it is empty.
/// On failure the world holds what was read before the error.
Result<Unit, std::string> loadScene(world::World &world, std::string_view text,
                                    const std::filesystem::path &directory = {});

/// How `loadScene` adds a file's entities to a world that may hold them already.
struct SceneLoad {
    /// The file's entities not to load, by their ids in the file, each with the entity a reference to it resolves to.
    std::unordered_map<world::StableId, world::Entity> given;
    /// Whether the loaded entities take ids of their own rather than the file's, so a file loads more than once. A
    /// prefab part's id derives from its instance's, so its id in the file still names it.
    bool fresh_ids{false};
};

/// `loadScene` as `load` says; returns the entities it loaded by their ids in the file, the prefab parts included.
Result<std::unordered_map<world::StableId, world::Entity>, std::string>
loadScene(world::World &world, std::string_view text, const std::filesystem::path &directory, const SceneLoad &load);

/// Saves to the file at `path`, prefab instances naming their files relative to its directory.
Result<Unit, std::string> writeSceneFile(const world::World &world, const std::filesystem::path &path);
Result<Unit, std::string> readSceneFile(world::World &world, const std::filesystem::path &path);

} // namespace vernon::api

#endif
