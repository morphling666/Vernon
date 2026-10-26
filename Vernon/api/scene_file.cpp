#include "api/scene_file.h"

#include "utils/format.hpp"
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

Result<world::Entity, std::string> SceneReader::entity(world::StableId id) const {
    if (id == 0) {
        return Ok(world::Entity{});
    }
    const auto found = loaded_.find(id);
    if (found == loaded_.end()) {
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

Result<std::string, std::string> saveScene(const world::World &world) {
    std::vector<std::pair<world::StableId, world::Entity>> saved;
    for (const world::Entity entity : world.entities()) {
        if (!world.has<world::Transient>(entity)) {
            saved.emplace_back(*world.id(entity), entity);
        }
    }
    std::sort(saved.begin(), saved.end(), [](const auto &left, const auto &right) { return left.first < right.first; });
    std::unordered_map<world::Entity, world::StableId> ids;
    for (const auto &[id, entity] : saved) {
        ids.emplace(entity, id);
    }

    SceneWriter out(world, ids);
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
            if (component.has(world, entity)) {
                out.field(component.type_name);
                component.save(out, world, entity);
            }
        }
        out.end();
        out.end();
    }
    out.end();
    out.end();
    if (out.error()) {
        return Err(*out.error());
    }
    return Ok(out.finish());
}

Result<Unit, std::string> loadScene(world::World &world, std::string_view text) {
    nlohmann::json file;
    try {
        file = nlohmann::json::parse(text.begin(), text.end());
    } catch (const nlohmann::json::parse_error &error) {
        return Err(utils::format("not JSON: {}", error.what()));
    }
    std::unordered_map<world::StableId, world::Entity> loaded;
    SceneReader in(loaded);
    auto top = in.expectFields(file, {"format", "version", "entities"});
    if (!top) {
        return top;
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
    std::vector<std::pair<world::StableId, const nlohmann::json *>> components;
    components.reserve(entities.size());
    for (usize index = 0; index < entities.size(); ++index) {
        in.push("entities[" + std::to_string(index) + "]");
        auto fields = in.expectFields(entities[index], {"id", "components"});
        if (!fields) {
            return fields;
        }
        world::StableId id = 0;
        auto read = readField(in, entities[index], "id", id);
        if (!read) {
            return read;
        }
        if (id == 0 || loaded.count(id) != 0) {
            return Err(in.error(id == 0 ? "id 0 names no entity" : utils::format("entity {} appears twice", id)));
        }
        auto created = world.create(id);
        if (!created) {
            return Err(in.error(created.unwrap_err()));
        }
        loaded.emplace(id, created.unwrap());
        components.emplace_back(id, &entities[index]["components"]);
        in.pop();
    }
    for (const auto &[id, object] : components) {
        in.beginComponents(id);
        if (!object->is_object()) {
            return Err(in.error("components: expected an object"));
        }
        for (const auto &item : object->items()) {
            const SceneComponent *component = findComponent(item.key());
            if (component == nullptr) {
                return Err(in.error(utils::format("unknown component type \"{}\"", item.key())));
            }
            in.push(item.key());
            auto read = component->load(in, item.value(), world, loaded.at(id));
            if (!read) {
                return read;
            }
            in.pop();
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> writeSceneFile(const world::World &world, const std::filesystem::path &path) {
    auto text = saveScene(world);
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
    auto loaded = loadScene(world, text.str());
    if (!loaded) {
        return Err(utils::format("{}: {}", path.string(), loaded.unwrap_err()));
    }
    return Ok(unit);
}

} // namespace vernon::api
