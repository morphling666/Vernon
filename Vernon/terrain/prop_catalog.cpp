#include "terrain/prop_catalog.h"

#include "utils/file_io.h"

#include <nlohmann/json.hpp>

#include <cmath>
#include <unordered_set>
#include <utility>

namespace vernon {
namespace {

Result<Eigen::Vector3f, std::string> readColor(const nlohmann::json &json, const std::string &where) {
    if (!json.is_array() || json.size() != 3) {
        return Err(where + " is not an [r, g, b] color");
    }
    Eigen::Vector3f color;
    for (usize k = 0; k < 3; ++k) {
        if (!json[k].is_number()) {
            return Err(where + " is not an [r, g, b] color");
        }
        color[static_cast<Eigen::Index>(k)] = json[k].get<f32>();
    }
    return Ok(color);
}

Result<CoverClump, std::string> readClump(const nlohmann::json &json, const std::string &where) {
    if (!json.is_object() || !json.contains("prop") || !json.at("prop").is_string()) {
        return Err(where + " names no prop");
    }
    CoverClump clump;
    clump.prop = json.at("prop").get<std::string>();
    if (json.contains("scale")) {
        const nlohmann::json &scale = json.at("scale");
        if (!scale.is_array() || scale.size() != 2 || !scale[0].is_number() || !scale[1].is_number()) {
            return Err(where + ".scale is not a [min, max] range");
        }
        clump.scale_min = scale[0].get<f64>();
        clump.scale_max = scale[1].get<f64>();
    }
    return Ok(std::move(clump));
}

Result<std::string, std::string> readString(const nlohmann::json &json, const char *key, const std::string &where) {
    if (!json.contains(key) || !json.at(key).is_string()) {
        return Err(where + "." + key + " is not a string");
    }
    return Ok(json.at(key).get<std::string>());
}

Result<GroundCover, std::string> readGroundCover(const nlohmann::json &json) {
    if (!json.is_object()) {
        return Err(std::string("ground_cover is not an object"));
    }
    GroundCover cover;
    for (auto [key, clump] : {std::pair{"lawn_short", &cover.lawn_short}, std::pair{"lawn_long", &cover.lawn_long},
                              std::pair{"tall", &cover.tall}}) {
        if (!json.contains(key)) {
            return Err(std::string("ground_cover.") + key + " is missing");
        }
        auto read = readClump(json.at(key), std::string("ground_cover.") + key);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        *clump = std::move(read).unwrap();
    }
    if (json.contains("flowers")) {
        if (!json.at("flowers").is_array()) {
            return Err(std::string("ground_cover.flowers is not a list"));
        }
        for (usize i = 0; i < json.at("flowers").size(); ++i) {
            const nlohmann::json &entry = json.at("flowers")[i];
            const std::string where = "ground_cover.flowers[" + std::to_string(i) + "]";
            auto clump = readClump(entry, where);
            if (!clump) {
                return Err(std::move(clump).unwrap_err());
            }
            auto label = readString(entry, "spawn_label", where);
            if (!label) {
                return Err(std::move(label).unwrap_err());
            }
            cover.flowers.push_back({std::move(clump).unwrap(), std::move(label).unwrap()});
        }
    }
    auto encounter = readString(json, "encounter_category", "ground_cover");
    auto meadow = readString(json, "meadow_category", "ground_cover");
    if (!encounter || !meadow) {
        return Err(!encounter ? std::move(encounter).unwrap_err() : std::move(meadow).unwrap_err());
    }
    cover.encounter_category = std::move(encounter).unwrap();
    cover.meadow_category = std::move(meadow).unwrap();
    if (!json.contains("tall_radius_m") || !json.at("tall_radius_m").is_number()) {
        return Err(std::string("ground_cover.tall_radius_m is not a number"));
    }
    cover.tall_radius_m = json.at("tall_radius_m").get<f64>();
    return Ok(std::move(cover));
}

Result<PropMesh, std::string> readProp(const nlohmann::json &json, const std::string &label,
                                       const std::filesystem::path &mesh_root,
                                       const std::unordered_map<std::string, std::vector<Eigen::Vector3f>> &tint_sets) {
    const std::string where = "props." + label;
    if (!json.is_object()) {
        return Err(where + " is not an object");
    }
    auto mesh = readString(json, "mesh", where);
    if (!mesh) {
        return Err(std::move(mesh).unwrap_err());
    }
    PropMesh prop;
    prop.file = (mesh_root / mesh.unwrap()).lexically_normal();
    if (json.contains("extent_m")) {
        if (!json.at("extent_m").is_number()) {
            return Err(where + ".extent_m is not a number");
        }
        prop.extent_m = json.at("extent_m").get<f32>();
    }
    if (json.contains("tint")) {
        const nlohmann::json &tint = json.at("tint");
        auto node = readString(tint, "node", where + ".tint");
        auto set = readString(tint, "set", where + ".tint");
        if (!node || !set) {
            return Err(!node ? std::move(node).unwrap_err() : std::move(set).unwrap_err());
        }
        const auto found = tint_sets.find(set.unwrap());
        if (found == tint_sets.end()) {
            return Err(where + ".tint names no tint set " + set.unwrap());
        }
        prop.tint_node = std::move(node).unwrap();
        prop.tints = found->second;
    }
    if (json.contains("paint_node")) {
        auto node = readString(json, "paint_node", where);
        if (!node) {
            return Err(std::move(node).unwrap_err());
        }
        prop.paint_node = std::move(node).unwrap();
    }
    return Ok(std::move(prop));
}

} // namespace

Result<PropCatalog, std::string> PropCatalog::load(const std::filesystem::path &file) {
    auto text = utils::readFile(file);
    if (!text) {
        return Err("cannot read the prop catalog " + file.string() + ": " + text.unwrap_err());
    }
    const nlohmann::json json = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (!json.is_object()) {
        return Err("the prop catalog " + file.string() + " is not a JSON object");
    }
    const std::filesystem::path root = file.parent_path() / json.value("mesh_root", std::string("."));
    auto catalog = parse(json, root);
    if (!catalog) {
        return Err(file.string() + ": " + catalog.unwrap_err());
    }
    for (const auto &[label, prop] : catalog.unwrap().props_) {
        if (!std::filesystem::is_regular_file(prop.file)) {
            return Err(file.string() + ": the mesh of " + label + " does not exist: " + prop.file.string());
        }
    }
    return catalog;
}

Result<PropCatalog, std::string> PropCatalog::parse(const nlohmann::json &json,
                                                    const std::filesystem::path &mesh_root) {
    std::unordered_map<std::string, std::vector<Eigen::Vector3f>> tint_sets;
    if (json.contains("tint_sets")) {
        if (!json.at("tint_sets").is_object()) {
            return Err(std::string("tint_sets is not an object"));
        }
        for (const auto &[name, colors] : json.at("tint_sets").items()) {
            if (!colors.is_array()) {
                return Err("tint_sets." + name + " is not a list of colors");
            }
            std::vector<Eigen::Vector3f> &set = tint_sets[name];
            for (const nlohmann::json &color : colors) {
                auto read = readColor(color, "tint_sets." + name);
                if (!read) {
                    return Err(std::move(read).unwrap_err());
                }
                set.push_back(read.unwrap());
            }
        }
    }
    PropCatalog catalog;
    if (!json.contains("props") || !json.at("props").is_object()) {
        return Err(std::string("props is not an object"));
    }
    for (const auto &[label, entry] : json.at("props").items()) {
        auto prop = readProp(entry, label, mesh_root, tint_sets);
        if (!prop) {
            return Err(std::move(prop).unwrap_err());
        }
        catalog.props_.emplace(label, std::move(prop).unwrap());
    }
    if (json.contains("ground_cover")) {
        auto cover = readGroundCover(json.at("ground_cover"));
        if (!cover) {
            return Err(std::move(cover).unwrap_err());
        }
        catalog.ground_cover_ = std::move(cover).unwrap();
    }
    if (auto valid = catalog.validate(); !valid) {
        return Err(std::move(valid).unwrap_err());
    }
    return Ok(std::move(catalog));
}

const PropMesh *PropCatalog::find(const std::string &label) const {
    const auto found = props_.find(label);
    return found != props_.end() ? &found->second : nullptr;
}

Result<Unit, std::string> PropCatalog::validate() const {
    for (const auto &[label, prop] : props_) {
        if (prop.file.empty()) {
            return Err(label + " names no mesh");
        }
        if (!std::isfinite(prop.extent_m) || prop.extent_m < 0.0F) {
            return Err(label + "'s extent is not a finite non-negative length");
        }
        if (prop.tint_node.empty() != prop.tints.empty()) {
            return Err(label + " tints " + (prop.tint_node.empty() ? "no node" : "with no colors"));
        }
    }
    if (!ground_cover_) {
        return Ok(unit);
    }
    const GroundCover &cover = *ground_cover_;
    const auto checkClump = [this](const CoverClump &clump) -> Result<Unit, std::string> {
        if (find(clump.prop) == nullptr) {
            return Err("ground cover grows " + clump.prop + ", which is no prop");
        }
        if (!(clump.scale_min > 0.0) || !(clump.scale_min <= clump.scale_max) || !std::isfinite(clump.scale_max)) {
            return Err("ground cover's " + clump.prop + " has no positive, ordered scale range");
        }
        return Ok(unit);
    };
    for (const CoverClump *clump : {&cover.lawn_short, &cover.lawn_long, &cover.tall}) {
        if (auto checked = checkClump(*clump); !checked) {
            return checked;
        }
    }
    std::unordered_set<std::string> spawn_labels;
    for (const CoverFlower &flower : cover.flowers) {
        if (auto checked = checkClump(flower.clump); !checked) {
            return checked;
        }
        if (!spawn_labels.insert(flower.spawn_label).second) {
            return Err("two ground cover flowers are spawned as " + flower.spawn_label);
        }
    }
    if (cover.encounter_category.empty() || cover.meadow_category.empty()) {
        return Err(std::string("ground cover names no encounter or meadow category"));
    }
    if (!std::isfinite(cover.tall_radius_m) || cover.tall_radius_m < 0.0) {
        return Err(std::string("ground cover's tall grass radius is not a finite non-negative length"));
    }
    return Ok(unit);
}

Result<PropCatalog, std::string> loadProps(const std::string &file) {
    if (file.empty()) {
        return Ok(PropCatalog{});
    }
    return PropCatalog::load(file);
}

} // namespace vernon
