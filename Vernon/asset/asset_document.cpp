#include "asset/asset_document.h"

#include "utils/file_io.h"

#include <algorithm>

namespace vernon::asset {

Result<Unit, std::string> checkDocument(const nlohmann::json &json, std::string_view type, i64 version,
                                        std::initializer_list<std::string_view> keys) {
    if (!json.is_object()) {
        return Err(std::string(type) + " must be a JSON object");
    }
    for (const auto &[key, value] : json.items()) {
        if (std::find(keys.begin(), keys.end(), key) == keys.end()) {
            return Err("unknown " + std::string(type) + " key '" + key + "'");
        }
    }
    const auto found_version = json.find("schema_version");
    if (found_version == json.end() || !found_version->is_number_integer() || found_version->get<i64>() != version) {
        return Err("schema_version must be " + std::to_string(version));
    }
    const auto found_type = json.find("type");
    if (found_type == json.end() || !found_type->is_string() || found_type->get<std::string>() != type) {
        return Err("type must be '" + std::string(type) + "'");
    }
    return Ok(unit);
}

Result<AssetId, std::string> parseAssetId(const nlohmann::json &json, std::string_view key) {
    const auto found = json.find(std::string(key));
    if (found == json.end() || !found->is_string()) {
        return Err(std::string(key) + " must be an asset id");
    }
    AssetId id(found->get<std::string>());
    if (auto valid = id.validate(); !valid) {
        return Err(std::string(key) + " must be an asset id: " + valid.unwrap_err());
    }
    return Ok(std::move(id));
}

std::string cookedDocumentSuffix(std::string_view suffix) {
    constexpr std::string_view json = ".json";
    const std::string_view stem = suffix.substr(0, suffix.size() - json.size());
    return std::string(stem) + ".cooked.json";
}

bool isDocument(const std::filesystem::path &path, std::string_view suffix) {
    const std::string name = path.filename().string();
    const auto endsWith = [&](std::string_view tail) {
        return name.size() > tail.size() && name.compare(name.size() - tail.size(), tail.size(), tail) == 0;
    };
    return endsWith(suffix) || endsWith(cookedDocumentSuffix(suffix));
}

Result<nlohmann::json, std::string> readDocument(const std::filesystem::path &path) {
    auto text = utils::readFile(path);
    if (!text) {
        return Err(std::move(text).unwrap_err());
    }
    nlohmann::json json = nlohmann::json::parse(text.unwrap(), nullptr, false);
    if (json.is_discarded()) {
        return Err(path.string() + ": invalid JSON");
    }
    return Ok(std::move(json));
}

} // namespace vernon::asset
