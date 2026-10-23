#ifndef VERNON_ASSET_DOCUMENT_H
#define VERNON_ASSET_DOCUMENT_H

#include "asset/asset_handle.h"

#include <filesystem>
#include <initializer_list>
#include <nlohmann/json.hpp>
#include <string>
#include <string_view>

namespace vernon::asset {

/// Checks the header every authored asset document shares: an object holding only `keys`, whose `schema_version` is
/// `version` and whose `type` is `type`.
Result<Unit, std::string> checkDocument(const nlohmann::json &json, std::string_view type, i64 version,
                                        std::initializer_list<std::string_view> keys);
/// The valid asset id at `json[key]`.
Result<AssetId, std::string> parseAssetId(const nlohmann::json &json, std::string_view key);
/// The JSON document at `path`.
Result<nlohmann::json, std::string> readDocument(const std::filesystem::path &path);

} // namespace vernon::asset

#endif
