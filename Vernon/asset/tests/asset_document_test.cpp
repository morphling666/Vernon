#include "asset/asset_document.h"

#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace vernon::asset {
namespace {

TEST(AssetDocumentTest, HeadersNeedTheirVersionTypeAndOnlyTheirKeys) {
    const nlohmann::json valid = {{"schema_version", 2}, {"type", "motor"}, {"id", "motors/a"}};
    ASSERT_TRUE(checkDocument(valid, "motor", 2, {"schema_version", "type", "id"}));
    const std::vector<std::pair<std::function<void(nlohmann::json &)>, std::string>> cases = {
        {[](nlohmann::json &json) { json = nlohmann::json::array(); }, "motor must be a JSON object"},
        {[](nlohmann::json &json) { json["gear"] = 1; }, "unknown motor key 'gear'"},
        {[](nlohmann::json &json) { json.erase("schema_version"); }, "schema_version must be 2"},
        {[](nlohmann::json &json) { json["schema_version"] = 1; }, "schema_version must be 2"},
        {[](nlohmann::json &json) { json["schema_version"] = 2.0; }, "schema_version must be 2"},
        {[](nlohmann::json &json) { json["type"] = "model"; }, "type must be 'motor'"},
        {[](nlohmann::json &json) { json.erase("type"); }, "type must be 'motor'"},
    };
    for (const auto &[mutate, message] : cases) {
        nlohmann::json json = valid;
        mutate(json);
        auto checked = checkDocument(json, "motor", 2, {"schema_version", "type", "id"});
        ASSERT_FALSE(checked) << message;
        EXPECT_EQ(checked.unwrap_err(), message);
    }
}

TEST(AssetDocumentTest, AssetIdsMustBeValid) {
    EXPECT_EQ(parseAssetId({{"motor", "motors/a"}}, "motor").unwrap().string(), "motors/a");
    EXPECT_EQ(parseAssetId({{"motor", 3}}, "motor").unwrap_err(), "motor must be an asset id");
    EXPECT_EQ(parseAssetId(nlohmann::json::object(), "motor").unwrap_err(), "motor must be an asset id");
    auto invalid = parseAssetId({{"motor", "/motors/a"}}, "motor");
    ASSERT_FALSE(invalid);
    EXPECT_EQ(invalid.unwrap_err().rfind("motor must be an asset id: ", 0), 0U) << invalid.unwrap_err();
}

} // namespace
} // namespace vernon::asset
