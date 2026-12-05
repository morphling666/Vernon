#include "terrain/prop_catalog.h"

#include "env.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <fstream>
#include <string>

namespace vernon {
namespace {

const std::filesystem::path test_catalog = std::filesystem::path(vernon_base_dir) / "assets/tests/props/props.json";

nlohmann::json minimal() {
    return nlohmann::json::parse(R"({
        "tint_sets": {"green": [[0.2, 0.8, 0.2]]},
        "props": {
            "tree": {"mesh": "tree.glb", "tint": {"node": "leaves", "set": "green"}},
            "hut": {"mesh": "hut.glb", "extent_m": 12, "paint_node": "paint"},
            "grass": {"mesh": "grass.glb"},
            "flower": {"mesh": "flower.glb"}
        },
        "ground_cover": {
            "lawn_short": {"prop": "grass", "scale": [0.8, 1.2]},
            "lawn_long": {"prop": "grass"},
            "tall": {"prop": "grass"},
            "flowers": [{"prop": "flower", "spawn_label": "red"}],
            "encounter_category": "monster",
            "meadow_category": "vegetation",
            "tall_radius_m": 100
        }
    })");
}

TEST(PropCatalogTest, LoadsMeshesRelativeToItsMeshRoot) {
    const PropCatalog catalog = PropCatalog::load(test_catalog).expect("the test catalog loads");
    const PropMesh *rock = catalog.find("rock_small_a");
    ASSERT_NE(rock, nullptr);
    EXPECT_TRUE(std::filesystem::is_regular_file(rock->file)) << rock->file;
    EXPECT_EQ(rock->file.filename(), "prop.gltf");
    EXPECT_EQ(catalog.find("no_such_label"), nullptr);
    ASSERT_TRUE(catalog.groundCover());
    EXPECT_EQ(catalog.groundCover()->flowers.size(), 3U);
    EXPECT_TRUE(catalog.validate());
}

TEST(PropCatalogTest, ParsesTintsPaintAndGroundCover) {
    const PropCatalog catalog = PropCatalog::parse(minimal(), "meshes").expect("the catalog parses");
    const PropMesh &tree = *catalog.find("tree");
    EXPECT_EQ(tree.file, std::filesystem::path("meshes/tree.glb"));
    EXPECT_EQ(tree.tint_node, "leaves");
    ASSERT_EQ(tree.tints.size(), 1U);
    EXPECT_FLOAT_EQ(tree.tints[0].y(), 0.8F);
    const PropMesh &hut = *catalog.find("hut");
    EXPECT_FLOAT_EQ(hut.extent_m, 12.0F);
    EXPECT_EQ(hut.paint_node, "paint");
    const GroundCover &cover = *catalog.groundCover();
    EXPECT_DOUBLE_EQ(cover.lawn_short.scale_max, 1.2);
    EXPECT_DOUBLE_EQ(cover.lawn_long.scale_min, 1.0) << "a clump without a scale range keeps its size";
    EXPECT_EQ(cover.flowers[0].spawn_label, "red");
    EXPECT_DOUBLE_EQ(cover.tall_radius_m, 100.0);
}

TEST(PropCatalogTest, GroundCoverIsOptional) {
    nlohmann::json json = minimal();
    json.erase("ground_cover");
    const PropCatalog catalog = PropCatalog::parse(json, ".").expect("the catalog parses");
    EXPECT_FALSE(catalog.groundCover());
    EXPECT_TRUE(loadProps("").expect("no file is an empty catalog").size() == 0U);
}

TEST(PropCatalogTest, RejectsWhatNoMeshOrPropBacks) {
    const auto rejects = [](const nlohmann::json &json, const std::string &says) {
        auto parsed = PropCatalog::parse(json, ".");
        ASSERT_FALSE(parsed) << says;
        EXPECT_NE(parsed.unwrap_err().find(says), std::string::npos) << parsed.unwrap_err();
    };
    nlohmann::json json = minimal();
    json["props"]["tree"]["tint"]["set"] = "blue";
    rejects(json, "no tint set blue");
    json = minimal();
    json["ground_cover"]["tall"]["prop"] = "reed";
    rejects(json, "reed, which is no prop");
    json = minimal();
    json["ground_cover"]["flowers"].push_back({{"prop", "flower"}, {"spawn_label", "red"}});
    rejects(json, "two ground cover flowers are spawned as red");
    json = minimal();
    json["ground_cover"]["lawn_short"]["scale"] = {1.2, 0.8};
    rejects(json, "ordered scale range");
    json = minimal();
    json["props"]["hut"]["extent_m"] = -1;
    rejects(json, "non-negative");
    json = minimal();
    json["ground_cover"].erase("lawn_long");
    rejects(json, "lawn_long is missing");
}

TEST(PropCatalogTest, LoadRejectsAMissingMesh) {
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / "vernon_prop_catalog_test";
    std::filesystem::create_directories(dir);
    const std::filesystem::path file = dir / "props.json";
    {
        std::ofstream out(file);
        out << R"({"props": {"ghost": {"mesh": "ghost.glb"}}})";
    }
    auto loaded = PropCatalog::load(file);
    std::filesystem::remove(file);
    ASSERT_FALSE(loaded);
    EXPECT_NE(loaded.unwrap_err().find("the mesh of ghost does not exist"), std::string::npos) << loaded.unwrap_err();
}

} // namespace
} // namespace vernon
