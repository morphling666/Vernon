#include "render/asset/shader/compiled_shader_bundle.h"

#include <gtest/gtest.h>
#include <nlohmann/json.hpp>

#include <chrono>
#include <fstream>

namespace vernon::render {
namespace {

class TemporaryShaderAssetRoot {
public:
    TemporaryShaderAssetRoot() {
        const auto suffix = std::chrono::steady_clock::now().time_since_epoch().count();
        path = std::filesystem::temp_directory_path() / ("vernon_shader_asset_" + std::to_string(suffix));
        std::filesystem::create_directories(path);
    }

    ~TemporaryShaderAssetRoot() { std::filesystem::remove_all(path); }

    TemporaryShaderAssetRoot(const TemporaryShaderAssetRoot &) = delete;
    TemporaryShaderAssetRoot &operator=(const TemporaryShaderAssetRoot &) = delete;
    TemporaryShaderAssetRoot(TemporaryShaderAssetRoot &&) = delete;
    TemporaryShaderAssetRoot &operator=(TemporaryShaderAssetRoot &&) = delete;

    std::filesystem::path writeBundle(const std::string &asset_id = "shaders/runtime",
                                      const std::string &directory_name = "runtime") const {
        const nlohmann::json artifacts = {
            {{"entry_point", "runtime_vertex"},
             {"stage", "vertex"},
             {"target", "opengl"},
             {"format", "glsl"},
             {"filename", "runtime_vertex.vert.glsl"}},
            {{"entry_point", "runtime_fragment"},
             {"stage", "fragment"},
             {"target", "opengl"},
             {"format", "glsl"},
             {"filename", "runtime_fragment.frag.glsl"}},
        };
        const nlohmann::json entries = {
            {{"name", "runtime_vertex"},
             {"stage", "vertex"},
             {"arguments", nlohmann::json::array()},
             {"results", nlohmann::json::array()}},
            {{"name", "runtime_fragment"},
             {"stage", "fragment"},
             {"arguments", nlohmann::json::array()},
             {"results", nlohmann::json::array()}},
        };
        const nlohmann::json bundle = {
            {"schema_version", compiled_shader_bundle_version},
            {"type", "compiled_shader_bundle"},
            {"id", asset_id},
            {"target", "opengl"},
            {"reflection",
             {{"schema_version", shader_reflection_version},
              {"target", "opengl"},
              {"target_options", {{"glsl_version", 330}}},
              {"module_hash", "0123456789ABCDEF"},
              {"dependencies",
               {{{"path", "runtime_shader.py"},
                 {"sha256", "e89941ef35e8866154410a28287740f9fe578bf701c11a77760879ef8cf6d7ff"}}}},
              {"entries", entries},
              {"artifacts", artifacts}}},
        };
        const auto bundle_path = path / directory_name;
        std::filesystem::create_directories(bundle_path);
        std::ofstream output(bundle_path / "shader.json");
        output << bundle.dump(2);
        std::ofstream vertex_output(bundle_path / "runtime_vertex.vert.glsl");
        vertex_output << "#version 330\nvoid main(){gl_Position=vec4(0.0);}\n";
        std::ofstream fragment_output(bundle_path / "runtime_fragment.frag.glsl");
        fragment_output << "#version 330\nout vec4 c;void main(){c=vec4(1.0);}\n";
        return bundle_path;
    }

    std::filesystem::path writeVariantBundle() const {
        const auto bundle_path = path / "variant";
        std::filesystem::create_directories(bundle_path / "stages");
        const std::string fragment_id(64, 'f');
        const std::string static_id(64, '0');
        const std::string instance_id(64, '1');
        auto stage = [](const std::string &stage_id, const std::string &entry, const std::string &stage_name,
                        const std::string &filename) {
            return nlohmann::json{{"id", stage_id},      {"module", "shader_modules/variant"},
                                  {"entry", entry},      {"stage", stage_name},
                                  {"target", "opengl"},  {"format", "glsl"},
                                  {"filename", filename}};
        };
        const std::string fragment_file = "stages/" + fragment_id + ".fragment.glsl";
        const std::string static_file = "stages/" + static_id + ".vertex.glsl";
        const std::string instance_file = "stages/" + instance_id + ".vertex.glsl";
        const nlohmann::json bundle = {
            {"schema_version", 2},
            {"type", "compiled_shader_bundle"},
            {"id", "shaders/variant"},
            {"target", "opengl"},
            {"target_options", {{"glsl_version", 330}}},
            {"content_hash", std::string(64, 'a')},
            {"features", {"INSTANCE"}},
            {"variants",
             {{{"key", nlohmann::json::array()}, {"stages", {{"vertex", static_id}, {"fragment", fragment_id}}}},
              {{"key", {"INSTANCE"}}, {"stages", {{"vertex", instance_id}, {"fragment", fragment_id}}}}}},
            {"stage_artifacts",
             {{fragment_id, stage(fragment_id, "fragment_main", "fragment", fragment_file)},
              {static_id, stage(static_id, "vertex_main", "vertex", static_file)},
              {instance_id, stage(instance_id, "vertex_main", "vertex", instance_file)}}},
        };
        std::ofstream(bundle_path / "shader.json") << bundle.dump(2);
        std::ofstream(bundle_path / fragment_file) << "#version 330\nvoid main(){}\n";
        std::ofstream(bundle_path / static_file) << "#version 330\nvoid main(){gl_Position=vec4(0.0);}\n";
        std::ofstream(bundle_path / instance_file) << "#version 330\nvoid main(){gl_Position=vec4(1.0);}\n";
        return bundle_path;
    }

    std::filesystem::path path;
};

TEST(ShaderAssetTest, ParsesCompilerBundleWithoutGraphicsContext) {
    TemporaryShaderAssetRoot root;
    auto parsed = parseCompiledShaderBundle(root.writeBundle());
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const CompiledShaderBundle bundle = std::move(parsed).unwrap();
    EXPECT_EQ(bundle.id, "shaders/runtime");
    EXPECT_EQ(bundle.target, "opengl");
    EXPECT_EQ(bundle.glsl_version, 330);
    EXPECT_EQ(bundle.vertex_entry, "runtime_vertex");
    EXPECT_EQ(bundle.fragment_entry, "runtime_fragment");
    EXPECT_NE(bundle.vertex_source.find("gl_Position"), std::string::npos);
    EXPECT_EQ(bundle.dependencies.size(), 1);
    EXPECT_TRUE(bundle.validate());
}

TEST(ShaderAssetTest, RegistryRejectsDuplicateIdsAndCorruptArtifacts) {
    TemporaryShaderAssetRoot root;
    root.writeBundle();
    root.writeBundle("shaders/runtime", "duplicate");

    ShaderAssetRegistry registry(root.path);
    auto scanned = registry.scan();
    ASSERT_FALSE(scanned);
    EXPECT_NE(scanned.unwrap_err().find("Duplicate"), std::string::npos);

    TemporaryShaderAssetRoot corrupt_root;
    const auto path = corrupt_root.writeBundle();
    std::filesystem::remove(path / "runtime_fragment.frag.glsl");
    EXPECT_FALSE(parseCompiledShaderBundle(path));
}

TEST(ShaderAssetTest, ResolvesExactVariantAndSharesStageArtifacts) {
    TemporaryShaderAssetRoot root;
    auto parsed = parseCompiledShaderBundle(root.writeVariantBundle());
    ASSERT_TRUE(parsed) << parsed.unwrap_err();
    const CompiledShaderBundle bundle = std::move(parsed).unwrap();
    EXPECT_EQ(bundle.variants.size(), 2);
    EXPECT_EQ(bundle.stage_assets.size(), 3);

    auto static_variant = bundle.resolve({});
    ASSERT_TRUE(static_variant) << static_variant.unwrap_err();
    EXPECT_NE(static_variant.unwrap().vertex_source.find("vec4(0.0)"), std::string::npos);

    auto instance_variant = bundle.resolve({"INSTANCE"});
    ASSERT_TRUE(instance_variant) << instance_variant.unwrap_err();
    EXPECT_NE(instance_variant.unwrap().vertex_source.find("vec4(1.0)"), std::string::npos);
    EXPECT_EQ(static_variant.unwrap().fragment_source, instance_variant.unwrap().fragment_source);

    auto missing = bundle.resolve({"SKIN"});
    EXPECT_FALSE(missing);
    EXPECT_NE(missing.unwrap_err().find("no exact variant"), std::string::npos);
}

} // namespace
} // namespace vernon::render
