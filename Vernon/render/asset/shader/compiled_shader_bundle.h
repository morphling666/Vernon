#ifndef VERNON_COMPILED_SHADER_BUNDLE_H
#define VERNON_COMPILED_SHADER_BUNDLE_H

#include "utils/result.hpp"
#include "utils/types.h"

#include <filesystem>
#include <map>
#include <set>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::render {

inline constexpr u32 compiled_shader_bundle_version = 1;
inline constexpr u32 shader_reflection_version = 2;

struct ShaderArtifactReflection {
    std::string entry_point;
    std::string stage;
    std::string target;
    std::string format;
    std::string filename;
};

struct ShaderSourceDependency {
    std::string path;
    std::string sha256;
};

struct ShaderStageAsset {
    std::string id;
    std::string module;
    std::string entry;
    std::string stage;
    std::string target;
    std::string format;
    std::string filename;
    std::string source;
};

struct ShaderVariantAsset {
    std::vector<std::string> key;
    std::map<std::string, std::string> stages;
};

struct ResolvedShaderVariant {
    std::vector<std::string> key;
    std::string vertex_entry;
    std::string fragment_entry;
    std::string vertex_source;
    std::string fragment_source;
};

struct CompiledShaderBundle {
    std::string id;
    std::string target;
    u32 glsl_version{0};
    std::string module_hash;
    std::vector<ShaderSourceDependency> dependencies;
    std::vector<ShaderArtifactReflection> artifacts;
    std::string vertex_entry;
    std::string fragment_entry;
    std::string vertex_source;
    std::string fragment_source;
    std::filesystem::path bundle_path;
    std::string content_hash;
    std::vector<std::string> features;
    std::unordered_map<std::string, ShaderStageAsset> stage_assets;
    std::vector<ShaderVariantAsset> variants;

    Result<Unit, std::string> validate() const;
    Result<ResolvedShaderVariant, std::string> resolve(const std::set<std::string> &enabled_features) const;
};

using CompiledShaderBundleResult = Result<CompiledShaderBundle, std::string>;

// Legacy tooling parser only. Runtime execution uses PipelineProvider and
// schema-2 *.pipeline.json assets.
CompiledShaderBundleResult parseCompiledShaderBundle(const std::filesystem::path &path);

// Legacy tooling registry only; ShaderProvider no longer scans shader.json.
class ShaderAssetRegistry {
public:
    explicit ShaderAssetRegistry(std::filesystem::path asset_root);

    Result<Unit, std::string> registerBundle(const std::filesystem::path &path);
    Result<std::size_t, std::string> scan();
    Result<Unit, std::string> validate() const;

    const CompiledShaderBundle *find(const std::string &asset_id) const;
    const std::unordered_map<std::string, CompiledShaderBundle> &bundles() const { return bundles_; }

private:
    std::filesystem::path asset_root_;
    std::unordered_map<std::string, CompiledShaderBundle> bundles_;
    std::unordered_map<std::string, std::string> path_to_id_;
};

} // namespace vernon::render

#endif
