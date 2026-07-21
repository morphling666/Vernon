#include "compiled_shader_bundle.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <cctype>
#include <fstream>
#include <set>
#include <system_error>

namespace vernon::render {
namespace {

const std::string *stringField(const nlohmann::json &object, const char *name) {
    const auto found = object.find(name);
    return found != object.end() && found->is_string() ? &found->get_ref<const std::string &>() : nullptr;
}

bool isSha256(const std::string &value) {
    if (value.size() != 64) {
        return false;
    }
    for (const unsigned char character : value) {
        if (!std::isxdigit(character)) {
            return false;
        }
    }
    return true;
}

Result<std::string, std::string> readStageSource(const std::filesystem::path &bundle_path,
                                                 const std::string &filename) {
    const std::filesystem::path relative_path(filename);
    bool escapes_bundle = relative_path.empty() || relative_path.is_absolute();
    for (const auto &component : relative_path) {
        escapes_bundle = escapes_bundle || component == "..";
    }
    if (escapes_bundle) {
        return Err("Compiled shader bundle artifact path is invalid: " + filename);
    }
    std::ifstream input(bundle_path / relative_path, std::ios::binary);
    if (!input) {
        return Err("Compiled shader bundle is missing reflected artifact '" + filename + "'");
    }
    return Ok(std::string((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>()));
}

CompiledShaderBundleResult parseVariantBundle(const nlohmann::json &root, const std::filesystem::path &path) {
    const std::string *type = stringField(root, "type");
    const std::string *id = stringField(root, "id");
    const std::string *target = stringField(root, "target");
    const std::string *content_hash = stringField(root, "content_hash");
    const auto features = root.find("features");
    const auto variants = root.find("variants");
    const auto stage_artifacts = root.find("stage_artifacts");
    if (type == nullptr || *type != "compiled_shader_bundle" || id == nullptr || target == nullptr ||
        content_hash == nullptr || features == root.end() || !features->is_array() || variants == root.end() ||
        !variants->is_array() || stage_artifacts == root.end() || !stage_artifacts->is_object()) {
        return Err("Compiled shader variant bundle header is invalid: " + path.string());
    }

    CompiledShaderBundle bundle;
    bundle.id = *id;
    bundle.target = *target;
    bundle.content_hash = *content_hash;
    bundle.bundle_path = path;
    const auto target_options = root.find("target_options");
    if (target_options != root.end() && target_options->is_object()) {
        const auto version = target_options->find("glsl_version");
        if (version != target_options->end() && version->is_number_unsigned()) {
            bundle.glsl_version = version->get<u32>();
        }
    }
    for (const nlohmann::json &feature : *features) {
        if (!feature.is_string()) {
            return Err("Compiled shader bundle feature name is invalid");
        }
        bundle.features.push_back(feature.get<std::string>());
    }
    for (const auto &[stage_id, value] : stage_artifacts->items()) {
        if (!value.is_object()) {
            return Err("Compiled shader bundle stage artifact is invalid");
        }
        const std::string *record_id = stringField(value, "id");
        const std::string *module = stringField(value, "module");
        const std::string *entry = stringField(value, "entry");
        const std::string *stage = stringField(value, "stage");
        const std::string *artifact_target = stringField(value, "target");
        const std::string *format = stringField(value, "format");
        const std::string *filename = stringField(value, "filename");
        if (record_id == nullptr || *record_id != stage_id || module == nullptr || entry == nullptr ||
            stage == nullptr || artifact_target == nullptr || format == nullptr || filename == nullptr) {
            return Err("Compiled shader bundle stage artifact fields are invalid");
        }
        auto source = readStageSource(path, *filename);
        if (!source) {
            return Err(std::move(source).unwrap_err());
        }
        bundle.stage_assets.emplace(stage_id, ShaderStageAsset{stage_id, *module, *entry, *stage, *artifact_target,
                                                               *format, *filename, std::move(source).unwrap()});
    }
    for (const nlohmann::json &value : *variants) {
        if (!value.is_object()) {
            return Err("Compiled shader bundle variant is invalid");
        }
        const auto key = value.find("key");
        const auto stages = value.find("stages");
        if (key == value.end() || !key->is_array() || stages == value.end() || !stages->is_object()) {
            return Err("Compiled shader bundle variant fields are invalid");
        }
        ShaderVariantAsset variant;
        for (const nlohmann::json &feature : *key) {
            if (!feature.is_string()) {
                return Err("Compiled shader variant key is invalid");
            }
            variant.key.push_back(feature.get<std::string>());
        }
        for (const auto &[stage, stage_id_value] : stages->items()) {
            if (!stage_id_value.is_string()) {
                return Err("Compiled shader variant stage id is invalid");
            }
            variant.stages.emplace(stage, stage_id_value.get<std::string>());
        }
        bundle.variants.push_back(std::move(variant));
    }
    auto valid = bundle.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err() + ": " + path.string());
    }
    return Ok(std::move(bundle));
}

} // namespace

Result<Unit, std::string> CompiledShaderBundle::validate() const {
    if (id.empty()) {
        return Err("Compiled shader bundle id is empty");
    }
    if (target != "opengl") {
        return Err("Vernon currently supports only OpenGL compiled shader bundles");
    }
    if (!variants.empty()) {
        if (content_hash.empty()) {
            return Err("Compiled shader variant bundle content hash is empty");
        }
        if (!std::is_sorted(features.begin(), features.end()) ||
            std::adjacent_find(features.begin(), features.end()) != features.end()) {
            return Err("Compiled shader bundle feature declarations are not canonical");
        }
        for (const auto &[stage_id, stage] : stage_assets) {
            if (stage_id != stage.id || stage.entry.empty() || stage.source.empty() || stage.target != target ||
                stage.format != "glsl" || (stage.stage != "vertex" && stage.stage != "fragment")) {
                return Err("Compiled shader bundle contains an invalid shared stage artifact");
            }
        }
        std::set<std::vector<std::string>> variant_keys;
        for (const ShaderVariantAsset &variant : variants) {
            if (!std::is_sorted(variant.key.begin(), variant.key.end()) ||
                std::adjacent_find(variant.key.begin(), variant.key.end()) != variant.key.end() ||
                !variant_keys.insert(variant.key).second || variant.stages.count("vertex") != 1 ||
                variant.stages.count("fragment") != 1) {
                return Err("Compiled shader bundle contains an invalid variant mapping");
            }
            for (const std::string &feature : variant.key) {
                if (!std::binary_search(features.begin(), features.end(), feature)) {
                    return Err("Compiled shader variant uses an undeclared feature");
                }
            }
            for (const auto &[stage, stage_id] : variant.stages) {
                const auto found = stage_assets.find(stage_id);
                if (found == stage_assets.end() || found->second.stage != stage) {
                    return Err("Compiled shader variant references an invalid stage artifact");
                }
            }
        }
    } else {
        if (module_hash.empty()) {
            return Err("Compiled shader bundle module hash is empty");
        }
        if (vertex_entry.empty() || fragment_entry.empty() || vertex_source.empty() || fragment_source.empty()) {
            return Err("Compiled shader bundle requires one vertex and one fragment artifact");
        }
    }
    for (const ShaderSourceDependency &dependency : dependencies) {
        if (dependency.path.empty() || !isSha256(dependency.sha256)) {
            return Err("Compiled shader bundle contains an invalid source dependency");
        }
    }
    for (const ShaderArtifactReflection &artifact : artifacts) {
        if (artifact.entry_point.empty() || artifact.filename.empty() || artifact.target != target ||
            artifact.format != "glsl" || (artifact.stage != "vertex" && artifact.stage != "fragment")) {
            return Err("Compiled shader bundle contains invalid artifact reflection");
        }
    }
    return Ok(unit);
}

Result<ResolvedShaderVariant, std::string>
CompiledShaderBundle::resolve(const std::set<std::string> &enabled_features) const {
    if (variants.empty()) {
        if (!enabled_features.empty()) {
            return Err("Legacy compiled shader bundle has no feature variants");
        }
        return Ok(ResolvedShaderVariant{{}, vertex_entry, fragment_entry, vertex_source, fragment_source});
    }
    const std::vector<std::string> key(enabled_features.begin(), enabled_features.end());
    const auto found = std::find_if(variants.begin(), variants.end(),
                                    [&](const ShaderVariantAsset &variant) { return variant.key == key; });
    if (found == variants.end()) {
        std::string message = "Compiled shader bundle has no exact variant for features:";
        for (const std::string &feature : key) {
            message += " " + feature;
        }
        return Err(std::move(message));
    }
    const ShaderStageAsset &vertex = stage_assets.at(found->stages.at("vertex"));
    const ShaderStageAsset &fragment = stage_assets.at(found->stages.at("fragment"));
    return Ok(ResolvedShaderVariant{key, vertex.entry, fragment.entry, vertex.source, fragment.source});
}

CompiledShaderBundleResult parseCompiledShaderBundle(const std::filesystem::path &path) {
    if (!std::filesystem::is_directory(path)) {
        return Err("Compiled shader bundle is not a directory: " + path.string());
    }
    const std::filesystem::path manifest_path = path / "shader.json";
    std::ifstream input(manifest_path, std::ios::binary);
    if (!input) {
        return Err("Cannot open compiled shader bundle manifest: " + manifest_path.string());
    }
    const std::string bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    const nlohmann::json root = nlohmann::json::parse(bytes, nullptr, false);
    if (root.is_discarded() || !root.is_object()) {
        return Err("Compiled shader bundle is not valid JSON: " + path.string());
    }
    const auto schema = root.find("schema_version");
    if (schema != root.end() && schema->is_number_unsigned() && schema->get<u32>() == 2) {
        return parseVariantBundle(root, path);
    }
    const std::string *type = stringField(root, "type");
    const std::string *id = stringField(root, "id");
    const std::string *target = stringField(root, "target");
    if (schema == root.end() || !schema->is_number_unsigned() || schema->get<u32>() != compiled_shader_bundle_version ||
        type == nullptr || *type != "compiled_shader_bundle" || id == nullptr || target == nullptr) {
        return Err("Compiled shader bundle header is invalid: " + path.string());
    }

    const auto reflection = root.find("reflection");
    if (reflection == root.end() || !reflection->is_object()) {
        return Err("Compiled shader bundle is missing reflection: " + path.string());
    }
    const auto reflection_schema = reflection->find("schema_version");
    const std::string *reflection_target = stringField(*reflection, "target");
    const std::string *module_hash = stringField(*reflection, "module_hash");
    if (reflection_schema == reflection->end() || !reflection_schema->is_number_unsigned() ||
        reflection_schema->get<u32>() != shader_reflection_version || reflection_target == nullptr ||
        *reflection_target != *target || module_hash == nullptr) {
        return Err("Compiled shader bundle reflection header is invalid: " + path.string());
    }

    CompiledShaderBundle bundle;
    bundle.id = *id;
    bundle.target = *target;
    bundle.module_hash = *module_hash;
    bundle.bundle_path = path;

    const auto target_options = reflection->find("target_options");
    if (target_options != reflection->end() && target_options->is_object()) {
        const auto version = target_options->find("glsl_version");
        if (version != target_options->end() && version->is_number_unsigned()) {
            bundle.glsl_version = version->get<u32>();
        }
    }

    std::set<std::pair<std::string, std::string>> reflected_entries;
    const auto entries = reflection->find("entries");
    if (entries == reflection->end() || !entries->is_array()) {
        return Err("Compiled shader bundle reflection has no entry table: " + path.string());
    }
    for (const nlohmann::json &entry : *entries) {
        if (!entry.is_object()) {
            return Err("Compiled shader bundle entry reflection is invalid: " + path.string());
        }
        const std::string *name = stringField(entry, "name");
        const std::string *stage = stringField(entry, "stage");
        if (name == nullptr || stage == nullptr || !reflected_entries.emplace(*name, *stage).second) {
            return Err("Compiled shader bundle entry reflection is invalid: " + path.string());
        }
    }

    const auto dependencies = reflection->find("dependencies");
    if (dependencies == reflection->end() || !dependencies->is_array()) {
        return Err("Compiled shader bundle reflection has no dependency table: " + path.string());
    }
    for (const nlohmann::json &dependency : *dependencies) {
        if (!dependency.is_object()) {
            return Err("Compiled shader bundle dependency is invalid: " + path.string());
        }
        const std::string *dependency_path = stringField(dependency, "path");
        const std::string *sha256 = stringField(dependency, "sha256");
        if (dependency_path == nullptr || sha256 == nullptr) {
            return Err("Compiled shader bundle dependency is invalid: " + path.string());
        }
        bundle.dependencies.push_back({*dependency_path, *sha256});
    }

    const auto artifacts = reflection->find("artifacts");
    if (artifacts == reflection->end() || !artifacts->is_array()) {
        return Err("Compiled shader bundle reflection has no artifact table: " + path.string());
    }
    for (const nlohmann::json &value : *artifacts) {
        if (!value.is_object()) {
            return Err("Compiled shader bundle artifact reflection is invalid: " + path.string());
        }
        const std::string *entry_point = stringField(value, "entry_point");
        const std::string *stage = stringField(value, "stage");
        const std::string *artifact_target = stringField(value, "target");
        const std::string *format = stringField(value, "format");
        const std::string *filename = stringField(value, "filename");
        if (entry_point == nullptr || stage == nullptr || artifact_target == nullptr || format == nullptr ||
            filename == nullptr || reflected_entries.count({*entry_point, *stage}) == 0) {
            return Err("Compiled shader bundle artifact reflection is invalid: " + path.string());
        }
        const std::filesystem::path relative_path(*filename);
        bool escapes_bundle = relative_path.empty() || relative_path.is_absolute();
        for (const auto &component : relative_path) {
            escapes_bundle = escapes_bundle || component == "..";
        }
        if (escapes_bundle) {
            return Err("Compiled shader bundle artifact path is invalid: " + *filename);
        }
        const std::filesystem::path artifact_path = path / relative_path;
        std::ifstream source_input(artifact_path, std::ios::binary);
        if (!source_input) {
            return Err("Compiled shader bundle is missing reflected artifact '" + *filename + "'");
        }
        const std::string source((std::istreambuf_iterator<char>(source_input)), std::istreambuf_iterator<char>());
        ShaderArtifactReflection artifact{*entry_point, *stage, *artifact_target, *format, *filename};
        bundle.artifacts.push_back(artifact);
        if (*stage == "vertex") {
            if (!bundle.vertex_entry.empty()) {
                return Err("Compiled shader bundle has multiple vertex artifacts");
            }
            bundle.vertex_entry = *entry_point;
            bundle.vertex_source = source;
        } else if (*stage == "fragment") {
            if (!bundle.fragment_entry.empty()) {
                return Err("Compiled shader bundle has multiple fragment artifacts");
            }
            bundle.fragment_entry = *entry_point;
            bundle.fragment_source = source;
        }
    }

    auto valid = bundle.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err() + ": " + path.string());
    }
    return Ok(std::move(bundle));
}

ShaderAssetRegistry::ShaderAssetRegistry(std::filesystem::path asset_root) : asset_root_(std::move(asset_root)) {}

Result<Unit, std::string> ShaderAssetRegistry::registerBundle(const std::filesystem::path &path) {
    auto parsed = parseCompiledShaderBundle(path);
    if (!parsed) {
        return Err(std::move(parsed).unwrap_err());
    }
    CompiledShaderBundle bundle = std::move(parsed).unwrap();
    if (bundles_.count(bundle.id) != 0) {
        return Err("Duplicate compiled shader asset id: " + bundle.id);
    }
    const std::string normalized = path.lexically_normal().generic_string();
    path_to_id_[normalized] = bundle.id;
    bundles_[bundle.id] = std::move(bundle);
    return Ok(unit);
}

Result<std::size_t, std::string> ShaderAssetRegistry::scan() {
    if (!std::filesystem::is_directory(asset_root_)) {
        return Err("Shader asset root does not exist: " + asset_root_.string());
    }
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(asset_root_, error), end; iterator != end;
         iterator.increment(error)) {
        if (error) {
            return Err("Failed to scan shader asset root: " + error.message());
        }
        if (!iterator->is_regular_file() || iterator->path().filename() != "shader.json") {
            continue;
        }
        auto registered = registerBundle(iterator->path().parent_path());
        if (!registered) {
            return Err(std::move(registered).unwrap_err());
        }
    }
    return Ok(bundles_.size());
}

Result<Unit, std::string> ShaderAssetRegistry::validate() const {
    for (const auto &[id, bundle] : bundles_) {
        if (id != bundle.id) {
            return Err("Shader asset registry key does not match bundle id");
        }
        auto valid = bundle.validate();
        if (!valid) {
            return valid;
        }
    }
    return Ok(unit);
}

const CompiledShaderBundle *ShaderAssetRegistry::find(const std::string &asset_id) const {
    const auto found = bundles_.find(asset_id);
    return found == bundles_.end() ? nullptr : &found->second;
}

} // namespace vernon::render
