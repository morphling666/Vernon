#include "material_provider.h"

#include "asset/asset_document.h"

#include <algorithm>
#include <system_error>

namespace vernon::render::material {
namespace {

bool hasSuffix(const std::filesystem::path &path, std::string_view suffix) {
    const std::string filename = path.filename().string();
    return filename.size() >= suffix.size() &&
           filename.compare(filename.size() - suffix.size(), suffix.size(), suffix) == 0;
}

Result<std::vector<std::filesystem::path>, std::string> scan(const std::filesystem::path &asset_root,
                                                             std::string_view suffix) {
    if (!std::filesystem::is_directory(asset_root)) {
        return Err("Material asset root does not exist: " + asset_root.string());
    }
    std::vector<std::filesystem::path> files;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(asset_root, error), end; iterator != end;
         iterator.increment(error)) {
        if (error) {
            return Err("Failed to scan material asset root: " + error.message());
        }
        if (iterator->is_regular_file() && hasSuffix(iterator->path(), suffix)) {
            files.push_back(iterator->path());
        }
    }
    std::sort(files.begin(), files.end());
    return Ok(std::move(files));
}

} // namespace

Result<Unit, std::string> MaterialAssetProvider::mount(const std::filesystem::path &asset_root) {
    auto files = scan(asset_root, ".material.json");
    if (!files) {
        return Err(std::move(files).unwrap_err());
    }
    for (const std::filesystem::path &file : files.unwrap()) {
        auto json = asset::readDocument(file);
        if (!json) {
            return Err(std::move(json).unwrap_err());
        }
        auto material = Material::parse(json.unwrap());
        if (!material) {
            return Err(file.string() + ": " + material.unwrap_err());
        }
        const std::string id = material.unwrap().id().string();
        if (materials_.count(id) != 0) {
            return Err("Duplicate Material asset id: " + id);
        }
        materials_[id] = std::make_shared<Material>(std::move(material).unwrap());
    }
    return Ok(unit);
}

Result<asset::AssetHandle<Material>, std::string> MaterialAssetProvider::load(const asset::AssetId &asset_id) {
    const auto found = materials_.find(asset_id.string());
    if (found == materials_.end()) {
        return Err("Unknown Material asset id: " + asset_id.string());
    }
    return Ok(asset::AssetHandle<Material>(asset_id, found->second));
}

Result<Unit, std::string> MaterialAssetProvider::validate() const {
    for (const auto &[id, material] : materials_) {
        if (material == nullptr || material->id().string() != id) {
            return Err("Material provider contains an invalid asset");
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> MaterialInstanceProvider::mount(const std::filesystem::path &asset_root) {
    auto files = scan(asset_root, ".material_instance.json");
    if (!files) {
        return Err(std::move(files).unwrap_err());
    }
    for (const std::filesystem::path &file : files.unwrap()) {
        auto json = asset::readDocument(file);
        if (!json) {
            return Err(std::move(json).unwrap_err());
        }
        auto desc = MaterialInstanceDesc::parse(json.unwrap());
        if (!desc) {
            return Err(file.string() + ": " + desc.unwrap_err());
        }
        const std::string id = desc.unwrap().id.string();
        if (descs_.count(id) != 0) {
            return Err("Duplicate MaterialInstance asset id: " + id);
        }
        descs_.emplace(id, std::move(desc).unwrap());
    }
    return Ok(unit);
}

Result<asset::AssetHandle<MaterialInstance>, std::string>
MaterialInstanceProvider::load(const asset::AssetId &asset_id) {
    std::vector<std::string> chain;
    auto instance = resolve(asset_id, chain);
    if (!instance) {
        return Err(std::move(instance).unwrap_err());
    }
    return Ok(asset::AssetHandle<MaterialInstance>(asset_id, std::move(instance).unwrap()));
}

Result<std::shared_ptr<MaterialInstance>, std::string>
MaterialInstanceProvider::resolve(const asset::AssetId &asset_id, std::vector<std::string> &chain) {
    const std::string &id = asset_id.string();
    const auto cached = instances_.find(id);
    if (cached != instances_.end()) {
        return Ok(cached->second);
    }
    if (std::find(chain.begin(), chain.end(), id) != chain.end()) {
        return Err("MaterialInstance parent chain is cyclic at " + id);
    }
    auto material = asset::AssetService::load<Material>(asset_id);
    const auto desc = descs_.find(id);
    if (desc != descs_.end() && material) {
        return Err("Asset id names both a Material and a MaterialInstance: " + id);
    }
    std::shared_ptr<MaterialInstance> instance;
    if (desc == descs_.end()) {
        if (!material) {
            return Err("Unknown MaterialInstance asset id: " + id + " (" + material.unwrap_err() + ")");
        }
        instance = std::make_shared<MaterialInstance>(MaterialInstance::of(std::move(material).unwrap()));
    } else {
        chain.push_back(id);
        auto parent = resolve(desc->second.parent, chain);
        if (!parent) {
            return Err(std::move(parent).unwrap_err());
        }
        auto derived = MaterialInstance::derive(asset_id, *parent.unwrap(), desc->second.parameters);
        if (!derived) {
            return Err(std::move(derived).unwrap_err());
        }
        instance = std::make_shared<MaterialInstance>(std::move(derived).unwrap());
    }
    instances_[id] = instance;
    return Ok(std::move(instance));
}

Result<Unit, std::string> MaterialInstanceProvider::validate() const {
    for (const auto &[id, desc] : descs_) {
        if (desc.id.string() != id) {
            return Err("MaterialInstance provider contains an invalid description");
        }
    }
    for (const auto &[id, instance] : instances_) {
        if (instance == nullptr || instance->id().string() != id || !instance->materialHandle()) {
            return Err("MaterialInstance provider contains an invalid asset");
        }
    }
    return Ok(unit);
}

Result<asset::AssetHandle<MaterialInstance>, std::string> MaterialInstanceProvider::insert(MaterialInstance instance) {
    const asset::AssetId id = instance.id();
    if (descs_.count(id.string()) != 0 || asset::AssetService::load<Material>(id)) {
        return Err("cannot insert " + id.string() + ", which a mounted asset is");
    }
    auto &stored = instances_[id.string()];
    if (stored == nullptr) {
        stored = std::make_shared<MaterialInstance>(std::move(instance));
    }
    return Ok(asset::AssetHandle<MaterialInstance>(id, stored));
}

void MaterialInstanceProvider::clear() {
    instances_.clear();
    descs_.clear();
}

Result<Unit, std::string> addMaterialAssetProviders(asset::AssetServiceConfig &config) {
    config.addProvider<MaterialAssetProvider>();
    config.addProvider<MaterialInstanceProvider>();
    return Ok(unit);
}

} // namespace vernon::render::material
