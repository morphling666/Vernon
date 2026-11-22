#include "model/model_asset_providers.h"

#include "model/import/importer.h"
#include "model/model.h"
#include "render/material/asset/material_provider.h"

#include <functional>
#include <system_error>

namespace vernon {

namespace {

template <typename Provider, typename T>
Result<Unit, std::string> insertAll(std::vector<std::pair<asset::AssetId, T>> &assets) {
    auto provider = asset::AssetService::provider<Provider>();
    if (!provider) {
        return Err(std::move(provider).unwrap_err());
    }
    for (auto &[id, asset] : assets) {
        if (auto inserted = provider.unwrap().get().insert(id, std::move(asset)); !inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
    }
    return Ok(unit);
}

} // namespace

Result<asset::AssetHandle<PrefabAsset>, std::string> PrefabAssetProvider::import(const std::filesystem::path &path) {
    std::error_code error;
    const std::filesystem::path canonical = std::filesystem::weakly_canonical(path, error);
    const std::string key = (error ? path.lexically_normal() : canonical).generic_string();
    if (const auto imported = imports_.find(key); imported != imports_.end()) {
        return Ok(imported->second);
    }
    auto scene = importFile(path);
    if (!scene) {
        return Err(std::move(scene).unwrap_err());
    }
    auto prefab =
        insertScene(scene.unwrap(), asset::AssetId("transient/model/" + std::to_string(std::hash<std::string>{}(key))));
    if (!prefab) {
        return Err(path.string() + ": " + prefab.unwrap_err());
    }
    imports_.emplace(key, prefab.unwrap());
    return prefab;
}

Result<asset::AssetHandle<PrefabAsset>, std::string> PrefabAssetProvider::insertScene(const ImportedScene &scene,
                                                                                      asset::AssetId id) {
    auto materials = asset::AssetService::provider<render::material::MaterialInstanceProvider>();
    if (!materials) {
        return Err(std::move(materials).unwrap_err());
    }
    std::vector<asset::AssetId> material_ids;
    for (const ImportedMaterial &material : scene.materials) {
        auto built = buildMaterial(material);
        if (!built) {
            return Err(std::move(built).unwrap_err());
        }
        auto inserted = materials.unwrap().get().insert(std::move(built).unwrap());
        if (!inserted) {
            return Err(std::move(inserted).unwrap_err());
        }
        material_ids.push_back(inserted.unwrap().id());
    }
    auto split = splitScene(scene, id, material_ids);
    if (!split) {
        return Err(std::move(split).unwrap_err());
    }
    ModelAssets &model = split.unwrap();
    if (auto meshes = insertAll<MeshAssetProvider>(model.meshes); !meshes) {
        return Err(std::move(meshes).unwrap_err());
    }
    if (auto skeletons = insertAll<SkeletonAssetProvider>(model.skeletons); !skeletons) {
        return Err(std::move(skeletons).unwrap_err());
    }
    if (auto animations = insertAll<AnimationAssetProvider>(model.animations); !animations) {
        return Err(std::move(animations).unwrap_err());
    }
    return insert(std::move(id), std::move(model.prefab));
}

Result<asset::AssetHandle<PrefabAsset>, std::string> importModel(const std::filesystem::path &path) {
    auto provider = asset::AssetService::provider<PrefabAssetProvider>();
    if (!provider) {
        return Err("cannot import " + path.string() + ": " + provider.unwrap_err());
    }
    return provider.unwrap().get().import(path);
}

Result<asset::AssetHandle<PrefabAsset>, std::string> insertModel(const ImportedScene &scene, asset::AssetId id) {
    auto provider = asset::AssetService::provider<PrefabAssetProvider>();
    if (!provider) {
        return Err("cannot insert " + id.string() + ": " + provider.unwrap_err());
    }
    return provider.unwrap().get().insertScene(scene, std::move(id));
}

Result<Unit, std::string> addSceneAssetProviders(asset::AssetServiceConfig &config) {
    config.addProvider<MeshAssetProvider>();
    config.addProvider<TetMeshAssetProvider>();
    config.addProvider<PolylineAssetProvider>();
    config.addProvider<SkeletonAssetProvider>();
    config.addProvider<AnimationAssetProvider>();
    config.addProvider<PrefabAssetProvider>();
    return Ok(unit);
}

} // namespace vernon
