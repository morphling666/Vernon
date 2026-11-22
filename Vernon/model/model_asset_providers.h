#ifndef VERNON_SCENE_MODEL_ASSET_PROVIDERS_H
#define VERNON_SCENE_MODEL_ASSET_PROVIDERS_H

#include "asset/artifact_provider.h"
#include "asset/asset_service.h"
#include "model/model_artifact.h"

#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>

namespace vernon {

using MeshAssetProvider = ArtifactAssetProvider<MeshAsset>;
using TetMeshAssetProvider = ArtifactAssetProvider<TetMeshAsset>;
using PolylineAssetProvider = ArtifactAssetProvider<PolylineAsset>;
using SkeletonAssetProvider = ArtifactAssetProvider<SkeletonAsset>;
using AnimationAssetProvider = ArtifactAssetProvider<AnimationAsset>;

/// Serves cooked prefabs, and imports model files into transient ones.
class PrefabAssetProvider final : public ArtifactAssetProvider<PrefabAsset> {
public:
    void clear() override {
        ArtifactAssetProvider::clear();
        imports_.clear();
    }

    /// The prefab of the model file at `path`, imported (`importFile`) on its first import since the provider was
    /// cleared and inserted as `transient/model/<hash of the path>`.
    Result<asset::AssetHandle<PrefabAsset>, std::string> import(const std::filesystem::path &path);
    /// Builds `scene`'s materials and inserts them and the assets the scene splits into (`splitScene`) into their
    /// providers, the prefab as `id`.
    Result<asset::AssetHandle<PrefabAsset>, std::string> insertScene(const ImportedScene &scene, asset::AssetId id);

private:
    std::unordered_map<std::string, asset::AssetHandle<PrefabAsset>> imports_;
};

/// The prefab of the model file at `path`, through the registered `PrefabAssetProvider`.
Result<asset::AssetHandle<PrefabAsset>, std::string> importModel(const std::filesystem::path &path);
/// `scene` as the prefab `id`, through the registered `PrefabAssetProvider`.
Result<asset::AssetHandle<PrefabAsset>, std::string> insertModel(const ImportedScene &scene, asset::AssetId id);

Result<Unit, std::string> addSceneAssetProviders(asset::AssetServiceConfig &config);

} // namespace vernon

#endif
