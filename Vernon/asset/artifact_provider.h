#ifndef VERNON_ASSET_ARTIFACT_PROVIDER_H
#define VERNON_ASSET_ARTIFACT_PROVIDER_H

#include "asset/artifact.h"
#include "asset/asset_provider.h"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <unordered_map>
#include <vector>

namespace vernon {

/// Serves cooked assets of one type: a mounted root's `<id><extension>` artifact (`ArtifactType`) is the asset `id`,
/// read on its first load and kept until cleared. Inserted assets resolve until cleared too; clearing keeps what is
/// mounted.
template <typename T> class ArtifactAssetProvider : public asset::TypedAssetProvider<T> {
public:
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override {
        const std::string extension(ArtifactType<T>::extension);
        if (!std::filesystem::is_directory(asset_root)) {
            return Err(extension + " asset root does not exist: " + asset_root.string());
        }
        std::unordered_map<std::string, std::filesystem::path> found;
        std::error_code error;
        for (std::filesystem::recursive_directory_iterator iterator(asset_root, error), end; iterator != end;
             iterator.increment(error)) {
            if (error) {
                return Err("Failed to scan asset root " + asset_root.string() + ": " + error.message());
            }
            const std::filesystem::path &path = iterator->path();
            if (!iterator->is_regular_file()) {
                continue;
            }
            const std::string relative = path.lexically_relative(asset_root).generic_string();
            if (relative.size() <= extension.size() ||
                relative.compare(relative.size() - extension.size(), extension.size(), extension) != 0) {
                continue;
            }
            const std::string id = relative.substr(0, relative.size() - extension.size());
            if (files_.count(id) != 0 || !found.emplace(id, path).second) {
                return Err("Duplicate " + extension + " asset id: " + id);
            }
        }
        files_.merge(found);
        return Ok(unit);
    }

    Result<asset::AssetHandle<T>, std::string> load(const asset::AssetId &asset_id) override {
        const std::string &id = asset_id.string();
        if (const auto cached = loaded_.find(id); cached != loaded_.end()) {
            return Ok(asset::AssetHandle<T>(asset_id, cached->second));
        }
        const auto file = files_.find(id);
        if (file == files_.end()) {
            return Err("Unknown " + std::string(ArtifactType<T>::extension) + " asset id: " + id);
        }
        auto read = readArtifact<T>(file->second);
        if (!read) {
            return Err(std::move(read).unwrap_err());
        }
        auto asset = std::make_shared<T>(std::move(read).unwrap());
        loaded_.emplace(id, asset);
        return Ok(asset::AssetHandle<T>(asset_id, std::move(asset)));
    }

    Result<Unit, std::string> validate() const override {
        for (const auto &[id, asset] : loaded_) {
            if (asset == nullptr) {
                return Err(std::string(ArtifactType<T>::extension) + " provider holds a null asset " + id);
            }
            if (auto valid = asset->validate(); !valid) {
                return Err(id + ": " + valid.unwrap_err());
            }
        }
        return Ok(unit);
    }

    void clear() override { loaded_.clear(); }
    void shutdown() override {
        clear();
        files_.clear();
    }

    /// The ids of the mounted artifacts, sorted lexicographically.
    std::vector<asset::AssetId> mountedIds() const {
        std::vector<asset::AssetId> ids;
        ids.reserve(files_.size());
        for (const auto &[id, path] : files_) {
            ids.emplace_back(id);
        }
        std::sort(ids.begin(), ids.end(), [](const asset::AssetId &left, const asset::AssetId &right) {
            return left.string() < right.string();
        });
        return ids;
    }

    /// Makes `asset` loadable as `asset_id`, which no mounted artifact may be.
    Result<asset::AssetHandle<T>, std::string> insert(asset::AssetId asset_id, T asset) {
        if (auto valid = asset_id.validate(); !valid) {
            return Err(std::move(valid).unwrap_err());
        }
        if (files_.count(asset_id.string()) != 0) {
            return Err("cannot insert " + asset_id.string() + ", which a mounted artifact is");
        }
        if (auto valid = asset.validate(); !valid) {
            return Err(asset_id.string() + ": " + valid.unwrap_err());
        }
        auto shared = std::make_shared<T>(std::move(asset));
        loaded_[asset_id.string()] = shared;
        return Ok(asset::AssetHandle<T>(std::move(asset_id), std::move(shared)));
    }

private:
    std::unordered_map<std::string, std::filesystem::path> files_;
    std::unordered_map<std::string, std::shared_ptr<T>> loaded_;
};

} // namespace vernon

#endif
