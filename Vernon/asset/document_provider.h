#ifndef VERNON_ASSET_DOCUMENT_PROVIDER_H
#define VERNON_ASSET_DOCUMENT_PROVIDER_H

#include "asset/asset_document.h"
#include "asset/asset_provider.h"

#include <algorithm>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon {

/// Specialized for each authored asset type with its file `suffix` and a `parse` reading a document into the asset's
/// id and the asset.
template <typename T> struct DocumentType;

/// Serves authored assets of one type: every `*<suffix>` document under a mounted root, parsed when it is mounted.
/// Inserted assets resolve until cleared; clearing keeps what is mounted.
template <typename T> class DocumentAssetProvider : public asset::TypedAssetProvider<T> {
public:
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override {
        const std::string suffix(DocumentType<T>::suffix);
        if (!std::filesystem::is_directory(asset_root)) {
            return Err(suffix + " asset root does not exist: " + asset_root.string());
        }
        std::vector<std::filesystem::path> files;
        std::error_code error;
        for (std::filesystem::recursive_directory_iterator iterator(asset_root, error), end; iterator != end;
             iterator.increment(error)) {
            if (error) {
                return Err("Failed to scan asset root " + asset_root.string() + ": " + error.message());
            }
            const std::string name = iterator->path().filename().string();
            if (iterator->is_regular_file() && name.size() > suffix.size() &&
                name.compare(name.size() - suffix.size(), suffix.size(), suffix) == 0) {
                files.push_back(iterator->path());
            }
        }
        std::sort(files.begin(), files.end());
        std::unordered_map<std::string, std::shared_ptr<T>> found;
        for (const std::filesystem::path &file : files) {
            auto document = asset::readDocument(file);
            if (!document) {
                return Err(std::move(document).unwrap_err());
            }
            auto parsed = DocumentType<T>::parse(document.unwrap());
            if (!parsed) {
                return Err(file.string() + ": " + parsed.unwrap_err());
            }
            auto [id, asset] = std::move(parsed).unwrap();
            if (assets_.count(id.string()) != 0 ||
                !found.emplace(id.string(), std::make_shared<T>(std::move(asset))).second) {
                return Err("Duplicate " + suffix + " asset id: " + id.string());
            }
        }
        assets_.merge(found);
        return Ok(unit);
    }

    Result<asset::AssetHandle<T>, std::string> load(const asset::AssetId &asset_id) override {
        for (const auto *assets : {&assets_, &inserted_}) {
            if (const auto found = assets->find(asset_id.string()); found != assets->end()) {
                return Ok(asset::AssetHandle<T>(asset_id, found->second));
            }
        }
        return Err("Unknown " + std::string(DocumentType<T>::suffix) + " asset id: " + asset_id.string());
    }

    Result<Unit, std::string> validate() const override {
        for (const auto *assets : {&assets_, &inserted_}) {
            for (const auto &[id, asset] : *assets) {
                if (asset == nullptr) {
                    return Err(std::string(DocumentType<T>::suffix) + " provider holds a null asset " + id);
                }
                if (auto valid = asset->validate(); !valid) {
                    return Err(id + ": " + valid.unwrap_err());
                }
            }
        }
        return Ok(unit);
    }

    void clear() override { inserted_.clear(); }
    void shutdown() override {
        clear();
        assets_.clear();
    }

    /// Makes `asset` loadable as `asset_id`, which no mounted document may be.
    Result<asset::AssetHandle<T>, std::string> insert(asset::AssetId asset_id, T asset) {
        if (auto valid = asset_id.validate(); !valid) {
            return Err(std::move(valid).unwrap_err());
        }
        if (assets_.count(asset_id.string()) != 0) {
            return Err("cannot insert " + asset_id.string() + ", which a mounted document is");
        }
        if (auto valid = asset.validate(); !valid) {
            return Err(asset_id.string() + ": " + valid.unwrap_err());
        }
        auto shared = std::make_shared<T>(std::move(asset));
        inserted_[asset_id.string()] = shared;
        return Ok(asset::AssetHandle<T>(std::move(asset_id), std::move(shared)));
    }

private:
    std::unordered_map<std::string, std::shared_ptr<T>> assets_;
    std::unordered_map<std::string, std::shared_ptr<T>> inserted_;
};

} // namespace vernon

#endif
