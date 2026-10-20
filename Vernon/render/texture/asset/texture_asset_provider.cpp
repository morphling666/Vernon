#include "texture_asset_provider.h"

#include <fstream>
#include <iterator>

namespace vernon::render {

template <typename TextureType>
TextureAssetProvider<TextureType>::TextureAssetProvider(TextureStorage &resident_storage,
                                                        TextureStorage &virtual_storage)
    : resident_storage_(resident_storage), virtual_storage_(virtual_storage) {}

template <typename TextureType>
TextureStorage &TextureAssetProvider<TextureType>::storage(TextureStreaming streaming) const {
    return streaming == TextureStreaming::Virtual ? virtual_storage_ : resident_storage_;
}

template <typename TextureType>
Result<Unit, std::string> TextureAssetProvider<TextureType>::mount(const std::filesystem::path &asset_root) {
    auto registry = std::make_shared<CookedTextureRegistry>(asset_root);
    auto scanned = registry->scan();
    if (!scanned) {
        return Err(std::move(scanned).unwrap_err());
    }
    for (const auto &[id, descriptor] : registry->descriptors()) {
        if (id.compare(0, transient_texture_prefix.size(), transient_texture_prefix) == 0) {
            return Err("Texture id '" + id + "' in " + descriptor.manifest_path.string() +
                       " uses the transient import prefix");
        }
        for (const auto &mounted : registries_) {
            if (const CookedTextureDescriptor *existing = mounted->find(id)) {
                return Err("Duplicate texture id '" + id + "' in " + existing->manifest_path.string() + " and " +
                           descriptor.manifest_path.string());
            }
        }
    }
    registries_.push_back(std::move(registry));
    return Ok(unit);
}

template <typename TextureType>
Result<asset::AssetHandle<TextureType>, std::string>
TextureAssetProvider<TextureType>::load(const asset::AssetId &asset_id) {
    auto valid_id = asset_id.validate();
    if (!valid_id) {
        return Err(std::move(valid_id).unwrap_err());
    }
    for (const auto &registry : registries_) {
        const CookedTextureDescriptor *descriptor = registry->find(asset_id.string());
        if (descriptor == nullptr) {
            continue;
        }
        if (descriptor->dimension != dimension) {
            return Err("Texture '" + asset_id.string() + "' is " +
                       std::string(textureDimensionName(descriptor->dimension)) + ", not " +
                       std::string(textureDimensionName(dimension)));
        }
        const u64 resource_hash = descriptor->resourceHash();
        if (auto cached = cachedResource(resource_hash)) {
            return Ok(asset::AssetHandle<TextureType>(asset_id, std::move(cached), descriptor->content_hash));
        }
        auto data = readTextureArtifact(descriptor->artifact_path, descriptor->content_hash);
        if (!data) {
            return Err("Texture '" + asset_id.string() + "': " + data.unwrap_err());
        }
        return upload(asset_id, data.unwrap(), descriptor->sampler, descriptor->streaming, resource_hash);
    }
    return Err("Unknown texture asset id: " + asset_id.string());
}

template <typename TextureType>
std::shared_ptr<TextureType> TextureAssetProvider<TextureType>::cachedResource(u64 resource_hash) const {
    const auto cached = resources_.find(resource_hash);
    return cached != resources_.end() ? cached->second : nullptr;
}

template <typename TextureType>
Result<asset::AssetHandle<TextureType>, std::string>
TextureAssetProvider<TextureType>::upload(asset::AssetId id, const TextureAssetData &data,
                                          const SamplerDescriptor3D &sampler, TextureStreaming streaming,
                                          u64 resource_hash) {
    if (data.info.dimension != dimension) {
        return Err("Texture '" + id.string() + "' artifact is " +
                   std::string(textureDimensionName(data.info.dimension)) + ", not " +
                   std::string(textureDimensionName(dimension)));
    }
    auto created = createAssetTexture<TextureType>(storage(streaming), data, sampler);
    if (!created) {
        return Err("Texture '" + id.string() + "': " + created.unwrap_err());
    }
    auto resource = std::make_shared<TextureType>(std::move(created).unwrap());
    resources_[resource_hash] = resource;
    return Ok(asset::AssetHandle<TextureType>(std::move(id), std::move(resource), data.content_hash));
}

template <typename TextureType> Result<Unit, std::string> TextureAssetProvider<TextureType>::validate() const {
    for (const auto &registry : registries_) {
        auto valid = registry->validate();
        if (!valid) {
            return valid;
        }
    }
    for (const auto &[hash, resource] : resources_) {
        if (hash == 0 || resource == nullptr || !resource->valid() || resource->dimension() != dimension) {
            return Err("Texture provider holds an invalid resource");
        }
        const TextureStorage *owner = resource->storageOwner();
        if ((owner != &resident_storage_ && owner != &virtual_storage_) || !resource->storageHandle().valid()) {
            return Err("Texture provider resource has a foreign storage owner or a stale allocation");
        }
    }
    return Ok(unit);
}

template <typename TextureType> void TextureAssetProvider<TextureType>::clear() { resources_.clear(); }

template class TextureAssetProvider<Texture2D>;
template class TextureAssetProvider<Texture3D>;
template class TextureAssetProvider<TextureCubeMap>;
template class TextureAssetProvider<Texture2DArray>;
template class TextureAssetProvider<TextureCubeArray>;

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::import(const std::filesystem::path &source,
                                                                             const SamplerDescriptor2D &sampler,
                                                                             const TextureImportOptions &options) {
    std::ifstream input(source, std::ios::binary);
    if (!input) {
        return Err("Cannot open texture source: " + source.string());
    }
    const std::vector<u8> encoded((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    auto imported = import(encoded.data(), encoded.size(), sampler, options);
    if (!imported) {
        return Err(source.string() + ": " + imported.unwrap_err());
    }
    return imported;
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::import(const u8 *encoded, usize byte_count,
                                                                             const SamplerDescriptor2D &sampler,
                                                                             const TextureImportOptions &options) {
    const u64 content_hash = textureImportHash(encoded, byte_count, options);
    const SamplerDescriptor3D storage_sampler = samplerDescriptor3D(sampler);
    const u64 resource_hash = textureResourceHash(content_hash, TextureStreaming::Resident, storage_sampler);
    asset::AssetId id(std::string(transient_texture_prefix) + textureHashString(resource_hash));
    if (cachedResource(resource_hash) == nullptr) {
        auto compiled = compiler_.compileImage(encoded, byte_count, options);
        if (!compiled) {
            return Err(std::move(compiled).unwrap_err());
        }
        auto uploaded = upload(id, compiled.unwrap(), storage_sampler, TextureStreaming::Resident, resource_hash);
        if (!uploaded) {
            return uploaded;
        }
    }
    imports_.try_emplace(id.string(), Import{content_hash, resource_hash});
    return load(id);
}

Result<asset::AssetHandle<Texture2D>, std::string> Texture2DProvider::load(const asset::AssetId &asset_id) {
    const auto imported = imports_.find(asset_id.string());
    if (imported == imports_.end()) {
        return TextureAssetProvider<Texture2D>::load(asset_id);
    }
    return Ok(asset::AssetHandle<Texture2D>(asset_id, cachedResource(imported->second.resource_hash),
                                            imported->second.content_hash));
}

Result<Unit, std::string> Texture2DProvider::validate() const {
    auto cooked = TextureAssetProvider<Texture2D>::validate();
    if (!cooked) {
        return cooked;
    }
    for (const auto &[id, imported] : imports_) {
        if (id != std::string(transient_texture_prefix) + textureHashString(imported.resource_hash) ||
            cachedResource(imported.resource_hash) == nullptr) {
            return Err("Transient texture '" + id + "' does not name a resource the provider holds");
        }
    }
    return Ok(unit);
}

void Texture2DProvider::clear() {
    TextureAssetProvider<Texture2D>::clear();
    imports_.clear();
}

} // namespace vernon::render
