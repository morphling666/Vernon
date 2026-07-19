#include "texture_storage.h"

#include "render/backend/graphics_device.h"

#include <mutex>
#include <unordered_set>
#include <vector>

namespace vernon::render {

struct ResidentTextureStorage::Slot {
    DeviceTextureHandle device_handle;
    u32 generation{1};
    bool occupied{false};
};

struct ResidentTextureStorage::State {
    std::vector<Slot> slots;
    std::vector<DeviceTextureHandle> deferred_releases;
};

namespace {

std::mutex &liveStorageMutex() {
    static std::mutex mutex;
    return mutex;
}

std::unordered_set<const TextureStorage *> &liveStorages() {
    static std::unordered_set<const TextureStorage *> storages;
    return storages;
}

} // namespace

TextureStorage::TextureStorage() {
    const std::lock_guard<std::mutex> lock(liveStorageMutex());
    liveStorages().insert(this);
}

TextureStorage::~TextureStorage() {
    const std::lock_guard<std::mutex> lock(liveStorageMutex());
    liveStorages().erase(this);
}

bool TextureStorage::isLive(const TextureStorage *storage) {
    const std::lock_guard<std::mutex> lock(liveStorageMutex());
    return liveStorages().count(storage) != 0;
}

bool TextureResource::valid() const {
    if (owner != nullptr) {
        return TextureStorage::isLive(owner) && owner->valid(allocation);
    }
    return compatibility_native_handle != 0;
}

TextureResource::~TextureResource() {
    if (owner != nullptr && TextureStorage::isLive(owner)) {
        owner->release(allocation);
    } else if (compatibility_native_handle != 0 && compatibility_release) {
        compatibility_release(compatibility_native_handle);
    }
}

ResidentTextureStorage::ResidentTextureStorage(GraphicsDevice &device)
    : device_(device), state_(std::make_unique<State>()) {}

ResidentTextureStorage::~ResidentTextureStorage() {
    clear();
    flush();
}

const ResidentTextureStorage::Slot *ResidentTextureStorage::slot(StorageTextureHandle handle) const {
    if (handle.index >= state_->slots.size()) {
        return nullptr;
    }
    const Slot &candidate = state_->slots[handle.index];
    return candidate.occupied && candidate.generation == handle.generation ? &candidate : nullptr;
}

ResidentTextureStorage::Slot *ResidentTextureStorage::slot(StorageTextureHandle handle) {
    if (handle.index >= state_->slots.size()) {
        return nullptr;
    }
    Slot &candidate = state_->slots[handle.index];
    return candidate.occupied && candidate.generation == handle.generation ? &candidate : nullptr;
}

template <typename Descriptor, typename Upload>
Result<StorageTextureHandle, std::string> ResidentTextureStorage::createTyped(const Descriptor &descriptor,
                                                                              TextureMipUploadBatch<Upload> uploads) {
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture mip upload batch has a null data pointer");
    }
    if (!validTextureDescriptorEnums(descriptor)) {
        return Err("Texture descriptor contains an invalid enum value");
    }
    auto created = device_.createTexture(descriptor);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    const DeviceTextureHandle device_handle = std::move(created).unwrap();
    auto uploaded = device_.uploadTexture(device_handle, descriptor, uploads);
    if (!uploaded) {
        const std::string error = std::move(uploaded).unwrap_err();
        (void)device_.destroyTexture(device_handle);
        return Err(error);
    }
    if (descriptor.generate_mipmaps) {
        auto generated = device_.generateMipmaps(device_handle);
        if (!generated) {
            const std::string error = std::move(generated).unwrap_err();
            (void)device_.destroyTexture(device_handle);
            return Err(error);
        }
    }

    u32 index = 0;
    while (index < state_->slots.size() && state_->slots[index].occupied) {
        ++index;
    }
    if (index == state_->slots.size()) {
        state_->slots.push_back({});
    }
    Slot &new_slot = state_->slots[index];
    new_slot.device_handle = device_handle;
    new_slot.occupied = true;
    ++active_resource_count_;
    return Ok(StorageTextureHandle{index, new_slot.generation});
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const Texture2DDescriptor &descriptor,
                                                                         Texture2DMipUploadBatch uploads) {
    return createTyped(descriptor, uploads);
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const Texture3DDescriptor &descriptor,
                                                                         Texture3DMipUploadBatch uploads) {
    return createTyped(descriptor, uploads);
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const TextureCubeMapDescriptor &descriptor,
                                                                         TextureCubeMapMipUploadBatch uploads) {
    return createTyped(descriptor, uploads);
}

void ResidentTextureStorage::release(StorageTextureHandle handle) {
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return;
    }
    state_->deferred_releases.push_back(texture_slot->device_handle);
    texture_slot->device_handle = {};
    texture_slot->occupied = false;
    ++texture_slot->generation;
    if (texture_slot->generation == 0) {
        texture_slot->generation = 1;
    }
    --active_resource_count_;
}

Result<Unit, std::string> ResidentTextureStorage::bind(StorageTextureHandle handle, u32 texture_unit) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture allocation");
    }
    return device_.bindTexture(texture_slot->device_handle, texture_unit);
}

Result<u64, std::string> ResidentTextureStorage::nativeHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture allocation");
    }
    return device_.nativeHandle(texture_slot->device_handle);
}

bool ResidentTextureStorage::valid(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    return texture_slot != nullptr && device_.valid(texture_slot->device_handle);
}

void ResidentTextureStorage::flush() {
    for (const DeviceTextureHandle handle : state_->deferred_releases) {
        (void)device_.destroyTexture(handle);
    }
    state_->deferred_releases.clear();
}

void ResidentTextureStorage::clear() {
    for (u32 index = 0; index < state_->slots.size(); ++index) {
        Slot &texture_slot = state_->slots[index];
        if (texture_slot.occupied) {
            release(StorageTextureHandle{index, texture_slot.generation});
        }
    }
}

Result<StorageTextureHandle, std::string> VirtualTextureStorage::create(const Texture2DDescriptor &,
                                                                        Texture2DMipUploadBatch) {
    return Err("Unsupported: virtual texture storage is not implemented");
}

Result<StorageTextureHandle, std::string> VirtualTextureStorage::create(const Texture3DDescriptor &,
                                                                        Texture3DMipUploadBatch) {
    return Err("UnsupportedDimension: virtual 3D textures are not supported");
}

Result<StorageTextureHandle, std::string> VirtualTextureStorage::create(const TextureCubeMapDescriptor &,
                                                                        TextureCubeMapMipUploadBatch) {
    return Err("UnsupportedDimension: virtual cube-map textures are not supported");
}

Result<Unit, std::string> VirtualTextureStorage::bind(StorageTextureHandle, u32) const {
    return Err("Unsupported: virtual texture storage has no allocations");
}

Result<u64, std::string> VirtualTextureStorage::nativeHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no native handles");
}

} // namespace vernon::render
