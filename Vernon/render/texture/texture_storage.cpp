#include "texture_storage.h"

#include "backends/rhi_error.h"
#include "backends/runtime.h"

#include <cassert>
#include <memory>
#include <mutex>
#include <unordered_set>
#include <vector>

namespace vernon::render {

using backend::rhiLastError;

struct ResidentTextureStorage::Slot {
    TextureCreateInfo info;
    DeviceTextureHandle device_handle;
    DeviceTextureViewHandle view_handle{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    DeviceSamplerHandle sampler_handle{static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    u32 generation{1};
    bool occupied{false};
};

struct ResidentTextureStorage::State {
    struct DeferredRelease {
        DeviceTextureHandle image;
        DeviceTextureViewHandle view;
        DeviceSamplerHandle sampler;
    };
    std::vector<Slot> slots;
    std::vector<DeferredRelease> deferred_releases;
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

std::mutex &residentStorageMutex() {
    static std::mutex mutex;
    return mutex;
}

std::unordered_set<ResidentTextureStorage *> &residentStorages() {
    static std::unordered_set<ResidentTextureStorage *> storages;
    return storages;
}

Result<DeviceTextureHandle, std::string> createRhiImage(VernonRhiDevice device, const TextureCreateInfo &info) {
    VernonRhiImageDescriptor image_descriptor{};
    image_descriptor.struct_size = sizeof(image_descriptor);
    image_descriptor.dimension = textureRhiDimension(info.dimension);
    image_descriptor.format = textureRhiFormat(info.format);
    image_descriptor.width = info.extent[0];
    image_descriptor.height = info.extent[1];
    image_descriptor.depth = info.extent[2];
    image_descriptor.mip_levels = info.mip_levels;
    image_descriptor.array_layers = info.array_layers;
    image_descriptor.sample_count = 1;
    image_descriptor.usage = textureRhiUsage(info.usage);
    VernonRhiImage image{};
    if (vernonRhiDeviceCreateImage(device, &image_descriptor, &image) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to allocate an image"));
    }
    return Ok(image);
}

Result<Unit, std::string> validateUploads(const TextureCreateInfo &info, TextureUploads uploads) {
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture upload batch has a null data pointer");
    }
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const TextureUpload &upload = uploads.uploads[upload_index];
        if (upload.data == nullptr || upload.mip_level >= info.mip_levels || upload.array_layer >= info.array_layers ||
            !validTextureEnum(upload.data_format) || !validTextureEnum(upload.data_type) ||
            !validTextureAspect(upload.aspect) || !textureAspectContains(textureAspects(info.format), upload.aspect)) {
            return Err("Texture upload descriptor is incompatible with the texture");
        }
        for (usize axis = 0; axis < upload.size.size(); ++axis) {
            const u32 mip_size = std::max(1U, info.extent[axis] >> upload.mip_level);
            if (upload.size[axis] == 0 || upload.offset[axis] >= mip_size ||
                upload.size[axis] > mip_size - upload.offset[axis]) {
                return Err("Texture upload region exceeds its declared mip level");
            }
        }
    }
    return Ok(unit);
}

Result<Unit, std::string> uploadRhiTexture(VernonRhiDevice device, DeviceTextureHandle handle, TextureUploads uploads) {
    std::vector<VernonRhiImageUploadDescriptor> rhi_uploads(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const TextureUpload &upload = uploads.uploads[upload_index];
        VernonRhiImageUploadDescriptor &rhi_upload = rhi_uploads[upload_index];
        rhi_upload.struct_size = sizeof(rhi_upload);
        rhi_upload.mip_level = upload.mip_level;
        rhi_upload.array_layer = upload.array_layer;
        rhi_upload.aspect = textureRhiAspect(upload.aspect);
        rhi_upload.offset_x = upload.offset[0];
        rhi_upload.offset_y = upload.offset[1];
        rhi_upload.offset_z = upload.offset[2];
        rhi_upload.width = upload.size[0];
        rhi_upload.height = upload.size[1];
        rhi_upload.depth = upload.size[2];
        rhi_upload.source_format = textureRhiDataFormat(upload.data_format);
        rhi_upload.source_type = textureRhiDataType(upload.data_type);
        rhi_upload.data = upload.data;
    }
    if (vernonRhiDeviceUploadImage(device, handle, rhi_uploads.data(), rhi_uploads.size()) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to upload an image"));
    }
    return Ok(unit);
}

Result<DeviceTextureViewHandle, std::string> createRhiTextureView(VernonRhiDevice device,
                                                                  const TextureViewDescriptor &descriptor) {
    if (!validTextureEnum(descriptor.dimension) || !validTextureEnum(descriptor.format) ||
        !validTextureAspect(descriptor.aspects) ||
        !textureAspectContains(textureAspects(descriptor.format), descriptor.aspects) ||
        descriptor.mip_level_count == 0 || descriptor.array_layer_count == 0) {
        return Err("Texture view descriptor is invalid");
    }
    VernonRhiImageViewDescriptor rhi_descriptor{};
    rhi_descriptor.struct_size = sizeof(rhi_descriptor);
    rhi_descriptor.image = descriptor.texture;
    rhi_descriptor.dimension = textureRhiDimension(descriptor.dimension);
    rhi_descriptor.format = textureRhiFormat(descriptor.format);
    rhi_descriptor.aspects = textureRhiAspect(descriptor.aspects);
    rhi_descriptor.base_mip_level = descriptor.base_mip_level;
    rhi_descriptor.mip_level_count = descriptor.mip_level_count;
    rhi_descriptor.base_array_layer = descriptor.base_array_layer;
    rhi_descriptor.array_layer_count = descriptor.array_layer_count;
    DeviceTextureViewHandle handle{};
    if (vernonRhiDeviceCreateImageView(device, &rhi_descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to create a texture image view"));
    }
    return Ok(handle);
}

Result<DeviceSamplerHandle, std::string> createRhiSampler(VernonRhiDevice device,
                                                          const VernonRhiSamplerDescriptor &sampler) {
    DeviceSamplerHandle handle{};
    if (vernonRhiDeviceCreateSampler(device, &sampler, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to create a sampler"));
    }
    return Ok(handle);
}

/// Destroys the objects a failed `create` already made, newest first.
struct PendingTexture {
    VernonRhiDevice device;
    Option<DeviceTextureHandle> image;
    Option<DeviceTextureViewHandle> view;
    Option<DeviceSamplerHandle> sampler;

    std::string fail(std::string error) const {
        if (sampler) {
            (void)vernonRhiDeviceDestroySampler(device, *sampler);
        }
        if (view) {
            (void)vernonRhiDeviceDestroyImageView(device, *view);
        }
        if (image) {
            (void)vernonRhiDeviceDestroyImage(device, *image);
        }
        return error;
    }
};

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

ResidentTextureStorage::ResidentTextureStorage(VernonRhiDevice device)
    : device_(device), state_(std::make_unique<State>()) {
    const std::lock_guard<std::mutex> lock(residentStorageMutex());
    residentStorages().insert(this);
}

ResidentTextureStorage::~ResidentTextureStorage() {
    {
        const std::lock_guard<std::mutex> lock(residentStorageMutex());
        residentStorages().erase(this);
    }
    clear();
    flush();
}

void ResidentTextureStorage::releaseDeviceStorages(VernonRhiDevice device) {
    const std::lock_guard<std::mutex> lock(residentStorageMutex());
    for (ResidentTextureStorage *storage : residentStorages()) {
        if (storage->device_.index == device.index && storage->device_.generation == device.generation) {
            storage->clear();
            storage->flush();
        }
    }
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

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const TextureCreateInfo &info,
                                                                         const SamplerDescriptor3D &sampler,
                                                                         TextureUploads uploads,
                                                                         bool generate_mipmaps) {
    if (!validTextureCreateInfo(info) || !validSamplerDescriptor(sampler)) {
        return Err("Texture or sampler descriptor is invalid");
    }
    if (generate_mipmaps &&
        (info.mip_levels < 2 || isDepthTextureFormat(info.format) ||
         !textureUsageContains(info.usage, TextureUsage::TransferSource | TextureUsage::TransferDestination))) {
        return Err("Texture mip generation requires color mip levels and both transfer usages");
    }
    auto valid_uploads = validateUploads(info, uploads);
    if (!valid_uploads) {
        return Err(std::move(valid_uploads).unwrap_err());
    }

    PendingTexture pending{device_, {}, {}, {}};
    auto created = createRhiImage(device_, info);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    const DeviceTextureHandle device_handle = std::move(created).unwrap();
    pending.image = device_handle;

    TextureViewDescriptor view_descriptor;
    view_descriptor.texture = device_handle;
    view_descriptor.dimension = info.dimension;
    view_descriptor.format = info.format;
    view_descriptor.aspects = textureAspects(info.format);
    // A render attachment view identifies exactly one mip. Sampled-only
    // textures expose their complete mip chain through the same handle.
    const bool attachment = textureUsageContains(info.usage, TextureUsage::ColorAttachment) ||
                            textureUsageContains(info.usage, TextureUsage::DepthStencilAttachment);
    view_descriptor.mip_level_count = attachment ? 1 : info.mip_levels;
    view_descriptor.array_layer_count = info.array_layers;
    auto created_view = createRhiTextureView(device_, view_descriptor);
    if (!created_view) {
        return Err(pending.fail(std::move(created_view).unwrap_err()));
    }
    const DeviceTextureViewHandle view_handle = std::move(created_view).unwrap();
    pending.view = view_handle;

    const VernonRhiSamplerDescriptor rhi_sampler = rhiSamplerDescriptor(sampler);
    auto created_sampler = createRhiSampler(device_, rhi_sampler);
    if (!created_sampler) {
        return Err(pending.fail(std::move(created_sampler).unwrap_err()));
    }
    const DeviceSamplerHandle sampler_handle = std::move(created_sampler).unwrap();
    pending.sampler = sampler_handle;
    // Legacy bindTexture still reads OpenGL's texture-local sampling state.
    // Keep that compatibility state synchronized without conflating the
    // independently owned sampler handle used by Program bindings.
    if (vernonRhiDeviceSetImageSampler(device_, device_handle, &rhi_sampler) != VERNON_RHI_STATUS_OK) {
        return Err(pending.fail(rhiLastError(device_, "VernonRHI failed to set a texture compatibility sampler")));
    }
    auto uploaded = uploadRhiTexture(device_, device_handle, uploads);
    if (!uploaded) {
        return Err(pending.fail(std::move(uploaded).unwrap_err()));
    }
    if (generate_mipmaps && vernonRhiDeviceGenerateImageMipmaps(device_, device_handle) != VERNON_RHI_STATUS_OK) {
        return Err(pending.fail(rhiLastError(device_, "VernonRHI failed to generate image mipmaps")));
    }

    u32 index = 0;
    while (index < state_->slots.size() && state_->slots[index].occupied) {
        ++index;
    }
    if (index == state_->slots.size()) {
        state_->slots.push_back({});
    }
    Slot &new_slot = state_->slots[index];
    new_slot.info = info;
    new_slot.device_handle = device_handle;
    new_slot.view_handle = view_handle;
    new_slot.sampler_handle = sampler_handle;
    new_slot.occupied = true;
    ++active_resource_count_;
    return Ok(StorageTextureHandle{index, new_slot.generation});
}

Result<Unit, std::string> ResidentTextureStorage::upload(StorageTextureHandle handle, TextureUploads uploads) {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture allocation");
    }
    auto valid_uploads = validateUploads(texture_slot->info, uploads);
    if (!valid_uploads) {
        return valid_uploads;
    }
    return uploadRhiTexture(device_, texture_slot->device_handle, uploads);
}

void ResidentTextureStorage::release(StorageTextureHandle handle) {
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return;
    }
    state_->deferred_releases.push_back(
        {texture_slot->device_handle, texture_slot->view_handle, texture_slot->sampler_handle});
    texture_slot->device_handle = {};
    texture_slot->view_handle = {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
    texture_slot->sampler_handle = {static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX), 0};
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
    if (vernonRhiDeviceBindImage(device_, texture_slot->device_handle, texture_unit) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device_, "VernonRHI failed to bind an image"));
    }
    return Ok(unit);
}

Result<DeviceTextureHandle, std::string> ResidentTextureStorage::deviceHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr || vernonRhiDeviceIsImageValid(device_, texture_slot->device_handle) == 0) {
        return Err("Stale resident texture allocation");
    }
    return Ok(texture_slot->device_handle);
}

Result<DeviceTextureViewHandle, std::string>
ResidentTextureStorage::deviceViewHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr ||
        texture_slot->view_handle.index == static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX)) {
        return Err("Stale resident texture image view");
    }
    return Ok(texture_slot->view_handle);
}

Result<DeviceSamplerHandle, std::string>
ResidentTextureStorage::deviceSamplerHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr ||
        texture_slot->sampler_handle.index == static_cast<u32>(VERNON_RHI_INVALID_HANDLE_INDEX)) {
        return Err("Stale resident texture sampler");
    }
    return Ok(texture_slot->sampler_handle);
}

Result<u64, std::string> ResidentTextureStorage::nativeHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture allocation");
    }
    u64 native_handle = 0;
    if (vernonRhiDeviceGetImageNativeHandle(device_, texture_slot->device_handle, &native_handle) !=
        VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device_, "VernonRHI failed to query an image native handle"));
    }
    return Ok(native_handle);
}

bool ResidentTextureStorage::valid(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    return texture_slot != nullptr && vernonRhiDeviceIsImageValid(device_, texture_slot->device_handle) != 0;
}

void ResidentTextureStorage::flush() {
    for (const State::DeferredRelease &release : state_->deferred_releases) {
        (void)vernonRhiDeviceDestroySampler(device_, release.sampler);
        (void)vernonRhiDeviceDestroyImageView(device_, release.view);
        (void)vernonRhiDeviceDestroyImage(device_, release.image);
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

Result<StorageTextureHandle, std::string>
VirtualTextureStorage::create(const TextureCreateInfo &info, const SamplerDescriptor3D &, TextureUploads, bool) {
    if (info.dimension != TextureDimension::Texture2D) {
        return Err("UnsupportedDimension: virtual textures must be 2D");
    }
    return Err("Unsupported: virtual texture storage is not implemented");
}

Result<Unit, std::string> VirtualTextureStorage::upload(StorageTextureHandle, TextureUploads) {
    return Err("Unsupported: virtual texture storage has no allocations");
}

Result<Unit, std::string> VirtualTextureStorage::bind(StorageTextureHandle, u32) const {
    return Err("Unsupported: virtual texture storage has no allocations");
}

Result<DeviceTextureHandle, std::string> VirtualTextureStorage::deviceHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device handles");
}

Result<DeviceTextureViewHandle, std::string> VirtualTextureStorage::deviceViewHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device image views");
}

Result<DeviceSamplerHandle, std::string> VirtualTextureStorage::deviceSamplerHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device samplers");
}

Result<u64, std::string> VirtualTextureStorage::nativeHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no native handles");
}

const ImportedTextureStorage::Imported *ImportedTextureStorage::find(StorageTextureHandle handle) const {
    const auto row = images_.find({handle.index, handle.generation});
    return row ? &row->get().value : nullptr;
}

Result<StorageTextureHandle, std::string> ImportedTextureStorage::adopt(DeviceTextureHandle image,
                                                                        DeviceTextureViewHandle view) {
    if (vernonRhiDeviceIsImageValid(device_, image) == 0) {
        return Err("Imported texture image is not a live image of the storage's device");
    }
    auto added = images_.add({image, view});
    if (!added) {
        return Err(std::move(added).unwrap_err());
    }
    return Ok(StorageTextureHandle{added.unwrap().index, added.unwrap().generation});
}

Result<StorageTextureHandle, std::string>
ImportedTextureStorage::create(const TextureCreateInfo &, const SamplerDescriptor3D &, TextureUploads, bool) {
    return Err("Unsupported: imported texture storage adopts images and creates none");
}

Result<Unit, std::string> ImportedTextureStorage::upload(StorageTextureHandle, TextureUploads) {
    return Err("Unsupported: imported textures are written by their owner");
}

void ImportedTextureStorage::release(StorageTextureHandle handle) {
    (void)images_.remove({handle.index, handle.generation});
}

Result<Unit, std::string> ImportedTextureStorage::bind(StorageTextureHandle, u32) const {
    return Err("Unsupported: imported textures have no OpenGL binding");
}

Result<DeviceTextureHandle, std::string> ImportedTextureStorage::deviceHandle(StorageTextureHandle handle) const {
    if (!valid(handle)) {
        return Err("Stale imported texture allocation");
    }
    return Ok(find(handle)->image);
}

Result<DeviceTextureViewHandle, std::string>
ImportedTextureStorage::deviceViewHandle(StorageTextureHandle handle) const {
    if (!valid(handle)) {
        return Err("Stale imported texture allocation");
    }
    return Ok(find(handle)->view);
}

Result<DeviceSamplerHandle, std::string> ImportedTextureStorage::deviceSamplerHandle(StorageTextureHandle) const {
    return Err("Unsupported: imported textures have no sampler");
}

Result<u64, std::string> ImportedTextureStorage::nativeHandle(StorageTextureHandle) const {
    return Err("Unsupported: imported textures have no native handle");
}

bool ImportedTextureStorage::valid(StorageTextureHandle handle) const {
    const Imported *imported = find(handle);
    return imported != nullptr && vernonRhiDeviceIsImageValid(device_, imported->image) != 0;
}

void ImportedTextureStorage::clear() {
    while (!images_.rows().empty()) {
        (void)images_.remove(images_.rows().back().handle);
    }
}

namespace {

std::mutex &defaultStorageMutex() {
    static std::mutex mutex;
    return mutex;
}

std::unique_ptr<ResidentTextureStorage> &defaultResidentPtr() {
    static std::unique_ptr<ResidentTextureStorage> storage;
    return storage;
}

std::unique_ptr<VirtualTextureStorage> &defaultVirtualPtr() {
    static std::unique_ptr<VirtualTextureStorage> storage;
    return storage;
}

void releaseDefaultTextureStorage() {
    const std::lock_guard<std::mutex> lock(defaultStorageMutex());
    if (defaultVirtualPtr()) {
        defaultVirtualPtr()->clear();
        defaultVirtualPtr()->flush();
        defaultVirtualPtr().reset();
    }
    if (defaultResidentPtr()) {
        defaultResidentPtr()->clear();
        defaultResidentPtr()->flush();
        defaultResidentPtr().reset();
    }
}

} // namespace

ResidentTextureStorage &defaultResidentStorage() {
    assert(backend::Runtime::initialized());
    const std::lock_guard<std::mutex> lock(defaultStorageMutex());
    if (!defaultResidentPtr()) {
        defaultResidentPtr() = std::make_unique<ResidentTextureStorage>(backend::Runtime::rhiDevice());
    }
    return *defaultResidentPtr();
}

VirtualTextureStorage &defaultVirtualStorage() {
    assert(backend::Runtime::initialized());
    const std::lock_guard<std::mutex> lock(defaultStorageMutex());
    if (!defaultVirtualPtr()) {
        defaultVirtualPtr() = std::make_unique<VirtualTextureStorage>();
    }
    return *defaultVirtualPtr();
}

void flushDefaultTextureStorage() {
    const std::lock_guard<std::mutex> lock(defaultStorageMutex());
    if (defaultVirtualPtr()) {
        defaultVirtualPtr()->flush();
    }
    if (defaultResidentPtr()) {
        defaultResidentPtr()->flush();
    }
}

namespace {

const bool register_default_texture_storage_hooks = [] {
    backend::Runtime::addPreShutdownHook(&releaseDefaultTextureStorage);
    backend::Runtime::addPreShutdownHook(
        [] { ResidentTextureStorage::releaseDeviceStorages(backend::Runtime::rhiDevice()); });
    backend::Runtime::addFrameEndHook(&flushDefaultTextureStorage);
    return true;
}();

} // namespace

} // namespace vernon::render
