#include "texture_storage.h"

#include "backends/hal_error.h"
#include "backends/runtime.h"

#include <cassert>
#include <memory>
#include <mutex>
#include <unordered_set>
#include <vector>

namespace vernon::render {

using backend::halLastError;

struct ResidentTextureStorage::Slot {
    TextureCreateInfo info;
    DeviceTextureHandle device_handle{};
    DeviceTextureViewHandle view_handle{};
    DeviceSamplerHandle sampler_handle{};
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

Result<DeviceTextureHandle, std::string> createHalImage(VernonHalDevice *device, const TextureCreateInfo &info) {
    const Option<VernonTextureDimension> dimension = textureHalDimension(info.dimension);
    const Option<VernonTextureFormat> format = textureHalFormat(info.format);
    if (!dimension || !format) {
        return Err("Texture dimension or format is invalid");
    }
    VernonImageDescriptor image_descriptor{};
    image_descriptor.dimension = *dimension;
    image_descriptor.format = *format;
    image_descriptor.extent = {info.extent[0], info.extent[1], info.extent[2]};
    image_descriptor.mip_level_count = info.mip_levels;
    image_descriptor.array_layer_count = info.array_layers;
    image_descriptor.sample_count = 1;
    image_descriptor.usage = textureHalUsage(info.usage);
    VernonHalImage *image = nullptr;
    if (vernonHalCreateImage(device, &image_descriptor, &image) != VERNON_HAL_OK) {
        return Err(halLastError("VernonHal failed to allocate an image"));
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

Result<Unit, std::string> uploadHalTexture(DeviceTextureHandle image, TextureUploads uploads) {
    std::vector<VernonHalImageWrite> writes(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const TextureUpload &upload = uploads.uploads[upload_index];
        const Option<VernonHalImageDataFormat> data_format = textureHalDataFormat(upload.data_format);
        const Option<VernonHalImageDataType> data_type = textureHalDataType(upload.data_type);
        if (!data_format || !data_type) {
            return Err("Texture upload data layout is invalid");
        }
        VernonHalImageRegion &region = writes[upload_index].region;
        region.mip_level = upload.mip_level;
        region.array_layer = upload.array_layer;
        region.aspect = textureHalAspect(upload.aspect);
        region.offset_x = upload.offset[0];
        region.offset_y = upload.offset[1];
        region.offset_z = upload.offset[2];
        region.width = upload.size[0];
        region.height = upload.size[1];
        region.depth = upload.size[2];
        region.data_format = *data_format;
        region.data_type = *data_type;
        writes[upload_index].source = upload.data;
    }
    if (vernonHalImageWrite(image, writes.data(), writes.size()) != VERNON_HAL_OK) {
        return Err(halLastError("VernonHal failed to upload an image"));
    }
    return Ok(unit);
}

Result<DeviceTextureViewHandle, std::string> createHalTextureView(const TextureViewDescriptor &descriptor) {
    const Option<VernonTextureDimension> dimension = textureHalDimension(descriptor.dimension);
    const Option<VernonTextureFormat> format = textureHalFormat(descriptor.format);
    if (!dimension || !format || !validTextureAspect(descriptor.aspects) ||
        !textureAspectContains(textureAspects(descriptor.format), descriptor.aspects) ||
        descriptor.mip_level_count == 0 || descriptor.array_layer_count == 0) {
        return Err("Texture view descriptor is invalid");
    }
    VernonImageViewDescriptor view_descriptor{};
    view_descriptor.dimension = *dimension;
    view_descriptor.format = *format;
    view_descriptor.subresources = {descriptor.base_mip_level, descriptor.mip_level_count, descriptor.base_array_layer,
                                    descriptor.array_layer_count, textureHalAspect(descriptor.aspects)};
    VernonHalImageView *view = nullptr;
    if (vernonHalCreateImageView(descriptor.texture, &view_descriptor, &view) != VERNON_HAL_OK) {
        return Err(halLastError("VernonHal failed to create a texture image view"));
    }
    return Ok(view);
}

Result<DeviceSamplerHandle, std::string> createHalSampler(VernonHalDevice *device,
                                                          const VernonHalSamplerDescriptor &descriptor) {
    VernonHalSampler *sampler = nullptr;
    if (vernonHalCreateSampler(device, &descriptor, &sampler) != VERNON_HAL_OK) {
        return Err(halLastError("VernonHal failed to create a sampler"));
    }
    return Ok(sampler);
}

/// Destroys the sampler, view and image a texture holds, in that order: an image with a view refuses destruction.
void destroyTexture(DeviceTextureHandle image, DeviceTextureViewHandle view, DeviceSamplerHandle sampler) {
    vernonHalDestroySampler(sampler);
    if (view != nullptr) {
        (void)vernonHalDestroyImageView(view);
    }
    if (image != nullptr) {
        (void)vernonHalDestroyImage(image);
    }
}

/// Destroys the objects a failed `create` already made.
struct PendingTexture {
    DeviceTextureHandle image{};
    DeviceTextureViewHandle view{};
    DeviceSamplerHandle sampler{};

    std::string fail(std::string error) const {
        destroyTexture(image, view, sampler);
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
    return owner != nullptr && TextureStorage::isLive(owner) && owner->valid(allocation);
}

TextureResource::~TextureResource() {
    if (owner != nullptr && TextureStorage::isLive(owner)) {
        owner->release(allocation);
    }
}

ResidentTextureStorage::ResidentTextureStorage(VernonHalDevice *device)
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

void ResidentTextureStorage::releaseDeviceStorages(VernonHalDevice *device) {
    const std::lock_guard<std::mutex> lock(residentStorageMutex());
    for (ResidentTextureStorage *storage : residentStorages()) {
        if (storage->device_ == device) {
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

    PendingTexture pending;
    auto created = createHalImage(device_, info);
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
    auto created_view = createHalTextureView(view_descriptor);
    if (!created_view) {
        return Err(pending.fail(std::move(created_view).unwrap_err()));
    }
    const DeviceTextureViewHandle view_handle = std::move(created_view).unwrap();
    pending.view = view_handle;

    auto created_sampler = createHalSampler(device_, halSamplerDescriptor(sampler));
    if (!created_sampler) {
        return Err(pending.fail(std::move(created_sampler).unwrap_err()));
    }
    const DeviceSamplerHandle sampler_handle = std::move(created_sampler).unwrap();
    pending.sampler = sampler_handle;
    auto uploaded = uploadHalTexture(device_handle, uploads);
    if (!uploaded) {
        return Err(pending.fail(std::move(uploaded).unwrap_err()));
    }
    if (generate_mipmaps && vernonHalImageGenerateMipmaps(device_handle) != VERNON_HAL_OK) {
        return Err(pending.fail(halLastError("VernonHal failed to generate image mipmaps")));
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
    return uploadHalTexture(texture_slot->device_handle, uploads);
}

void ResidentTextureStorage::release(StorageTextureHandle handle) {
    Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return;
    }
    state_->deferred_releases.push_back(
        {texture_slot->device_handle, texture_slot->view_handle, texture_slot->sampler_handle});
    texture_slot->device_handle = nullptr;
    texture_slot->view_handle = nullptr;
    texture_slot->sampler_handle = nullptr;
    texture_slot->occupied = false;
    ++texture_slot->generation;
    if (texture_slot->generation == 0) {
        texture_slot->generation = 1;
    }
    --active_resource_count_;
}

Result<DeviceTextureHandle, std::string> ResidentTextureStorage::deviceHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture allocation");
    }
    return Ok(texture_slot->device_handle);
}

Result<DeviceTextureViewHandle, std::string>
ResidentTextureStorage::deviceViewHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture image view");
    }
    return Ok(texture_slot->view_handle);
}

Result<DeviceSamplerHandle, std::string>
ResidentTextureStorage::deviceSamplerHandle(StorageTextureHandle handle) const {
    const Slot *texture_slot = slot(handle);
    if (texture_slot == nullptr) {
        return Err("Stale resident texture sampler");
    }
    return Ok(texture_slot->sampler_handle);
}

bool ResidentTextureStorage::valid(StorageTextureHandle handle) const { return slot(handle) != nullptr; }

void ResidentTextureStorage::flush() {
    for (const State::DeferredRelease &release : state_->deferred_releases) {
        destroyTexture(release.image, release.view, release.sampler);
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

Result<DeviceTextureHandle, std::string> VirtualTextureStorage::deviceHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device handles");
}

Result<DeviceTextureViewHandle, std::string> VirtualTextureStorage::deviceViewHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device image views");
}

Result<DeviceSamplerHandle, std::string> VirtualTextureStorage::deviceSamplerHandle(StorageTextureHandle) const {
    return Err("Unsupported: virtual texture storage has no device samplers");
}

const ImportedTextureStorage::Imported *ImportedTextureStorage::find(StorageTextureHandle handle) const {
    const auto row = images_.find({handle.index, handle.generation});
    return row ? &row->get().value : nullptr;
}

Result<StorageTextureHandle, std::string> ImportedTextureStorage::adopt(DeviceTextureHandle image,
                                                                        DeviceTextureViewHandle view) {
    if (image == nullptr || view == nullptr || vernonHalImageViewGetImage(view) != image) {
        return Err("Imported texture view does not view the imported image");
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

bool ImportedTextureStorage::valid(StorageTextureHandle handle) const { return find(handle) != nullptr; }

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
        defaultResidentPtr() = std::make_unique<ResidentTextureStorage>(backend::Runtime::halDevice());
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
        [] { ResidentTextureStorage::releaseDeviceStorages(backend::Runtime::halDevice()); });
    backend::Runtime::addFrameEndHook(&flushDefaultTextureStorage);
    return true;
}();

} // namespace

} // namespace vernon::render
