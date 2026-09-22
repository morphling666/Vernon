#include "texture_storage.h"

#include "backends/runtime.h"

#include <cassert>
#include <memory>
#include <mutex>
#include <type_traits>
#include <unordered_set>
#include <vector>

namespace vernon::render {

struct ResidentTextureStorage::Slot {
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

std::string rhiLastError(VernonRhiDevice device, const char *fallback) {
    const VernonStringView error = vernonRhiDeviceGetLastError(device);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

template <i32 SamplerDim>
VernonRhiSamplerDescriptor rhiSamplerDescriptor(const SamplerDescriptor<SamplerDim> &sampler) {
    VernonRhiSamplerDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.min_filter = samplerRhiMinFilter(sampler.min_filter, sampler.mipmap_mode);
    descriptor.mag_filter = samplerRhiFilter(sampler.mag_filter);
    descriptor.mip_filter = samplerRhiMipmapMode(sampler.mipmap_mode);
    descriptor.address_u = samplerRhiAddressMode(sampler.address_modes[0]);
    descriptor.address_v = samplerRhiAddressMode(sampler.address_modes[1]);
    descriptor.address_w =
        samplerRhiAddressMode(SamplerDim == 3 ? sampler.address_modes[2] : SamplerAddressMode::Repeat);
    descriptor.max_anisotropy = sampler.max_anisotropy;
    return descriptor;
}

Result<DeviceTextureHandle, std::string> createRhiImage(VernonRhiDevice device, TextureDimension dimension,
                                                        TextureFormat format, TextureUsage usage, u32 width, u32 height,
                                                        u32 depth, u32 mip_levels) {
    if (width == 0 || height == 0 || depth == 0) {
        return Err("Texture dimensions must be non-zero");
    }
    VernonRhiImageDescriptor image_descriptor{};
    image_descriptor.struct_size = sizeof(image_descriptor);
    image_descriptor.dimension = dimension == TextureDimension::Texture2D   ? VERNON_RHI_IMAGE_2D
                                 : dimension == TextureDimension::Texture3D ? VERNON_RHI_IMAGE_3D
                                                                            : VERNON_RHI_IMAGE_CUBE;
    image_descriptor.format = textureRhiFormat(format);
    image_descriptor.width = width;
    image_descriptor.height = height;
    image_descriptor.depth = depth;
    image_descriptor.mip_levels = mip_levels;
    image_descriptor.array_layers = dimension == TextureDimension::Cube ? texture_cube_face_count : 1;
    image_descriptor.sample_count = 1;
    image_descriptor.usage = textureRhiUsage(usage);
    VernonRhiImage image{};
    if (vernonRhiDeviceCreateImage(device, &image_descriptor, &image) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to allocate an image"));
    }
    return Ok(image);
}

template <typename Descriptor>
Result<DeviceTextureHandle, std::string> createRhiTexture(VernonRhiDevice device, const Descriptor &descriptor) {
    if constexpr (std::is_same_v<Descriptor, Texture2DDescriptor>) {
        return createRhiImage(device, TextureDimension::Texture2D, descriptor.format, descriptor.usage,
                              descriptor.size[0], descriptor.size[1], 1, descriptor.mip_levels);
    } else if constexpr (std::is_same_v<Descriptor, Texture3DDescriptor>) {
        return createRhiImage(device, TextureDimension::Texture3D, descriptor.format, descriptor.usage,
                              descriptor.size[0], descriptor.size[1], descriptor.size[2], descriptor.mip_levels);
    } else {
        return createRhiImage(device, TextureDimension::Cube, descriptor.format, descriptor.usage, descriptor.size[0],
                              descriptor.size[0], 1, descriptor.mip_levels);
    }
}

template <typename Upload>
Result<Unit, std::string> uploadRhiTexture(VernonRhiDevice device, DeviceTextureHandle handle,
                                           TextureUploadBatch<Upload> uploads) {
    std::vector<VernonRhiImageUploadDescriptor> rhi_uploads(uploads.count);
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Upload &upload = uploads.uploads[upload_index];
        VernonRhiImageUploadDescriptor &rhi_upload = rhi_uploads[upload_index];
        rhi_upload.struct_size = sizeof(rhi_upload);
        rhi_upload.mip_level = upload.mip_level;
        rhi_upload.array_layer = upload.array_layer;
        rhi_upload.aspect = textureRhiAspect(upload.aspect);
        rhi_upload.offset_x = upload.offset[0];
        rhi_upload.offset_y = upload.offset[1];
        if constexpr (std::is_same_v<Upload, Texture3DUploadDescriptor>) {
            rhi_upload.offset_z = upload.offset[2];
            rhi_upload.depth = upload.size[2];
        } else {
            rhi_upload.offset_z = 0;
            rhi_upload.depth = 1;
        }
        rhi_upload.width = upload.size[0];
        rhi_upload.height = upload.size[1];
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
    rhi_descriptor.dimension = descriptor.dimension == TextureDimension::Texture2D   ? VERNON_RHI_IMAGE_2D
                               : descriptor.dimension == TextureDimension::Texture3D ? VERNON_RHI_IMAGE_3D
                                                                                     : VERNON_RHI_IMAGE_CUBE;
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

template <typename Sampler>
Result<DeviceSamplerHandle, std::string> createRhiSampler(VernonRhiDevice device, const Sampler &sampler) {
    if (!validSamplerDescriptor(sampler)) {
        return Err("Invalid sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(sampler);
    DeviceSamplerHandle handle{};
    if (vernonRhiDeviceCreateSampler(device, &rhi_descriptor, &handle) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to create a sampler"));
    }
    return Ok(handle);
}

template <typename Sampler>
Result<Unit, std::string> setRhiTextureSampler(VernonRhiDevice device, DeviceTextureHandle texture,
                                               const Sampler &sampler) {
    if (!validSamplerDescriptor(sampler)) {
        return Err("Invalid sampler descriptor");
    }
    const VernonRhiSamplerDescriptor rhi_descriptor = rhiSamplerDescriptor(sampler);
    if (vernonRhiDeviceSetImageSampler(device, texture, &rhi_descriptor) != VERNON_RHI_STATUS_OK) {
        return Err(rhiLastError(device, "VernonRHI failed to set a texture compatibility sampler"));
    }
    return Ok(unit);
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

ResidentTextureStorage::ResidentTextureStorage(VernonRhiDevice device)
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

template <typename Descriptor, typename Sampler, typename Upload>
Result<StorageTextureHandle, std::string>
ResidentTextureStorage::createTyped(const Descriptor &descriptor, const Sampler &sampler,
                                    TextureUploadBatch<Upload> uploads, bool generate_mipmaps) {
    if (uploads.count != 0 && uploads.uploads == nullptr) {
        return Err("Texture upload batch has a null data pointer");
    }
    if (!validTextureDescriptor(descriptor) || !validSamplerDescriptor(sampler)) {
        return Err("Texture or sampler descriptor is invalid");
    }
    if (generate_mipmaps &&
        (descriptor.mip_levels < 2 || isDepthTextureFormat(descriptor.format) ||
         !textureUsageContains(descriptor.usage, TextureUsage::TransferSource | TextureUsage::TransferDestination))) {
        return Err("Texture mip generation requires color mip levels and both transfer usages");
    }
    for (usize upload_index = 0; upload_index < uploads.count; ++upload_index) {
        const Upload &upload = uploads.uploads[upload_index];
        if (upload.data == nullptr || upload.mip_level >= descriptor.mip_levels ||
            !validTextureEnum(upload.data_format) || !validTextureEnum(upload.data_type) ||
            !validTextureAspect(upload.aspect) ||
            !textureAspectContains(textureAspects(descriptor.format), upload.aspect)) {
            return Err("Texture upload descriptor is incompatible with the texture");
        }
        if constexpr (std::is_same_v<Descriptor, TextureCubeMapDescriptor>) {
            if (upload.array_layer >= texture_cube_face_count) {
                return Err("Cube texture upload array layer is invalid");
            }
        } else if (upload.array_layer != 0) {
            return Err("Non-array texture upload array layer must be zero");
        }
        for (usize dimension = 0; dimension < upload.size.size(); ++dimension) {
            const u32 base_size = [&] {
                if constexpr (std::is_same_v<Descriptor, TextureCubeMapDescriptor>) {
                    return descriptor.size[0];
                } else {
                    return descriptor.size[dimension];
                }
            }();
            const u32 mip_size = std::max(1U, base_size >> upload.mip_level);
            if (upload.size[dimension] == 0 || upload.offset[dimension] >= mip_size ||
                upload.size[dimension] > mip_size - upload.offset[dimension]) {
                return Err("Texture upload region exceeds its declared mip level");
            }
        }
    }
    auto created = createRhiTexture(device_, descriptor);
    if (!created) {
        return Err(std::move(created).unwrap_err());
    }
    const DeviceTextureHandle device_handle = std::move(created).unwrap();
    const u32 mip_levels = descriptor.mip_levels;
    TextureViewDescriptor view_descriptor;
    view_descriptor.texture = device_handle;
    view_descriptor.format = descriptor.format;
    if constexpr (std::is_same_v<Descriptor, Texture2DDescriptor>) {
        view_descriptor.dimension = TextureDimension::Texture2D;
        // A render attachment view identifies exactly one mip. Sampled-only
        // textures expose their complete mip chain through the same handle.
        const bool attachment = textureUsageContains(descriptor.usage, TextureUsage::ColorAttachment) ||
                                textureUsageContains(descriptor.usage, TextureUsage::DepthStencilAttachment);
        view_descriptor.mip_level_count = attachment ? 1 : mip_levels;
        view_descriptor.array_layer_count = 1;
    } else if constexpr (std::is_same_v<Descriptor, Texture3DDescriptor>) {
        view_descriptor.dimension = TextureDimension::Texture3D;
        view_descriptor.mip_level_count = mip_levels;
        view_descriptor.array_layer_count = 1;
    } else {
        view_descriptor.dimension = TextureDimension::Cube;
        view_descriptor.mip_level_count = mip_levels;
        view_descriptor.array_layer_count = texture_cube_face_count;
    }
    view_descriptor.aspects = textureAspects(descriptor.format);
    auto created_view = createRhiTextureView(device_, view_descriptor);
    if (!created_view) {
        const std::string error = std::move(created_view).unwrap_err();
        (void)vernonRhiDeviceDestroyImage(device_, device_handle);
        return Err(error);
    }
    const DeviceTextureViewHandle view_handle = std::move(created_view).unwrap();
    auto created_sampler = createRhiSampler(device_, sampler);
    if (!created_sampler) {
        const std::string error = std::move(created_sampler).unwrap_err();
        (void)vernonRhiDeviceDestroyImageView(device_, view_handle);
        (void)vernonRhiDeviceDestroyImage(device_, device_handle);
        return Err(error);
    }
    const DeviceSamplerHandle sampler_handle = std::move(created_sampler).unwrap();
    // Legacy bindTexture still reads OpenGL's texture-local sampling state.
    // Keep that compatibility state synchronized without conflating the
    // independently owned sampler handle used by Program bindings.
    auto applied_sampler = setRhiTextureSampler(device_, device_handle, sampler);
    if (!applied_sampler) {
        const std::string error = std::move(applied_sampler).unwrap_err();
        (void)vernonRhiDeviceDestroySampler(device_, sampler_handle);
        (void)vernonRhiDeviceDestroyImageView(device_, view_handle);
        (void)vernonRhiDeviceDestroyImage(device_, device_handle);
        return Err(error);
    }
    auto uploaded = uploadRhiTexture(device_, device_handle, uploads);
    if (!uploaded) {
        const std::string error = std::move(uploaded).unwrap_err();
        (void)vernonRhiDeviceDestroySampler(device_, sampler_handle);
        (void)vernonRhiDeviceDestroyImageView(device_, view_handle);
        (void)vernonRhiDeviceDestroyImage(device_, device_handle);
        return Err(error);
    }
    if (generate_mipmaps && mip_levels > 1) {
        if (vernonRhiDeviceGenerateImageMipmaps(device_, device_handle) != VERNON_RHI_STATUS_OK) {
            const std::string error = rhiLastError(device_, "VernonRHI failed to generate image mipmaps");
            (void)vernonRhiDeviceDestroySampler(device_, sampler_handle);
            (void)vernonRhiDeviceDestroyImageView(device_, view_handle);
            (void)vernonRhiDeviceDestroyImage(device_, device_handle);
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
    new_slot.view_handle = view_handle;
    new_slot.sampler_handle = sampler_handle;
    new_slot.occupied = true;
    ++active_resource_count_;
    return Ok(StorageTextureHandle{index, new_slot.generation});
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const Texture2DDescriptor &descriptor,
                                                                         const SamplerDescriptor2D &sampler,
                                                                         Texture2DUploadBatch uploads,
                                                                         bool generate_mipmaps) {
    return createTyped(descriptor, sampler, uploads, generate_mipmaps);
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const Texture3DDescriptor &descriptor,
                                                                         const SamplerDescriptor3D &sampler,
                                                                         Texture3DUploadBatch uploads,
                                                                         bool generate_mipmaps) {
    return createTyped(descriptor, sampler, uploads, generate_mipmaps);
}

Result<StorageTextureHandle, std::string> ResidentTextureStorage::create(const TextureCubeMapDescriptor &descriptor,
                                                                         const SamplerDescriptor3D &sampler,
                                                                         TextureCubeUploadBatch uploads,
                                                                         bool generate_mipmaps) {
    return createTyped(descriptor, sampler, uploads, generate_mipmaps);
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
VirtualTextureStorage::create(const Texture2DDescriptor &, const SamplerDescriptor2D &, Texture2DUploadBatch, bool) {
    return Err("Unsupported: virtual texture storage is not implemented");
}

Result<StorageTextureHandle, std::string>
VirtualTextureStorage::create(const Texture3DDescriptor &, const SamplerDescriptor3D &, Texture3DUploadBatch, bool) {
    return Err("UnsupportedDimension: virtual 3D textures are not supported");
}

Result<StorageTextureHandle, std::string> VirtualTextureStorage::create(const TextureCubeMapDescriptor &,
                                                                        const SamplerDescriptor3D &,
                                                                        TextureCubeUploadBatch, bool) {
    return Err("UnsupportedDimension: virtual cube-map textures are not supported");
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
    backend::Runtime::addFrameEndHook(&flushDefaultTextureStorage);
    return true;
}();

} // namespace

} // namespace vernon::render
