#include "program_provider.h"

#include <algorithm>
#include <fstream>
#include <iterator>
#include <system_error>
#include <utility>
#include <vector>

namespace vernon::program {
namespace {

std::string runtimeError(VernonRuntimeContext *runtime, const std::string &fallback) {
    const VernonStringView error = vernonRuntimeGetLastError(runtime);
    return error.data != nullptr && error.size != 0 ? std::string(error.data, error.size) : fallback;
}

std::string stringView(VernonStringView view) {
    return view.data != nullptr ? std::string(view.data, view.size) : std::string{};
}

Result<std::vector<u8>, std::string> readBundle(const std::filesystem::path &path) {
    std::ifstream input(path, std::ios::binary);
    if (!input) {
        return Err("Cannot open Program bundle: " + path.string());
    }
    std::vector<u8> bytes((std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
    if (bytes.empty()) {
        return Err("Program bundle is empty: " + path.string());
    }
    return Ok(std::move(bytes));
}

Result<VernonHalDevice *, std::string> createHalDevice(VernonRuntimeBackend backend) {
    VernonHalDeviceDescriptor descriptor{};
    descriptor.struct_size = sizeof(descriptor);
    descriptor.backend = backend;
    VernonHalDevice *device = nullptr;
    if (vernonHalCreateDevice(&descriptor, &device) != VERNON_HAL_OK) {
        const VernonStringView error = vernonHalGetLastError();
        return Err(error.data != nullptr && error.size != 0 ? std::string(error.data, error.size)
                                                            : std::string("unknown error"));
    }
    return Ok(device);
}

bool isGraphicsTarget(VernonRuntimeBackend target) {
    return target == VERNON_RUNTIME_OPENGL || target == VERNON_RUNTIME_OPENGL_ES || target == VERNON_RUNTIME_VULKAN ||
           target == VERNON_RUNTIME_DIRECTX12 || target == VERNON_RUNTIME_METAL;
}

bool runsOn(DeviceRole role, VernonRuntimeBackend target) {
    switch (role) {
    case DeviceRole::Host:
        return target == VERNON_RUNTIME_CPU;
    case DeviceRole::Graphics:
        return target == VERNON_RUNTIME_CPU || isGraphicsTarget(target);
    case DeviceRole::Compute:
        return target == VERNON_RUNTIME_CUDA;
    }
    return false;
}

const char *roleName(DeviceRole role) {
    switch (role) {
    case DeviceRole::Host:
        return "host";
    case DeviceRole::Graphics:
        return "graphics";
    case DeviceRole::Compute:
        return "compute";
    }
    return "unknown";
}

Option<std::string> copyId(const std::filesystem::path &root, const std::filesystem::path &manifest) {
    const std::filesystem::path directory = manifest.parent_path().lexically_relative(root);
    if (directory.empty() || directory == "." || *directory.begin() == ".." ||
        manifest.filename().string() != directory.filename().string() + ".program.json") {
        return {};
    }
    return directory.generic_string();
}

} // namespace

Result<Unit, std::string> ProgramProvider::initialize() { return Ok(unit); }

Result<SharedProgramRuntime, std::string> ProgramProvider::runtimeForTarget(VernonRuntimeBackend target) {
    if (isGraphicsTarget(target)) {
        if (!program_runtime_resolver_) {
            return Err("graphics Program bundles require an injected graphics runtime resolver");
        }
        if (graphics_runtime_ == nullptr) {
            auto resolved = program_runtime_resolver_();
            if (!resolved) {
                return Err(std::move(resolved).unwrap_err());
            }
            graphics_runtime_ = std::move(resolved).unwrap();
            if (graphics_runtime_ == nullptr || graphics_runtime_->context() == nullptr ||
                !isGraphicsTarget(graphics_runtime_->backend())) {
                graphics_runtime_.reset();
                return Err("Graphics runtime resolver returned an incompatible Program runtime");
            }
        }
        // A bundle cooked for another graphics backend is that backend's copy of a Program, under the same id.
        if (graphics_runtime_->backend() != target) {
            return Ok(SharedProgramRuntime{});
        }
        return Ok(graphics_runtime_);
    }
    if (target == VERNON_RUNTIME_CPU) {
        if (cpu_runtime_ == nullptr) {
            auto device = createHalDevice(VERNON_RUNTIME_CPU);
            if (!device) {
                return Err("Failed to create CPU Program runtime: " + std::move(device).unwrap_err());
            }
            cpu_runtime_ = std::make_shared<ProgramRuntimeState>(device.unwrap(), VERNON_RUNTIME_CPU);
        }
        return Ok(cpu_runtime_);
    }
#if defined(VERNON_HAS_CUDA_RUNTIME)
    if (target == VERNON_RUNTIME_CUDA) {
        if (cuda_runtime_ == nullptr) {
            const VernonRuntimeCapabilities capabilities = vernonRuntimeGetCapabilities(VERNON_RUNTIME_CUDA);
            if (!capabilities.available) {
                return Err("CUDA Program runtime is unavailable: " + stringView(capabilities.diagnostic));
            }
            auto device = createHalDevice(VERNON_RUNTIME_CUDA);
            if (!device) {
                return Err("Failed to create CUDA Program runtime: " + std::move(device).unwrap_err());
            }
            cuda_runtime_ = std::make_shared<ProgramRuntimeState>(device.unwrap(), VERNON_RUNTIME_CUDA);
        }
        return Ok(cuda_runtime_);
    }
#endif
    return Err("Program provider does not support the bundle target");
}

Result<Unit, std::string> ProgramProvider::mount(const std::filesystem::path &asset_root) {
    if (!std::filesystem::is_directory(asset_root)) {
        return Err("Program asset root does not exist: " + asset_root.string());
    }
    const std::filesystem::path root = asset_root.lexically_normal();
    const bool mounted = std::find(roots_.begin(), roots_.end(), root) != roots_.end();
    std::vector<std::pair<std::string, std::filesystem::path>> found;
    std::error_code error;
    for (std::filesystem::recursive_directory_iterator iterator(root, error), end; iterator != end;
         iterator.increment(error)) {
        if (error) {
            return Err("Failed to scan Program asset root: " + error.message());
        }
        if (!iterator->is_regular_file()) {
            continue;
        }
        if (Option<std::string> id = copyId(root, iterator->path())) {
            found.emplace_back(std::move(*id), iterator->path());
        }
    }
    for (auto &[id, manifest] : found) {
        std::vector<std::filesystem::path> &copies = copies_[id];
        if (std::find(copies.begin(), copies.end(), manifest) == copies.end()) {
            copies.push_back(std::move(manifest));
        }
    }
    if (!mounted) {
        roots_.push_back(root);
    }
    return Ok(unit);
}

Result<asset::AssetHandle<ProgramAsset>, std::string> ProgramProvider::load(const asset::AssetId &asset_id) {
    return load(asset_id, DeviceRole::Graphics);
}

Result<asset::AssetHandle<ProgramAsset>, std::string> ProgramProvider::load(const asset::AssetId &asset_id,
                                                                            DeviceRole role) {
    auto valid = asset_id.validate();
    if (!valid) {
        return Err(std::move(valid).unwrap_err());
    }
    const std::string &id = asset_id.string();
    auto &loaded = loaded_[static_cast<usize>(role)];
    if (const auto cached = loaded.find(id); cached != loaded.end()) {
        return Ok(asset::AssetHandle<ProgramAsset>(asset_id, cached->second));
    }
    const auto copies = copies_.find(id);
    if (copies == copies_.end()) {
        return Err("Unknown Program asset id: " + id);
    }
    for (const std::filesystem::path &manifest : copies->second) {
        auto bytes = readBundle(manifest);
        if (!bytes) {
            return Err(std::move(bytes).unwrap_err());
        }
        const std::vector<u8> &data = bytes.unwrap();
        VernonRuntimeBackend target{};
        if (vernonRuntimeProgramBundleInspectTarget(data.data(), data.size(), &target) != VERNON_STATUS_OK) {
            return Err("Failed to inspect Program bundle target: " + manifest.string());
        }
        if (!runsOn(role, target)) {
            continue;
        }
        auto runtime = runtimeForTarget(target);
        if (!runtime) {
            return Err(std::move(runtime).unwrap_err());
        }
        if (runtime.unwrap() == nullptr) {
            continue;
        }
        const std::string directory = manifest.parent_path().u8string();
        VernonProgramBundleLoadOptions options{};
        options.struct_size = sizeof(options);
        options.bundle_directory = directory.c_str();
        VernonProgramBundle *bundle = nullptr;
        if (vernonRuntimeLoadProgramBundleWithOptionsResult(runtime.unwrap()->context(), data.data(), data.size(),
                                                            &options, &bundle) != VERNON_RUNTIME_OPERATION_OK) {
            return Err(
                runtimeError(runtime.unwrap()->context(), "Failed to load Program bundle: " + manifest.string()));
        }
        const std::string bundle_id = stringView(vernonRuntimeProgramBundleGetId(bundle));
        if (bundle_id != id) {
            vernonRuntimeProgramBundleDestroy(bundle);
            return Err("Program bundle " + manifest.string() + " holds the id '" + bundle_id +
                       "', not its directory's '" + id + "'");
        }
        auto asset = std::make_shared<ProgramAsset>(id, runtime.unwrap(), bundle);
        loaded.emplace(id, asset);
        return Ok(asset::AssetHandle<ProgramAsset>(asset_id, std::move(asset)));
    }
    return Err("No mounted copy of Program " + id + " is cooked for the " + roleName(role) + " device");
}

Result<Unit, std::string> ProgramProvider::validate() const {
    for (usize role = 0; role < loaded_.size(); ++role) {
        for (const auto &[id, asset] : loaded_[role]) {
            if (asset == nullptr || asset->id() != id || copies_.count(id) == 0 ||
                !runsOn(static_cast<DeviceRole>(role), asset->backend())) {
                return Err("Program provider holds an invalid asset " + id);
            }
        }
    }
    for (const auto &[id, copies] : copies_) {
        if (id.empty() || copies.empty()) {
            return Err("Program provider lists an id without copies");
        }
    }
    return Ok(unit);
}

void ProgramProvider::clear() {
    for (auto &loaded : loaded_) {
        loaded.clear();
    }
}

void ProgramProvider::shutdown() {
    clear();
    copies_.clear();
    roots_.clear();
#if defined(VERNON_HAS_CUDA_RUNTIME)
    cuda_runtime_.reset();
#endif
    cpu_runtime_.reset();
    graphics_runtime_.reset();
}

Result<Unit, std::string> addProgramAssetProviders(asset::AssetServiceConfig &config,
                                                   ProgramRuntimeResolver program_runtime_resolver) {
    config.addProvider<ProgramProvider>(std::move(program_runtime_resolver));
    return Ok(unit);
}

} // namespace vernon::program
