#include "program/core/program_provider.h"

#include "backends/runtime.h"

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

bool runsOn(backend::DeviceRole role, VernonRuntimeBackend target) {
    switch (role) {
    case backend::DeviceRole::Host:
        return target == VERNON_RUNTIME_CPU;
    case backend::DeviceRole::Graphics:
        return target == VERNON_RUNTIME_CPU || backend::isGraphicsTarget(target);
    case backend::DeviceRole::Compute:
        return target == VERNON_RUNTIME_CUDA;
    }
    return false;
}

const char *roleName(backend::DeviceRole role) {
    switch (role) {
    case backend::DeviceRole::Host:
        return "host";
    case backend::DeviceRole::Graphics:
        return "graphics";
    case backend::DeviceRole::Compute:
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
    return load(asset_id, backend::DeviceRole::Graphics);
}

Result<asset::AssetHandle<ProgramAsset>, std::string> ProgramProvider::load(const asset::AssetId &asset_id,
                                                                            backend::DeviceRole role) {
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
        auto runtime = backend::Runtime::deviceRuntimeFor(target);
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
                !runsOn(static_cast<backend::DeviceRole>(role), asset->backend())) {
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
}

Result<Unit, std::string> addProgramAssetProviders(asset::AssetServiceConfig &config) {
    config.addProvider<ProgramProvider>();
    return Ok(unit);
}

} // namespace vernon::program
