#ifndef VERNON_PROGRAM_PROVIDER_H
#define VERNON_PROGRAM_PROVIDER_H

#include "asset/asset_service.h"
#include "program/core/program_asset.h"

#include <array>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::program {

using ProgramRuntimeResolver = std::function<Result<SharedProgramRuntime, std::string>()>;

/// The device a Program runs on, each with its own copy of the Program under the same id: the host CPU, the graphics
/// device the windows render with, or the compute device (CUDA). The graphics device also runs CPU copies, as a frame
/// does the instance cull where its device has no compute shaders.
enum class DeviceRole : u8 { Host, Graphics, Compute };

/// Serves cooked Program bundles: a mounted root's `<id>/<name>.program.json`, `<name>` being the id's last segment,
/// is a copy of the Program `id`. Mounting lists the copies without reading them, so a root costs only its directory
/// walk; the first load of an id for a role reads its copies in mount order and loads the first one cooked for that
/// role's device (a copy for another device is skipped), keeping it until cleared. Clearing keeps what is mounted.
/// Mounting a mounted root again lists the copies cooked into it since, after every root's copies listed before, as
/// a cook into a live root (`training_tier.py`) adds them; an id already loaded keeps its copy.
class ProgramProvider final : public asset::TypedAssetProvider<ProgramAsset> {
public:
    explicit ProgramProvider(ProgramRuntimeResolver program_runtime_resolver = {})
        : program_runtime_resolver_(std::move(program_runtime_resolver)) {}

    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    /// The graphics device's copy.
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id) override;
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id, DeviceRole role);
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

private:
    Result<SharedProgramRuntime, std::string> runtimeForTarget(VernonRuntimeBackend target);

    std::vector<std::filesystem::path> roots_;
    std::unordered_map<std::string, std::vector<std::filesystem::path>> copies_;
    /// per DeviceRole
    std::array<std::unordered_map<std::string, std::shared_ptr<ProgramAsset>>, 3> loaded_;
    SharedProgramRuntime graphics_runtime_;
    SharedProgramRuntime cpu_runtime_;
    ProgramRuntimeResolver program_runtime_resolver_;
#if defined(VERNON_HAS_CUDA_RUNTIME)
    SharedProgramRuntime cuda_runtime_;
#endif
};

Result<Unit, std::string> addProgramAssetProviders(asset::AssetServiceConfig &config,
                                                   ProgramRuntimeResolver program_runtime_resolver = {});

} // namespace vernon::program

#endif
