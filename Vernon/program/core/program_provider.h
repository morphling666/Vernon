#ifndef VERNON_PROGRAM_PROVIDER_H
#define VERNON_PROGRAM_PROVIDER_H

#include "asset/asset_service.h"
#include "program/core/program_asset.h"

#include <filesystem>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace vernon::program {

using ProgramRuntimeResolver = std::function<Result<SharedProgramRuntime, std::string>()>;

/// Serves cooked Program bundles: a mounted root's `<id>/<name>.program.json`, `<name>` being the id's last segment,
/// is a copy of the Program `id`. Mounting lists the copies without reading them, so a root costs only its directory
/// walk; the first load of an id reads its copies in mount order and loads the first one cooked for a backend this
/// provider runs (a copy for another graphics backend is skipped), keeping it until cleared. Clearing keeps what is
/// mounted.
class ProgramProvider final : public asset::TypedAssetProvider<ProgramAsset> {
public:
    explicit ProgramProvider(ProgramRuntimeResolver program_runtime_resolver = {})
        : program_runtime_resolver_(std::move(program_runtime_resolver)) {}

    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

private:
    Result<SharedProgramRuntime, std::string> runtimeForTarget(VernonRuntimeBackend target);

    std::vector<std::filesystem::path> roots_;
    std::unordered_map<std::string, std::vector<std::filesystem::path>> copies_;
    std::unordered_map<std::string, std::shared_ptr<ProgramAsset>> loaded_;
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
