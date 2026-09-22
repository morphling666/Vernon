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

namespace vernon::program {

using ProgramRuntimeResolver = std::function<Result<SharedProgramRuntime, std::string>()>;

class ProgramProvider final : public asset::TypedAssetProvider<ProgramAsset> {
public:
    explicit ProgramProvider(ProgramRuntimeResolver program_runtime_resolver = {})
        : program_runtime_resolver_(std::move(program_runtime_resolver)) {}

    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id,
                                                               const asset::AssetLoadOptions &) override;
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

private:
    Result<SharedProgramRuntime, std::string> runtimeForTarget(VernonRuntimeBackend target);

    std::unordered_map<std::string, std::shared_ptr<ProgramAsset>> assets_;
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
