#ifndef VERNON_PROGRAM_PROVIDER_H
#define VERNON_PROGRAM_PROVIDER_H

#include "asset/asset_provider.h"
#include "program/program_asset.h"

#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>

namespace vernon::program {

class ProgramProvider final : public asset::TypedAssetProvider<ProgramAsset> {
public:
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
#if defined(VERNON_HAS_CUDA_RUNTIME)
    SharedProgramRuntime cuda_runtime_;
#endif
};

} // namespace vernon::program

#endif
