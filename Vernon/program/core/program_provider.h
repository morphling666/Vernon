#ifndef VERNON_PROGRAM_PROVIDER_H
#define VERNON_PROGRAM_PROVIDER_H

#include "asset/asset_service.h"
#include "backends/device_runtime.h"
#include "program/core/program_asset.h"

#include <array>
#include <filesystem>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace vernon::program {

/// Serves cooked Program bundles: a mounted root's `<id>/<name>.program.json`, `<name>` being the id's last segment,
/// is a copy of the Program `id`. Mounting lists the copies without reading them, so a root costs only its directory
/// walk; the first load of an id for a role reads its copies in mount order and loads the first one cooked for that
/// role's device (a copy for another device is skipped), keeping it until cleared. Clearing keeps what is mounted.
/// Mounting a mounted root again lists the copies cooked into it since, after every root's copies listed before, as
/// a cook into a live root (`training_tier.py`) adds them; an id already loaded keeps its copy. Each copy runs on the
/// process's device for its target (`backend::Runtime::deviceRuntimeFor`).
class ProgramProvider final : public asset::TypedAssetProvider<ProgramAsset> {
public:
    Result<Unit, std::string> initialize() override;
    Result<Unit, std::string> mount(const std::filesystem::path &asset_root) override;
    /// The graphics device's copy.
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id) override;
    Result<asset::AssetHandle<ProgramAsset>, std::string> load(const asset::AssetId &asset_id,
                                                               backend::DeviceRole role);
    Result<Unit, std::string> validate() const override;
    void clear() override;
    void shutdown() override;

private:
    std::vector<std::filesystem::path> roots_;
    std::unordered_map<std::string, std::vector<std::filesystem::path>> copies_;
    /// per DeviceRole
    std::array<std::unordered_map<std::string, std::shared_ptr<ProgramAsset>>, 3> loaded_;
};

Result<Unit, std::string> addProgramAssetProviders(asset::AssetServiceConfig &config);

} // namespace vernon::program

#endif
