#include "asset/asset_service.h"
#include "model/asset_cook.h"
#include "model/model_asset_providers.h"
#include "render/material/asset/material_provider.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>
#include <vector>

namespace {

struct CookerArguments {
    std::vector<std::filesystem::path> source_roots;
    std::filesystem::path output;
    std::vector<std::filesystem::path> material_roots;
    std::filesystem::path stamp;
    /// Cook the documents the runtime loads as they are (`documentCookKinds`) rather than what Layer 2 derives.
    bool documents{false};
};

vernon::Result<CookerArguments, std::string> parseArguments(int argc, char **argv) {
    CookerArguments arguments;
    for (int index = 1; index < argc; ++index) {
        const std::string_view flag = argv[index];
        if (flag == "--documents") {
            arguments.documents = true;
            continue;
        }
        if (index + 1 >= argc) {
            return vernon::Err("Missing value for " + std::string(flag));
        }
        const std::filesystem::path value = argv[++index];
        if (flag == "--source-root") {
            arguments.source_roots.push_back(value);
        } else if (flag == "--output") {
            arguments.output = value;
        } else if (flag == "--material-root") {
            arguments.material_roots.push_back(value);
        } else if (flag == "--stamp") {
            arguments.stamp = value;
        } else {
            return vernon::Err("Unknown argument " + std::string(flag));
        }
    }
    if (arguments.source_roots.empty() || arguments.output.empty() || arguments.material_roots.empty()) {
        return vernon::Err(std::string("Usage: VernonModelCooker --source-root <dir> [--source-root <dir>...] --output "
                                       "<dir> --material-root <dir> [--material-root <dir>...] [--stamp <file>]"));
    }
    return vernon::Ok(std::move(arguments));
}

} // namespace

int main(int argc, char **argv) {
    auto arguments = parseArguments(argc, argv);
    if (!arguments) {
        std::fprintf(stderr, "%s\n", arguments.unwrap_err().c_str());
        return 2;
    }
    const CookerArguments &cook = arguments.unwrap();
    vernon::asset::AssetServiceConfig config;
    for (auto providers :
         {vernon::render::material::addMaterialAssetProviders(config), vernon::addSceneAssetProviders(config)}) {
        if (!providers) {
            std::fprintf(stderr, "Model cook failed: %s\n", providers.unwrap_err().c_str());
            return 1;
        }
    }
    config.mounts = cook.material_roots;
    if (auto initialized = vernon::asset::AssetService::init(std::move(config)); !initialized) {
        std::fprintf(stderr, "Model cook failed: %s\n", initialized.unwrap_err().c_str());
        return 1;
    }
    auto summary = vernon::cookAssets(cook.source_roots, cook.output,
                                      cook.documents ? vernon::documentCookKinds() : vernon::assetCookKinds());
    vernon::asset::AssetService::destroy();
    if (!summary) {
        std::fprintf(stderr, "Model cook failed: %s\n", summary.unwrap_err().c_str());
        return 1;
    }
    for (const std::string &warning : summary.unwrap().warnings) {
        std::fprintf(stderr, "warning: %s\n", warning.c_str());
    }
    std::printf("Cooked assets into %s: %zu compiled, %zu up to date, %zu removed\n", cook.output.string().c_str(),
                summary.unwrap().compiled, summary.unwrap().up_to_date, summary.unwrap().removed);
    if (!cook.stamp.empty()) {
        std::ofstream stamp(cook.stamp, std::ios::trunc);
        if (!stamp) {
            std::fprintf(stderr, "Cannot write stamp %s\n", cook.stamp.string().c_str());
            return 1;
        }
    }
    return 0;
}
