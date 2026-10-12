#include "render/texture/asset/texture_cook.h"

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>
#include <string_view>

namespace {

struct CookerArguments {
    std::filesystem::path source_root;
    std::filesystem::path output;
    std::filesystem::path stamp;
};

vernon::Result<CookerArguments, std::string> parseArguments(int argc, char **argv) {
    CookerArguments arguments;
    for (int index = 1; index < argc; ++index) {
        const std::string_view flag = argv[index];
        if (index + 1 >= argc) {
            return vernon::Err("Missing value for " + std::string(flag));
        }
        const std::filesystem::path value = argv[++index];
        if (flag == "--source-root") {
            arguments.source_root = value;
        } else if (flag == "--output") {
            arguments.output = value;
        } else if (flag == "--stamp") {
            arguments.stamp = value;
        } else {
            return vernon::Err("Unknown argument " + std::string(flag));
        }
    }
    if (arguments.source_root.empty() || arguments.output.empty()) {
        return vernon::Err(
            std::string("Usage: VernonTextureCooker --source-root <dir> --output <dir> [--stamp <file>]"));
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
    auto summary = vernon::render::cookTextureAssets(cook.source_root, cook.output);
    if (!summary) {
        std::fprintf(stderr, "Texture cook failed: %s\n", summary.unwrap_err().c_str());
        return 1;
    }
    std::printf("Cooked textures into %s: %zu compiled, %zu up to date, %zu removed\n", cook.output.string().c_str(),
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
