#ifndef VERNON_TEXTURE_COMPILER_H
#define VERNON_TEXTURE_COMPILER_H

#include "render/texture/asset/texture_artifact.h"
#include "render/texture/asset/texture_asset.h"

#include <filesystem>
#include <string>

namespace vernon::render {

/// Decodes image sources and builds mip chains; only the cooker, import validation, and transient imports run it.
class TextureCompiler {
public:
    Result<TextureAssetData, std::string> compile(const TextureAssetDescriptor &descriptor) const;
    Result<TextureAssetData, std::string> compileImage(const std::filesystem::path &source,
                                                       const TextureImportOptions &options = {}) const;
    Result<TextureAssetData, std::string> compileImage(const u8 *encoded, usize byte_count,
                                                       const TextureImportOptions &options = {}) const;

    static u64 decodeInvocationCount();
    static void resetDecodeInvocationCount();
};

} // namespace vernon::render

#endif
