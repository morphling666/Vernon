#include "importer.h"
#include "model/import/gltf_import.h"
#include "object_loader.h"

#include <algorithm>
#include <cctype>
#include <string>

namespace vernon {

Result<ImportedScene, std::string> importFile(const std::filesystem::path &path) {
    std::string extension = path.extension().string();
    std::transform(extension.begin(), extension.end(), extension.begin(),
                   [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    if (extension == ".gltf" || extension == ".glb") {
        return GLTFParser::parse(path).and_then([](const GLTFData &data) { return GLTFImporter(data).import(); });
    }
    if (extension == ".obj") {
        return importObj(path);
    }
    return Err("Unsupported model format '" + (extension.empty() ? std::string("<none>") : extension) + "' for '" +
               path.string() +
               "'; runtime supports .gltf, .glb, and .obj (import authoring formats offline with "
               "'python -m engine.assets import')");
}

} // namespace vernon
