#ifndef VERNON_IMPORTER_H
#define VERNON_IMPORTER_H

#include "model/import/imported_scene.h"

#include <filesystem>

namespace vernon {

/// Reads a model file by its extension: .gltf and .glb through `GLTFImporter`, .obj through `importObj`, and any
/// other through Assimp, triangulated.
Result<ImportedScene, std::string> importFile(const std::filesystem::path &path);

} // namespace vernon

#endif
